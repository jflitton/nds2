#!/usr/bin/env python3
# license:BSD-3-Clause
# copyright-holders:Jeff Flitton
"""Run the NRM driver headless and report what it did.

Captures everything the CPIO writes to the console 8251 (FFE6), notes the
first time the CPU executes outside the ROMs (i.e. code loaded from disk),
samples CS:IP once per emulated second with --trace, and prints the driver's
log (unmapped I/O, CSU/UPI accesses, 215 complaints) at the end.

  python3 run.py                       # boot Wini_P35 from local/disks/nrm.chd
  python3 run.py --bootsel 00          # S2 all off: CPIO monitor (FFEC, hex)
  python3 run.py --keys 3:D0,4:X       # type into the terminal at t=3s, 4s
  python3 run.py --interactive         # windowed, with MAME's terminal
  python3 run.py --u110 cpio_diag_u110.bin   # the CPIO diagnostic ROM in U110
  python3 run.py --fault hang          # the CPIO hangs on any Multibus memory access
  python3 run.py --no-disk --log-215 bus.log   # the 215's Multibus cycles, with nothing on its cable
  python3 run.py --215 cmd             # the command-level 215 (isbc215_cmd.cpp) instead of the 215B

Build first with ./build.sh.  What a run needs but git must not hold lives in
local/ beside this script, which git ignores: ROMs in local/roms/ in MAME's
layout (nrm/, isbc550/, isbc_215b/), the disk in local/disks/nrm.chd, and run
files (cfg, nvram, error.log, console capture) in local/run/nrm-run.  --rompath
and --chd point elsewhere.
"""
import argparse
import re
import os
import pathlib
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent
MAME_DIR = HERE.parent
LOCAL = HERE / "local"
WORK = LOCAL / "run" / "nrm-run"


# Machine setup shared by the harness and --interactive: put a replacement
# U110 image (8 KB at FE000, the CPIO ROM region's last quarter) in place and
# set every switch explicitly, since MAME saves them in cfg/nrm.cfg and would
# otherwise carry one run's settings into the next.  The CONFIG switches and
# S2 (the boot ROM reads FFEC straight after reset) are read at reset, so a
# change needs one.
SETUP_LUA = r"""
do
  local m = manager.machine
  local reset = false
  local function set(port, name, value, needs_reset)
    local f = m.ioport.ports[port].fields[name]
    if f == nil then error("no field " .. name) end
    if f.user_value ~= value then
      f.user_value = value
      if needs_reset then reset = true end
    end
  end
  set(":CONFIG", "CSU memory (besides 30000-3FFFF)", P.window or 4, true)
  set(":CONFIG", "Multibus fault", P.fault, true)
  -- the S2 System Configuration Switches, read at FFEC: switch n+1 = bit n
  local s2 = P.bootsel or 0x60
  set(":S2", "CRT scan (Series IV only)", s2 & 0x01, true)
  set(":S2", "Reserved", s2 & 0x02, true)
  set(":S2", "Drive unit", s2 & 0x0c, true)
  set(":S2", "Boot device", s2 & 0x70, true)
  set(":S2", "Network boot", s2 & 0x80, true)
  if P.u110 ~= nil then
    local f = assert(io.open(P.u110, "rb")); local d = f:read("a"); f:close()
    assert(#d == 0x2000, "U110 image must be 8192 bytes")
    local r = m.memory.regions[":cpio"]
    for i = 1, #d do r:write_u8(0x6000 + i - 1, d:byte(i)) end
    print("U110 replaced with " .. P.u110)
    reset = true
  end
  -- switch values reach the driver at the next frame update, so reset a
  -- couple of frames later (the CPUs run Intel's reset code until then)
  if reset then
    local frames = 2
    NRM_RESET_SUB = emu.add_machine_frame_notifier(function()
      frames = frames - 1
      if frames == 0 then NRM_RESET_SUB:unsubscribe(); m:soft_reset() end
    end)
  end
end
"""

# MAME runs the autoboot script again after every reset, including the one
# SETUP_LUA asks for, so everything runs once only.  Taps and periodic
# callbacks installed the first time survive the reset.
LUA = r"""
if NRM_HARNESS then return end
NRM_HARNESS = true
local P = __PARAMS__
""" + SETUP_LUA + r"""
local m = manager.machine
local cpu = m.devices[":cpio"]
local spu = m.devices[":spu"]
local iosp = cpu.spaces["io"]

local line, done, keyi = {}, false, 1
local raw = {}
local seen_ram = false
local function ts() return string.format("%9.4f", m.time.seconds) end
local function log(s) print(ts() .. "  " .. s); io.stdout:flush() end
local function flush() if #line > 0 then log("TX| " .. table.concat(line)); line = {} end end
local function where()
  return string.format("CS:IP=%04X:%04X SS:SP=%04X:%04X DS=%04X ES=%04X",
    cpu.state["CS"].value, cpu.state["IP"].value, cpu.state["SS"].value, cpu.state["SP"].value,
    cpu.state["DS"].value, cpu.state["ES"].value)
end
local function spuwhere()
  if spu == nil then return "" end
  return string.format("SPU CS:IP=%04X:%04X SS:SP=%04X:%04X", spu.state["CS"].value, spu.state["IP"].value,
    spu.state["SS"].value, spu.state["SP"].value)
end
local comm = m.devices[":comm:cpu"]
local function commwhere()
  if comm == nil then return "" end
  return string.format("COMM CS:IP=%04X:%04X", comm.state["CS"].value, comm.state["IP"].value)
end
local sline = {}
local function sflush() if #sline > 0 then log("SPU TX| " .. table.concat(sline)); sline = {} end end
local function hexdump(addr, len)
  local mem = cpu.spaces["program"]
  for a = addr, addr + len - 1, 16 do
    local b = {}
    for i = 0, 15 do b[#b+1] = string.format("%02X", mem:read_u8(a + i)) end
    print(string.format("  %05X: %s", a, table.concat(b, " ")))
  end
end
local function finish(why)
  if done then return end
  done = true; flush(); sflush(); log(why .. "  " .. where())
  local rf = io.open(P.console_file, "wb"); if rf then rf:write(table.concat(raw)); rf:close() end; log("     " .. spuwhere() .. "  " .. commwhere())
  local iop = m.devices[":isbc215:u84"]
  if iop then
    local t = {}
    for k, v in pairs(iop.state) do t[#t+1] = string.format("%s=%X", k, v.value) end
    table.sort(t); print("215 8089: " .. table.concat(t, " "))
  end
  for _, d in ipairs(P.dump) do print(string.format("dump %05X+%X", d[1], d[2])); hexdump(d[1], d[2]) end
  if comm ~= nil then
    for _, d in ipairs(P.comm_dump) do
      print(string.format("comm dump %05X+%X", d[1], d[2]))
      local mem = comm.spaces["program"]
      for a = d[1], d[1] + d[2] - 1, 16 do
        local b = {}
        for i = 0, 15 do b[#b+1] = string.format("%02X", mem:read_u8(a + i)) end
        print(string.format("  %05X: %s", a, table.concat(b, " ")))
      end
    end
  end
  if P.save ~= nil then
    local mem, t = cpu.spaces["program"], {}
    for a = P.save[1], P.save[1] + P.save[2] - 1 do t[#t+1] = string.char(mem:read_u8(a)) end
    local f = assert(io.open(P.save[3], "wb")); f:write(table.concat(t)); f:close()
    print(string.format("saved %05X+%X to %s", P.save[1], P.save[2], P.save[3]))
  end
  m:exit()
end

TAPS = {}
TAPS[1] = iosp:install_write_tap(0xFFE6, 0xFFE6, "console", function(off, data, mask)
  local c = data & 0xFF
  raw[#raw+1] = string.char(c)
  if c == 10 then flush()
  elseif c == 13 then
  elseif c >= 32 and c < 127 then line[#line+1] = string.char(c)
  else line[#line+1] = string.format("<%02X>", c) end
end)
if P.watch_lo ~= nil then
  TAPS[3] = iosp:install_write_tap(P.watch_lo, P.watch_hi, "watch", function(off, data, mask)
    if off == 0xFFE6 or off == 0xFFE7 then return end   -- the console is captured separately
    flush(); log(string.format("OUT %04X <- %02X   %s", off, data & 0xFF, where()))
  end)
end
if spu ~= nil and P.spu_watch_lo ~= nil then
  TAPS[5] = spu.spaces["io"]:install_write_tap(P.spu_watch_lo, P.spu_watch_hi, "spu_watch", function(off, data, mask)
    local v = (mask == 0xFF00) and ((data >> 8) & 0xFF) or (data & 0xFF)
    local port = (mask == 0xFF00) and (off + 1) or off
    flush(); sflush(); log(string.format("SPU OUT %04X <- %02X   %s", port, v, spuwhere()))
  end)
end
if spu ~= nil then
  TAPS[4] = spu.spaces["io"]:install_write_tap(0xFF30, 0xFF31, "spu_console", function(off, data, mask)
    local c = data & 0xFF
    if c == 10 then sflush()
    elseif c == 13 then
    elseif c >= 32 and c < 127 then sline[#sline+1] = string.char(c)
    else sline[#sline+1] = string.format("<%02X>", c) end
  end)
end
TAPS[2] = iosp:install_write_tap(0x2063, 0x2063, "wakeup", function(off, data, mask)
  if P.verbose then flush(); log(string.format("215 wake-up <- %02X   %s", data & 0xFF, where())) end
end)

local next_t = 0
PERIODIC = emu.register_periodic(function()
  local t = m.time.seconds
  local cs, ip = cpu.state["CS"].value, cpu.state["IP"].value
  local lin = (cs * 16 + ip) & 0xFFFFF
  if not seen_ram and lin < 0xF8000 then
    seen_ram = true; flush(); log(string.format("first sample outside ROM: linear %05X  %s", lin, where()))
  end
  if P.trace and t >= next_t then next_t = t + 1; flush(); sflush(); log("trace " .. where() .. "  " .. spuwhere() .. "  " .. commwhere()) end
  if keyi <= #P.keys and t >= P.keys[keyi][1] then
    flush(); log("RX| typing " .. P.keys[keyi][2])
    m.natkeyboard:post(P.keys[keyi][2]); keyi = keyi + 1
  end
  if P.realtime_after ~= nil and not REALTIME and t >= P.realtime_after then
    REALTIME = true; m.video.throttled = true; m.video.throttle_rate = 1.0
    flush(); log("now running at real speed")
  end
  if t >= P.run then finish("END") end
end)
emu.add_machine_stop_notifier(function() finish("STOP") end)

if P.trace_iop ~= nil and m.debugger ~= nil then
  m.debugger:command("trace " .. P.trace_iop .. ",:isbc215:u84,noloop")
  log("tracing 215 8089 to " .. P.trace_iop)
end
-- --log-215: what a bus analyzer would see of the 215. Each line is the emulated time (s), then R or W, then W
-- (word) or B (byte), then the address and the data: the 8089's cycles in host memory; "WAKE" lines for the CPIO's
-- and the SPU's writes to the wake-up port; "INT" when the 215's interrupt (bit 8 of its port 8010h) changes.
if P.log_215 ~= nil then
  local f = assert(io.open(P.log_215, "w"))
  local function now() return m.time:as_double() end
  local function cyc(rw, off, data, mask)
    if mask == 0xFF00 then f:write(string.format("%.7f %sB %05X %02X\n", now(), rw, off + 1, (data >> 8) & 0xFF))
    elseif mask == 0x00FF then f:write(string.format("%.7f %sB %05X %02X\n", now(), rw, off, data & 0xFF))
    else f:write(string.format("%.7f %sW %05X %04X\n", now(), rw, off, data)) end
  end
  local iop = m.devices[":isbc215:u84"]   -- nil with --215 cmd: then only the wake-ups (its operations are in the driver log)
  local int = -1
  local function setint(v) if iop and v ~= int then int = v; f:write(string.format("%.7f INT %d\n", now(), v)) end end
  if iop then
    TAPS[6] = iop.spaces["program"]:install_read_tap(0, 0xFFFFF, "log215r", function(off, data, mask) cyc("R", off, data, mask) end)
    TAPS[7] = iop.spaces["program"]:install_write_tap(0, 0xFFFFF, "log215w", function(off, data, mask) cyc("W", off, data, mask) end)
    TAPS[8] = iop.spaces["io"]:install_write_tap(0x8010, 0x8011, "log215int", function(off, data, mask)
      setint((data >> 8) & 1)
    end)
  end
  -- any write to the wake-up port also clears the interrupt (isbc_215b_device::write)
  TAPS[9] = iosp:install_write_tap(0x2063, 0x2063, "log215wake", function(off, data, mask)
    f:write(string.format("%.7f WAKE CPIO %02X\n", now(), data & 0xFF)); setint(0)
  end)
  if spu ~= nil then
    TAPS[10] = spu.spaces["io"]:install_write_tap(0x2062, 0x2063, "log215spu", function(off, data, mask)
      if mask & 0xFF00 ~= 0 then f:write(string.format("%.7f WAKE SPU %02X\n", now(), (data >> 8) & 0xFF)); setint(0) end
    end)
  end
  LOG215_STOP = emu.add_machine_stop_notifier(function() f:close() end)
  log("logging the 215's bus cycles to " .. P.log_215)
end
log("start  " .. where())
"""


def render_screen(data: bytes, rows=24, cols=80):
    """Interpret the NRM console's output as the TeleVideo 950 subset in
    nrm_term.cpp: ESC - 0 r c = cursor to (r-20h, c-20h), ESC T / ESC Y =
    clear to end of line / screen, ESC E / ESC R = insert / delete line,
    ESC G n = embedded attribute (a space), ^K up, ^L right, ^^ home."""
    scr = [[" "] * cols for _ in range(rows)]
    r = c = 0

    def put(ch):
        nonlocal r, c
        scr[r][c] = ch
        c += 1
        if c >= cols:
            c = 0
            down()

    def down():
        nonlocal r
        if r + 1 < rows:
            r += 1
        else:
            scr.pop(0)
            scr.append([" "] * cols)

    i = 0
    while i < len(data):
        b = data[i]
        if b == 0x1B and i + 1 < len(data):
            op = chr(data[i + 1])
            i += 2
            if op == "-" and i + 2 < len(data):
                r = max(0, min(rows - 1, data[i + 1] - 0x20))
                c = max(0, min(cols - 1, data[i + 2] - 0x20))
                i += 3
            elif op == "G" and i < len(data):
                put(" ")
                i += 1
            elif op in "Tt":
                scr[r][c:] = [" "] * (cols - c)
            elif op in "Yy":
                scr[r][c:] = [" "] * (cols - c)
                for y in range(r + 1, rows):
                    scr[y] = [" "] * cols
            elif op == "E":
                scr.insert(r, [" "] * cols)
                scr.pop()
                c = 0
            elif op == "R":
                scr.pop(r)
                scr.append([" "] * cols)
                c = 0
            continue
        if b == 13:
            c = 0
        elif b == 10:
            down()
        elif b == 8:
            c = max(0, c - 1)
        elif b == 11:
            r = max(0, r - 1)
        elif b == 12:
            if c + 1 < cols:
                c += 1
            else:
                c = 0
                down()
        elif b == 30:
            r = c = 0
        elif 32 <= b < 127:
            put(chr(b))
        i += 1
    return "\n".join("".join(row).rstrip() for row in scr)


def lua_val(v):
    if v is None:
        return "nil"
    if isinstance(v, bool):
        return str(v).lower()
    return str(v)


FAULTS = {"none": 0, "loopback": 0x08, "hang": 0x10}   # CONFIG "Multibus fault" values


def lua_str(p):
    if p is None:
        return "nil"
    return '"' + str(pathlib.Path(p).resolve()).replace("\\", "\\\\").replace('"', '\\"') + '"'


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--chd", type=pathlib.Path, default=LOCAL / "disks" / "nrm.chd",
                    help="the Winchester (unit 0) as a CHD; default local/disks/nrm.chd")
    ap.add_argument("--rompath", type=pathlib.Path, default=LOCAL / "roms",
                    help="ROM folder in MAME's layout (nrm/, isbc550/, isbc_215b/); default local/roms")
    ap.add_argument("--215", dest="i215", choices=["rom", "cmd"], default="rom",
                    help="rom: the 215B running its firmware (machine nrm); cmd: the command-level 215 (machine nrmc)")
    ap.add_argument("--hd", action="append", default=[], metavar="UNIT:CHD",
                    help="another drive on the command-level 215's cable, unit 1-3, e.g. 1:blank.chd (repeatable)")
    ap.add_argument("--flop", type=pathlib.Path, metavar="IMAGE",
                    help="a disk in the CPIO's 5.25-inch drive (.imd); boot it with --bootsel 40")
    ap.add_argument("--no-disk", action="store_true",
                    help="nothing on the 215's cable (the real NRM with its Priam cabled off)")
    ap.add_argument("--log-215", type=pathlib.Path,
                    help="log the 215's Multibus memory cycles, wake-ups and interrupt to this file")
    ap.add_argument("--bootsel", type=lambda s: int(s, 16),
                    help="FFEC in hex, i.e. the S2 switches (switch n+1 = bit n): "
                         "60 = Wini_P35 (default), 40 = floppy, 00 = monitor")
    ap.add_argument("--window", type=lambda s: int(s, 0), choices=[0, 2, 4, 6],
                    help="CSU above 60000: 0=to 7FFFF 2=9FFFF 4=DFFFF (default, the real board) 6=EFFFF")
    ap.add_argument("--keys", default="", help="comma list of SECONDS:TEXT typed into the terminal")
    ap.add_argument("--run", type=float, default=20.0, help="emulated seconds")
    ap.add_argument("--trace", action="store_true", help="sample CS:IP every emulated second")
    ap.add_argument("--verbose", action="store_true", help="log 215 wake-up writes")
    ap.add_argument("--dump", default="", help="comma list of ADDR:LEN (hex) to hexdump at the end")
    ap.add_argument("--watch", help="log CPU writes to an I/O port range, e.g. FFE0-FFEF")
    ap.add_argument("--comm-dump", default="", help="ADDR:LEN list (hex) to hexdump from the comm board's space")
    ap.add_argument("--extra-lua", type=pathlib.Path, help="append this Lua to the harness (debug taps)")
    ap.add_argument("--screen", action="store_true", help="render the console as the NRM terminal would show it")
    ap.add_argument("--save", help="ADDR:LEN:FILE (hex) - save memory to a file at the end")
    ap.add_argument("--spu-watch", help="log SPU port writes in a range, e.g. FF00-FF13")
    ap.add_argument("--trace-iop", type=pathlib.Path, help="instruction-trace the 215's 8089 to this file")
    ap.add_argument("--debugscript", type=pathlib.Path, help="run MAME's debugger with this script")
    ap.add_argument("--interactive", action="store_true", help="window + terminal, no harness")
    ap.add_argument("--u110", type=pathlib.Path, help="replacement image for CPIO ROM U110 (106182), e.g. the diagnostic ROM")
    ap.add_argument("--fault", choices=list(FAULTS), default="none",
                    help="Multibus fault: none, loopback (CPIO RAM missing from 20000h), hang (CPIO hangs on Multibus memory)")
    ap.add_argument("--net", metavar="[HOST:]PORT",
                    help="connect the iSBC 550 to a UDP 'cable': one datagram per Ethernet frame (NRM_ETH_UDP)")
    ap.add_argument("--pcap", type=pathlib.Path, help="capture the iSBC 550's wire to this pcap file (NRM_ETH_PCAP)")
    ap.add_argument("--realtime-after", type=float, metavar="SECONDS",
                    help="run unthrottled until this emulated time, then at real speed (for network clients)")
    ap.add_argument("--mame", type=pathlib.Path, default=MAME_DIR / "mame")
    ap.add_argument("--log-lines", type=int, default=400, help="max driver-log lines to print")
    a = ap.parse_args()

    roms = a.rompath.resolve()
    if not roms.is_dir():
        ap.error(f"no ROMs in {roms}: see README.md")
    if not a.no_disk and not a.chd.is_file():
        ap.error(f"no disk at {a.chd}: give --chd or use --no-disk")
    (WORK / "cfg").mkdir(parents=True, exist_ok=True)

    env = dict(os.environ)
    if a.net:
        env["NRM_ETH_UDP"] = a.net
    if a.pcap:
        env["NRM_ETH_PCAP"] = str(a.pcap.resolve())

    more = []
    for hd in a.hd:
        unit, _, path = hd.partition(":")
        if a.i215 != "cmd" or unit not in ("1", "2", "3") or not path:
            ap.error("--hd takes UNIT:CHD, unit 1-3, with --215 cmd")
        more += ["-hard%d" % (int(unit) + 1), str(pathlib.Path(path).resolve())]
    if a.flop:
        more += ["-flop", str(a.flop.resolve())]
    cmd = [str(a.mame), "nrmc" if a.i215 == "cmd" else "nrm", "-rompath", str(roms)] + ([] if a.no_disk else ["-hard1", str(pathlib.Path(a.chd).resolve())]) + more + [
           "-cfg_directory", str(WORK / "cfg"), "-nvram_directory", str(WORK / "cfg"),
           "-skip_gameinfo", "-log"]
    setup = (f"u110 = {lua_str(a.u110)}, fault = {FAULTS[a.fault]}, "
             f"window = {lua_val(a.window)}, bootsel = {lua_val(a.bootsel)}, ")
    if a.interactive:
        script = WORK / "setup.lua"
        script.write_text("if NRM_HARNESS then return end\nNRM_HARNESS = true\nlocal P = {" + setup + "}\n" + SETUP_LUA)
        return subprocess.call(cmd + ["-window", "-autoboot_script", str(script)], cwd=WORK, env=env)

    keys = []
    for item in filter(None, a.keys.split(",")):
        t, text = item.split(":", 1)
        # escapes: \r \n \t \b \e (Escape) \xNN; each becomes a Lua \ddd escape
        text = re.sub(r"\\x([0-9A-Fa-f]{2})", lambda m: chr(int(m.group(1), 16)), text)
        for esc, ch in (("\\r", "\r"), ("\\n", "\n"), ("\\t", "\t"), ("\\b", "\b"), ("\\e", "\x1b")):
            text = text.replace(esc, ch)
        lua = "".join(c if 32 <= ord(c) < 127 and c not in '"\\' else "\\%03d" % ord(c) for c in text)
        keys.append("{%s, %s}" % (float(t), '"' + lua + '"'))
    params = ("{" + setup + f"run = {a.run}, trace = {lua_val(a.trace)}, verbose = {lua_val(a.verbose)}, "
              f"realtime_after = {lua_val(a.realtime_after)}, "
              f"trace_iop = {lua_str(a.trace_iop)}, console_file = {lua_str(WORK / 'console.bin')}, "
              f"log_215 = {lua_str(a.log_215.resolve() if a.log_215 else None)}, "
              + (("save = {0x%s, 0x%s, %s}, " % (*a.save.split(":")[:2], lua_str(a.save.split(":", 2)[2]))) if a.save else "")
              + (("watch_lo = 0x%s, watch_hi = 0x%s, " % tuple(a.watch.split("-"))) if a.watch else "")
              + (("spu_watch_lo = 0x%s, spu_watch_hi = 0x%s, " % tuple(a.spu_watch.split("-"))) if a.spu_watch else "") +
              "keys = {" + ", ".join(keys) + "}, dump = {" +
              ", ".join("{0x%s, 0x%s}" % tuple(d.split(":")) for d in filter(None, a.dump.split(","))) + "}, comm_dump = {" +
              ", ".join("{0x%s, 0x%s}" % tuple(d.split(":")) for d in filter(None, a.comm_dump.split(","))) + "}}")
    script = WORK / "harness.lua"
    script.write_text(LUA.replace("__PARAMS__", params) + ("\n" + a.extra_lua.read_text() if a.extra_lua else ""))

    cmd += ["-video", "none", "-sound", "none", "-nothrottle",
            "-seconds_to_run", str(int(a.run) + 5), "-autoboot_script", str(script)]
    if a.trace_iop and not a.debugscript:
        cmd += ["-debug", "-debugger", "none"]
    if a.debugscript:
        cmd += ["-debug", "-debugger", "none", "-debugscript", str(a.debugscript.resolve())]
    (WORK / "error.log").unlink(missing_ok=True)
    proc = subprocess.Popen(cmd, cwd=WORK, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, bufsize=1)
    for ln in proc.stdout:
        if ln.strip() and "WARNING" not in ln:
            print(ln, end="", flush=True)
    proc.wait()
    if a.screen and (WORK / "console.bin").exists():
        print("---- NRM console screen ----")
        print(render_screen((WORK / "console.bin").read_bytes()))
        print("----------------------------")
    errlog = WORK / "error.log"
    if errlog.exists():
        lines = errlog.read_text(errors="replace").splitlines()
        print(f"---- driver log ({len(lines)} lines, {errlog}) ----")
        for ln in lines[:a.log_lines]:
            print(ln)
        if len(lines) > a.log_lines:
            print(f"... {len(lines) - a.log_lines} more")
    return proc.returncode


if __name__ == "__main__":
    sys.exit(main())
