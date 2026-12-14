#!/usr/bin/env python3
# license:BSD-3-Clause
# copyright-holders:Jeff Flitton
"""Run the ndsws machine: a workstation's iSBC 550 whose host is a program
outside MAME (ndsnet: python3 -m ndsnet ws).

  python3 ws.py                         # cable joined to the NRM's (run.py --net 5550)
  python3 ws.py --pcap /tmp/ws.pcap     # and capture what this board sees

It runs at real speed and prints the driver log as it goes: frames, host
commands, and the board's doorbell writes.  --all prints everything, the
SerDes chatter included.  Its files go in local/run/ndsws-run, so it can run
next to run.py.

Build first with ./build.sh.  ROMs come from local/roms/ (git ignores local/),
in MAME's layout (isbc550/), or from --rompath.
"""
import argparse
import os
import pathlib
import re
import subprocess
import sys
import threading
import time

HERE = pathlib.Path(__file__).resolve().parent
MAME_DIR = HERE.parent
LOCAL = HERE / "local"
WORK = LOCAL / "run" / "ndsws-run"

QUIET = re.compile(r"CLR SER|receive \d+ bytes on DMA|TXSRT set|verify (onboard|transceiver)|read address ignored")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--net", default="5551", metavar="[HOST:]PORT", help="this board's end of the cable (NRM_ETH_UDP)")
    ap.add_argument("--peer", default="5550", metavar="[HOST:]PORT",
                    help="the cable to join: the NRM emulator's --net (NRM_ETH_PEER); '' for none")
    ap.add_argument("--host", default="5560", metavar="[HOST:]PORT", help="the host bridge (NDSWS_HOST)")
    ap.add_argument("--pcap", type=pathlib.Path, help="capture this board's wire (NRM_ETH_PCAP)")
    ap.add_argument("--station", help="station address (default 00-AA-00-00-04-51, the NRM's sysgened workstation)")
    ap.add_argument("--seconds", type=int, default=0, help="stop after this many seconds (default: run until Ctrl-C)")
    ap.add_argument("--all", action="store_true", help="print the whole driver log")
    ap.add_argument("--rompath", type=pathlib.Path, default=LOCAL / "roms",
                    help="ROM folder in MAME's layout (isbc550/); default local/roms")
    ap.add_argument("--mame", type=pathlib.Path, default=MAME_DIR / "mame")
    a = ap.parse_args()

    roms = a.rompath.resolve()
    if not roms.is_dir():
        ap.error(f"no ROMs in {roms}: see README.md")
    (WORK / "cfg").mkdir(parents=True, exist_ok=True)

    env = dict(os.environ, NRM_ETH_UDP=a.net, NDSWS_HOST=a.host)
    if a.peer:
        env["NRM_ETH_PEER"] = a.peer
    if a.pcap:
        env["NRM_ETH_PCAP"] = str(a.pcap.resolve())
    if a.station:
        env["NDSWS_STATION"] = a.station

    cmd = [str(a.mame), "ndsws", "-rompath", str(roms), "-cfg_directory", str(WORK / "cfg"),
           "-nvram_directory", str(WORK / "cfg"), "-skip_gameinfo", "-log", "-video", "none", "-sound", "none"]
    if a.seconds:
        cmd += ["-seconds_to_run", str(a.seconds)]
    log = WORK / "error.log"
    log.unlink(missing_ok=True)
    proc = subprocess.Popen(cmd, cwd=WORK, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    def copy_stdout():
        for ln in proc.stdout:
            if ln.strip() and "WARNING" not in ln:
                print(ln, end="", flush=True)
    threading.Thread(target=copy_stdout, daemon=True).start()

    # MAME flushes error.log after every line: follow it
    f = None
    try:
        while True:
            done = proc.poll() is not None
            if f is None and log.exists():
                f = open(log, errors="replace")
            if f is not None:
                for ln in f.readlines():
                    if a.all or not QUIET.search(ln):
                        print(ln.rstrip("\n").lstrip("﻿"), flush=True)
            if done:
                break
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(3)
            except subprocess.TimeoutExpired:   # headless MAME can ignore SIGTERM
                proc.kill()
                proc.wait()
    return proc.returncode or 0


if __name__ == "__main__":
    sys.exit(main())
