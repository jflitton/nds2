# nds2

This fork of MAME emulates Intel's NDS-II network. NDS-II joined Series IV development workstations over Ethernet to
a Network Resource Manager (NRM), a file server built from the same Multibus boards. Every processor runs Intel's own
firmware.

The drivers live in `src/mame/intel/`. This folder holds the scripts around them. The hardware models are meant to
go into MAME itself, one board at a time.

## Machines

| Machine | What it is |
|---|---|
| `nrm` | The NRM: CPIO (8088 and 8089), SPU (8086), CSU memory, an iSBC 215B with a Priam drive, and an iSBC 550 Ethernet board. It boots iNDX from a Winchester image to the logon prompt. |
| `nrmc` | `nrm` with a command-level model of the 215 in place of the 215B and its firmware. It also takes drives on units 1 to 3. |
| `ndsws` | A workstation's iSBC 550 with no host processor. A program outside MAME drives it through a UDP bridge. |

A Series IV workstation is next.

## Build

    nds2/build.sh

This builds `mame` at the top of the tree with only these machines. The first build compiles MAME's core and takes a
while.

## ROMs and disks

No ROMs or disk images are included. `./mame -listroms nrm` lists what each machine needs. Put them in `nds2/local/`,
which git ignores. ROMs go in `local/roms/` in MAME's layout:

    nrm/        106181-001.bin 106182-001.bin 106183-003.bin 106184-001.bin
                104607-002.bin 106132-001.bin 106133-001.bin
    isbc_215b/  144580-001.bin 144581-001.bin
    isbc550/    104670-001.bin 104671-001.bin

`nrm` boots from an NRM Winchester with iNDX on it, as a CHD in `local/disks/nrm.chd`. No such image is public.

## Run

`run.py` runs `nrm` headless and reports what it did. It finds the ROMs and the disk in `local/`; `--rompath` and
`--chd` point elsewhere.

    nds2/run.py --run 30 --trace                   # boot, sampling CS:IP once a second
    nds2/run.py --interactive                      # in a window, with the console terminal
    nds2/run.py --no-disk --bootsel 00             # straight to the CPIO monitor
    nds2/run.py --flop 133639.imd --bootsel 40     # boot iNDX-S41 from the 5.25-inch drive

The console is a TeleVideo 950 at 2400 baud. Intel's power-up test runs first. iNDX asks for the date and time at about 30 emulated seconds;
`--keys` can answer them. `nds2/run.py --help` lists the rest. Run files (settings, NVRAM, the driver log) go in
`local/run/`.

Runs write to the disk image. Use a copy.

## Network

The iSBC 550 can join a UDP "cable" instead of a real network, so two emulated boards, or a program on the host, can
talk without root:

    nds2/run.py --net 5550 --pcap local/nrm.pcap --run 3600 --realtime-after 160
    nds2/ws.py                                      # an ndsws board on the same cable

Each datagram is one Ethernet frame. `--pcap` records the wire for Wireshark. `--realtime-after` boots at full speed,
then drops to real time so the NRM's protocol timers match the client's clock.

## Licence

The files this fork adds are BSD-3-Clause, like most of MAME. MAME as a whole is GPL-2.0 or later.
