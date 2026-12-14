#!/bin/bash
# license:BSD-3-Clause
# copyright-holders:Jeff Flitton
#
# Build MAME with only the NDS-II machines: nrm, nrmc and ndsws.
#
#   nds2/build.sh             # from anywhere; extra arguments go to make
#
# The first build compiles MAME's core and takes a while. After that a change
# to one driver rebuilds in under a minute.
set -euo pipefail
cd "$(dirname "$0")/.."
make SOURCES=src/mame/intel/nrm.cpp,src/mame/intel/ndsws.cpp REGENIE=1 \
    -j"$(getconf _NPROCESSORS_ONLN)" "$@"
