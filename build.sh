#!/bin/bash
# build.sh [BOARD] [cmake options...]: one image into ./build
#   BOARD: M1 M2 NA NB FZ FN Z0 OP AF OL PB (default M2)
#   e.g. ./build.sh M2 -DFRANK_VIDEO_OUT=vga
#        ./build.sh Z0 -DFRANK_CONSOLE=usb
BOARD=${1:-M2}
[ $# -gt 0 ] && shift
rm -rf ./build
cmake -S . -B build -DFRANK_BOARD="$BOARD" -DCMAKE_BUILD_TYPE=Release "$@" && cmake --build build -j8
