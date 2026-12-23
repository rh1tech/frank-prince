#!/bin/bash
# frank-prince — the game on this machine, without a board or a window: a hash
# of each picture, some as PNGs, its sound as a WAV.
#
#   DATA=/path/to/prince tools/host_game.sh OUT_DIR SECONDS [PNG_EVERY_MS] [KEYS] [game arguments ...]
#
# DATA: the card's prince folder. KEYS: ms:hid:mods:hold,... (tools/host_game/
# clock.h). The game's arguments are SDLPoP's: megahit 3 (level 3), seed=1 ...
# UP=/path/to/SDLPoP builds that instead, unchanged, on SDL2 (the reference).
# RUN=1: OUT_DIR/game is built already. ENHANCED=1 LIGHT=1 COPYPROT=1: those settings (the port).
# SPDX-License-Identifier: GPL-3.0-or-later
set -e
cd "$(dirname "$0")/.."
OUT=$1; SECS=$2; EVERY=${3:-0}; KEYS=${4:--}; shift; shift; shift || true; shift || true
mkdir -p "$OUT/run"
OUT=$(cd "$OUT" && pwd)
[ -e "$OUT/run/data" ] || ln -s "$DATA" "$OUT/run/data"
H=tools/host_game
if [ -n "$UP" ]; then
    printf '[General]\nenable_info_screen = false\nenable_pause_menu = false\n[Enhancements]\nuse_fixes_and_enhancements = %s\n' \
        "$([ -n "$ENHANCED" ] && echo true || echo false)" > "$OUT/run/SDLPoP.ini"
    [ -n "$COPYPROT" ] && sed -i.bak 's/^\[General\]/[General]\nenable_copyprot = true/' "$OUT/run/SDLPoP.ini"
    if [ -z "$RUN" ]; then
        cc -c -O1 -g -w -Isrc -idirafter src/sdl -DSDL_FreeSurface=png_FreeSurface -DSDL_SetPaletteColors=png_spc $H/ref/png.c -o "$OUT/png.o"
        cc -c -O1 -g -w -Isrc -idirafter src/sdl -DSDL_FreeSurface=png_FreeSurface src/prince_png.c -o "$OUT/png2.o"
        SRC=$(ls "$UP"/src/*.c | grep -v /main.c)
        cc -O1 -g -w -I$H/ref $(sdl2-config --cflags) -I"$(sdl2-config --prefix)/include" -include $H/ref/ref.h $SRC $H/clock.c \
            "$OUT/png.o" "$OUT/png2.o" -x c -include /dev/null $H/ref/ref.c -x none $(sdl2-config --libs) -lm -o "$OUT/game"
    fi
elif [ -z "$RUN" ]; then
    DEFS="-DFRANK_PRINCE=1 -DSTB_VORBIS_NO_PUSHDATA_API=1 -DSTB_VORBIS_NO_STDIO=1 -DEMU8950_NO_WAVE_TABLE_MAP=1 -DEMU8950_NO_TLL=1
     -DEMU8950_NO_FLOAT=1 -DEMU8950_NO_TIMER=1 -DEMU8950_NO_TEST_FLAG=1 -DEMU8950_SIMPLER_NOISE=1 -DEMU8950_SHORT_NOISE_UPDATE_CHECK=1
     -DEMU8950_LINEAR_SKIP=1 -DEMU8950_LINEAR_END_OF_NOTE_OPTIMIZATION=1 -DEMU8950_NO_PERCUSSION_MODE=1 -DEMU8950_LINEAR=1 -DEMU8950_ASM=0
     -DEMU8950_SLOT_RENDER=1 -DEMU8950_NO_RATECONV=1 -DUSE_EMU8950_OPL=1 -DPICO_ON_DEVICE=0"
    INC="-I$H -Isrc -Isrc/sdlpop -Isrc/opl -idirafter src/sdl"
    SAN=${SAN--fsanitize=address,undefined -fsanitize-recover=address -fno-sanitize=alignment,shift}
    c++ -c -std=c++17 -O1 -g -w $SAN $DEFS $INC src/opl/slot_render.cpp -o "$OUT/slot_render.o"
    cc -O1 -g -w -fwrapv $SAN $DEFS $INC src/sdlpop/*.c src/prince_pic.c src/prince_png.c src/prince_seg009.c src/prince_glue.c \
        src/prince_input.c src/prince_sound.c src/opl/emu8950.c $H/port.c $H/clock.c "$OUT/slot_render.o" -lm -lc++ -o "$OUT/game"
fi
(cd "$OUT/run" && ASAN_OPTIONS=halt_on_error=0 SDL_VIDEODRIVER=dummy HOME="$OUT" ../game "$SECS" "$OUT" "$EVERY" "$KEYS" "$@")
python3 - "$OUT" <<'PY'
import glob, os, sys
try:
    from PIL import Image
except ImportError:
    sys.exit()
for p in glob.glob(os.path.join(sys.argv[1], "*.ppm")):
    Image.open(p).save(p[:-4] + ".png")
    os.remove(p)
PY
