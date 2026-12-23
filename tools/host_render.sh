#!/bin/bash
# frank-prince — the menu screens rendered on this machine (no board needed),
# through the firmware's own drawing code, as PNGs.
#
#   SD=/path/to/card tools/host_render.sh [OUT_DIR]   (default build-host-ui/)
#
# Both colour sets: HSTX (M2 ...) and PIO (M1, Z0: the DC-balanced levels).
# SPDX-License-Identifier: GPL-3.0-or-later
set -e
cd "$(dirname "$0")/.."
OUT=${1:-build-host-ui}
mkdir -p "$OUT"
U=src/ui
cc -O1 -g -Wall -Wno-unused-function -Itools/host -Isrc -idirafter src/sdl -I$U -I$U/fonts -Iart \
    tools/host_render.c src/prince_games.c src/prince_png.c $U/gfx.c $U/palette.c $U/fonts.c $U/theme.c $U/ui_core.c \
    $U/princelogo.c $U/browser_view.c $U/browser.c $U/settings_ui.c $U/ingame.c $U/welcome.c -lm -o "$OUT/host_render"
"$OUT/host_render" "$OUT"
FN_PIO=1 "$OUT/host_render" "$OUT" >/dev/null
python3 - "$OUT" <<'PY'
import glob, os, sys
from PIL import Image
for p in glob.glob(os.path.join(sys.argv[1], "*.ppm")):
    Image.open(p).save(p[:-4] + ".png")
    os.remove(p)
PY
echo "PNGs in $OUT/"
