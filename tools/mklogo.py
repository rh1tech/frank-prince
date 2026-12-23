#!/usr/bin/env python3
"""frank-prince - the logo's words as 1-bit masks, src/ui/fonts/logo_masks.h, from
fonts/Almendra-Bold.ttf (SIL OFL 1.1): tall, and the big one's feet on an arch, as the
game's own title. Run by hand; the header is committed.

Copyright (c) 2026 Mikhail Matveev <xtreme@rh1.tech>
SPDX-License-Identifier: GPL-3.0-or-later
"""
import os
from PIL import Image, ImageDraw, ImageFont

os.chdir(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
SS = 8


def word(text, w, h, arch, track):
    """w x h pixels in the middle, `arch` more below at both ends"""
    font = ImageFont.truetype("fonts/Almendra-Bold.ttf", 600)
    x, boxes = 0, []
    big = Image.new("L", (6000, 1000))
    d = ImageDraw.Draw(big)
    for ch in text:
        d.text((100 + x, 100), ch, font=font, fill=255)
        x += font.getlength(ch) + track * 600
    big = big.crop(big.getbbox())
    W, H = w * SS, (h + arch) * SS
    big = big.resize((W, h * SS), Image.LANCZOS)
    out = Image.new("L", (W, H))
    for cx in range(0, W, SS // 2):   # a strip at a time, stretched down
        t = abs(2 * cx / W - 1)
        sh = round((h + arch * t * t) * SS)
        out.paste(big.crop((cx, 0, cx + SS // 2, h * SS)).resize((SS // 2, sh), Image.BILINEAR), (cx, 0))
    out = out.resize((w, h + arch), Image.BOX)
    return [[out.getpixel((i, y)) >= 118 for i in range(w)] for y in range(h + arch)]


rows = ["/* Made by tools/mklogo.py from Almendra Bold: Copyright (c) 2011-2012, Ana Sanfelippo, SIL OFL 1.1",
        " * (fonts/OFL-Almendra.txt) */", "#pragma once", "#include <stdint.h>"]
for name, *a in (("prince_big", "PRINCE", 470, 112, 26, .02), ("frank_big", "FRANK", 176, 36, 0, .05),
                 ("prince_small", "PRINCE", 104, 25, 0, .05), ("frank_small", "FRANK", 92, 25, 0, .05)):
    m = word(*a)
    w, h = len(m[0]), len(m)
    data = [sum(m[y][x + i] << i for i in range(8) if x + i < w) for y in range(h) for x in range(0, w, 8)]
    rows.append(f"static const uint8_t {name}_bits[] = {{")
    rows += ["    " + ",".join(map(str, data[i:i + 32])) + "," for i in range(0, len(data), 32)]
    rows.append("};")
    rows.append(f"#define {name.upper()}_W {w}\n#define {name.upper()}_H {h}")
open("src/ui/fonts/logo_masks.h", "w").write("\n".join(rows) + "\n")
