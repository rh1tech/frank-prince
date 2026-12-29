# The engine: SDLPoP, and what frank-prince changes in it

`src/sdlpop` is [SDLPoP](https://github.com/NagyD/SDLPoP), commit aa2a17b,
GPL-3.0 (`COPYING`). Every change is under `#ifdef FRANK_PRINCE`; with it
undefined the files are the original's.

Not taken over: `main.c`, `menu.c` (F12 has its settings), `screenshot.c`,
`opl3.c` (EMU8950 plays the music). SDL is a header of types and key names,
`../sdl/SDL2/SDL.h`.

| File | Change |
|---|---|
| `seg009.c` | what draws, reads files, keys and pads or makes sound is ours: `../prince_seg009.c`, `../prince_pic.c`, `../prince_png.c`, `../prince_input.c`, `../prince_sound.c`. Pictures have 8 bits a pixel over one table of 256 colours, not 24; a fade changes the table, not the picture |
| `seg000.c` | the settings go in at the start (`prince_opts_to_engine`), F12's level, save, load and restart at the engine's own points; a pad's button ends the pause, not only a key; saves in the card's `/prince`; `save_path` set before it is read (without a `HOME` it was not) |
| `seg008.c` | a mirrored sprite is drawn mirrored, not copied first |
| `midi.c` | the notes go to EMU8950 and are mixed on core 1; nothing is freed there |
| `lighting.c` | the torch light in 8 steps over the colour table, dithered |
| `replay.c` | the moves of a replay in PSRAM |
| `config.h`, `common.h`, `proto.h` | the parts left out; no search for the data's folder |

`tools/host_compare.sh` runs this port and the original side by side on a
desktop, on one clock and with the same keys, and compares each picture in
true colour and when it came: the title and the demo, all levels with and
without the fixes, tours with the cheats, SDLPoP's replays. They are the
same. Known and left: when both screens need more than 255 colours at once
(seen once, a cheat's text in the ending) a colour is the nearest one.
