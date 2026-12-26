<a href="https://frank2350.com/"><img src="https://raw.githubusercontent.com/rh1tech/frank/master/.github/frank-banner.svg" alt="FRANK: small boards that run old computers and consoles. frank2350.com, rh1.tech, by Mikhail Matveev" width="100%"></a>

<p align="center"><a href="https://frank2350.com/"><b>frank2350.com</b></a> · <a href="https://frank2350.com/firmware">All firmware</a> · <a href="https://rh1.tech/">rh1.tech</a></p>

# FRANK Prince

Prince of Persia for the Raspberry Pi Pico 2 (RP2350), with HDMI, VGA or composite output, SD card, PS/2 or USB keyboard, gamepads and AdLib music.

A welcome screen (the palace by night), then a 640x480 list of the game and the level sets on the card. Settings (F12, or the pad's Back) and a menu over the paused game are in the same look.

Based on [SDLPoP](https://github.com/NagyD/SDLPoP), an open-source port of the DOS game.

## Screenshots

| Welcome screen | Game list | Paused game |
|:---:|:---:|:---:|
| ![Welcome screen](screenshots/welcome.png) | ![Game list](screenshots/games.png) | ![Paused game](screenshots/paused.png) |
| **In the game** | **Torch light** | **Settings** |
| ![In the game](screenshots/game.png) | ![Torch light](screenshots/torch.png) | ![Settings](screenshots/settings.png) |

## Supported Boards

The firmware is built on [frank-sdk](https://github.com/rh1tech/frank-sdk), and runs on every board it supports that has a picture output:

| ID | Board | Video | Sound | Keyboard / mouse / pad |
|----|-------|-------|-------|------------------------|
| M1 | Murmulator 1.x pinout (FRANK M1, M1P2) | HDMI (PIO), VGA (PIO) | I2S DAC, PWM, HDMI | USB, PS/2 |
| M2 | [FRANK](https://rh1.tech/projects/frank?area=about) M2 / [Murmulator](https://murmulator.ru) 2.0 pinout | HDMI, VGA (HSTX or PIO), composite | I2S DAC, PWM, HDMI | USB, PS/2, NES/SNES |
| NA | FRANK Next rev A (1.xx) | HDMI | TLV320 codec, HDMI | USB (on-board hub) |
| NB | FRANK Next rev B (2.xx), not tested | HDMI | TLV320 codec, HDMI | USB (on-board hub) |
| FZ | FRANK Z0 | HDMI | TLV320 codec (speaker or jack), PCM5122 HAT, HDMI | USB (PIO-USB) |
| FN | FRANK Nano | HDMI | HDMI | USB (PIO-USB) |
| Z0 | [Waveshare RP2350-PiZero](https://www.waveshare.com/rp2350-pizero.htm) | HDMI (PIO) | I2S DAC module, PCM5122 HAT, PWM, HDMI | USB (PIO-USB socket), PS/2, NES/SNES |
| OP | [Olimex PICO-PC](https://www.olimex.com/Products/MicroPython/PICO/PICO-PC/) with a Pico 2 | HDMI, VGA (HSTX or PIO) | PWM, HDMI | USB, PS/2, NES/SNES |
| AF | [Adafruit Fruit Jam](https://www.adafruit.com/product/6200) | HDMI | TLV320 codec, HDMI | USB (PIO-USB) |
| OL | [Olimex RP2350pc](https://www.olimex.com/Products/RaspberryPi/PICO/RP2350pc/) | HDMI | ES8311 codec, HDMI | USB (on-board hub) |
| PB | FRANK PGA rev B (2.00): a PGA2350 on the M2 pinout | one-pin composite (NTSC); HDMI and VGA as M2 | I2S DAC | USB, PS/2 |

The pins of each board are in frank-sdk's board pages: [docs/boards](https://github.com/rh1tech/frank-sdk/tree/main/docs/boards).

The Core 2 (C2) is an experimental board and is not supported.

Tested so far: the FRANK M2 with HDMI. The other boards' firmwares are built, not tried.

## Features

- The current SDLPoP, with its drawing, sound and file reading rewritten for the RP2350 ([what changed](src/sdlpop/PATCHES.md)). Compared with SDLPoP on a desktop, its pictures and their timing are the same
- The game runs at the original's own speed, 12 frames a second in the levels: a frame takes 1 to 3 ms, so nothing slows it down
- A level loads in about a second
- AdLib music and effects played live, digitized sounds and the PC speaker, mixed on the second core. No pre-rendered music on the card any more
- Sound through HDMI, an I2S DAC, PWM, the board's codec or a PCM5122 DAC HAT, switchable while the game runs
- Quick save and load, any level to start from, cheats, SDLPoP's replays
- SDLPoP's fixes of the original's bugs, off by default, each one a setting
- Torch light: what is not near a torch is darker
- Level sets (mods), with their own graphics and OGG music
- USB gamepads (XInput, DualShock 4, DualSense, generic HID), NES and SNES pads; the keys can be changed in F12
- 320x200 in the middle of a 640x480 signal, or stretched over the full height as a VGA monitor showed it
- CRT effect (scanlines or an aperture grille) on the HSTX HDMI boards
- A clock that fails to start goes back to the safe ones by itself

## Hardware Requirements

- One of the boards above, or a Raspberry Pi Pico 2 (RP2350) wired as one of them
- **8MB QSPI PSRAM** (mandatory)
- **SD card**
- **PS/2 or USB keyboard**, or a gamepad

### PSRAM Options

FRANK Prince requires 8MB PSRAM to run. You can obtain PSRAM-equipped hardware in several ways:

1. **Solder a PSRAM chip** on top of the Flash chip on a Pico 2 clone (SOP-8 flash chips are only available on clones, not the original Pico 2)
2. **Build a [Nyx 2](https://rh1.tech/projects/nyx?area=nyx2)** -- a DIY RP2350 board with integrated PSRAM
3. **Purchase a [Pimoroni Pico Plus 2](https://shop.pimoroni.com/products/pimoroni-pico-plus-2?variant=42092668289107)** -- a ready-made Pico 2 with 8MB PSRAM
4. **Use a board with PSRAM on it**: FRANK Next, Z0 and Nano, Waveshare RP2350-PiZero, Fruit Jam, Olimex RP2350pc

On M1 and M2 the PSRAM chip-select pin is found from the chip package: GPIO47 on an RP2350B, GPIO19 (M1) or GPIO8 (M2) on an RP2350A.

## Firmware Files

`<board>_frank-prince_<version>.uf2` is the board's default output (HDMI), `<board>_frank-prince-<output>_<version>.uf2` another one: `vga` (HSTX: M2, OP), `vgapio` (PIO: M1, M2, OP), `composite` (M2), `cvbs` (one pin: PB).

The HDMI image is plain DVI until Settings > Sound > Output is HDMI. Del held at power-on goes back to DVI and the default clocks.

### Clocks

504 / 126 / 126 MHz (CPU / PSRAM / flash) by default; 378 MHz can be chosen in Settings > System. HDMI through PIO (M1, Z0) and composite are 504 only (`cvbs`: 501). The image starts at the safe clocks (378 / 66 / 66, or 504 / 66 / 66 where 378 has no picture) and comes back to them when a start hangs.

## SD Card Setup

1. Format an SD card as FAT32
2. Make a `prince` folder at the root of the card
3. Copy the `.DAT` files of your own copy of Prince of Persia for DOS into it (`KID.DAT`, `LEVELS.DAT`, `PV.DAT`, `TITLE.DAT`, `VDUNGEON.DAT` and the rest). The game's data is not included here

From version 1.xx: the same folder works. `prince/midi_cache` is not used any more and can be deleted.

A level set goes into `/prince/mods/NAME`, as in SDLPoP: its `.DAT` files, or a `data` folder with what it replaces, and its `mod.ini`. There are many at [popot.org](https://www.popot.org/custom_levels.php).

Saves and high scores are in `/prince` (a level set's in its own folder). `/prince/SDLPoP.ini`, if there is one, is read as SDLPoP reads it. The board's settings are in `/frank-prince.ini`:

| Key | Values | Meaning |
|-----|--------|---------|
| `cpu_mhz` | 378, 504 (default) | CPU clock |
| `psram_mhz`, `flash_mhz` | 66, 84, 100, 126 (default), 168 | Memory clocks at most (the board's top) |
| `shift_x`, `shift_y` | -32..32 | Picture shift |
| `keyboard` | 0 US, 1 UK, 2 German, 3 French | Keyboard layout |
| `autostart` | the level set's folder, or empty | What to start at boot |
| `audio` | `auto`, `hdmi`, `speaker`, `headphones`, `hat` | Sound output |
| `tv` | `pal`, `ntsc` | Composite TV system |
| `crt`, `crt_strength` | `off`, `scanlines`, `grille`; 0..10 | The CRT effect |

The rest (volumes, keys, pad, cheats, fixes) is easier to set in F12.

## Controls

| Key | Action |
|-----|--------|
| Left, Right | Run |
| Shift + Left, Right | A careful step |
| Up | Jump, climb up |
| Down | Crouch, climb down |
| Shift | Grip a ledge, pick up, drink; strike with the sword |
| Up, Down in a fight | Block, put the sword away |
| Space | Time left |
| Esc | Pause |
| F6, F9 | Quick save, quick load |
| Ctrl+A, Ctrl+R | Restart the level, the game |
| Ctrl+G, Ctrl+L | Save the game (level 3 on), load it (on the title) |
| Ctrl+S, Ctrl+V | Sound, replay recording |
| **F12** | Menu over the game, Settings |

- USB pad: stick or D-pad moves, A jumps, Y crouches, B, X and the shoulders act; Start pauses, Back is F12's menu
- NES / SNES pad: D-pad moves and jumps, A and B act; Start pauses, Select is F12's menu

### On the title

- **Alt+F1..F12**: Start at level 1-12
- **Alt+Shift+F1**: Start at level 13
- **Alt+Shift+F2**: Start at level 14

### Cheat Mode

- **Alt+Esc**: Toggle cheat mode on/off (or Settings > Game > Cheats)

When cheat mode is enabled:
- **Shift+L**: Skip to next level
- **K**: Kill current guard
- **R**: Resurrect kid
- **Shift+T**: Add max hit point (big potion)
- **Shift+S**: Restore hit point (small potion)
- **Shift+W**: Feather fall (slow falling)
- **Shift+I**: Flip screen upside down
- **Shift+B**: Toggle blind mode
- **+/-** (numpad): Add/subtract time
- **H/J/U/N**: View room left/right/up/down
- **Ctrl+B**: Return view to kid's room
- **C**: Show current room info
- **Shift+C**: Show adjacent room info

## Building

Needs the [Pico SDK](https://github.com/raspberrypi/pico-sdk) (2.0+, `PICO_SDK_PATH`) and the ARM GCC toolchain.

```bash
git clone --recursive https://github.com/rh1tech/frank-prince.git
cd frank-prince
./build.sh M2                              # HDMI, into ./build
./build.sh M2 -DFRANK_VIDEO_OUT=vga        # another output
./release.sh 2.00                          # every board and output, into release/
```

| Option | Description |
|--------|-------------|
| `-DFRANK_BOARD=M2` | M1 M2 NA NB FZ FN Z0 OP AF OL PB |
| `-DFRANK_VIDEO_OUT=hdmi` | `hdmi`, `vga`, `composite` or `cvbs`, where the board has it |
| `-DFRANK_VGA_BACKEND=hstx` | VGA through `hstx` or `pio` |
| `-DFRANK_CONSOLE=usb` | Development: the native USB is a serial console (`~BOOT~` reboots into BOOTSEL) |
| `-DPRINCE_BENCH=1` | Development: the time each picture takes, on the console |

`tools/host_render.sh` draws the menus and `tools/host_game.sh` runs the game on the desktop, both to PNGs; `tools/host_compare.sh` compares it with SDLPoP, picture by picture.

Flashing: hold BOOTSEL while powering up, then copy the UF2 to the `RP2350` drive or `picotool load -v -x FILE.uf2`.

## License

GNU General Public License v3. See [LICENSE](LICENSE).

- Prince of Persia by Jordan Mechner (Broderbund, 1990)
- [SDLPoP](https://github.com/NagyD/SDLPoP) by David Nagy and its contributors (GPL-3.0): `src/sdlpop`
- [EMU8950](https://github.com/digital-sound-antiques/emu8950) by Mitsutaka Okazaki (MIT), with Graham Sanderson's changes from [rp2040-doom](https://github.com/kilograham/rp2040-doom)
- stb_vorbis by Sean Barrett (public domain)
- [frank-sdk](https://github.com/rh1tech/frank-sdk) (MIT): board support, video, audio, input and storage, with their own credits
- [Inter](https://rsms.me/inter/) by Rasmus Andersson (OFL, `fonts/OFL.txt`); the logo is set in [Almendra](https://fonts.google.com/specimen/Almendra) by Ana Sanfelippo (OFL, `fonts/OFL-Almendra.txt`)

## Author

Mikhail Matveev <xtreme@rh1.tech>
