#!/bin/bash
# frank-prince — the port against SDLPoP itself (on SDL2), picture by picture
# in true colour, over the same clock and keys (tools/host_game.sh).
#
#   UP=/path/to/SDLPoP tools/host_compare.sh OUT_DIR [SCENE ...]
#
# Each scene is ENV|SECONDS|KEYS|ARGUMENTS; without any, the list below: the
# title and demo, every level played by a script of random keys (the same on
# both sides), the fixes on, the copy protection. ONLY=regex takes some of it.
# MODS=/path/to/mods: for scenes with "mod NAME".
# SPDX-License-Identifier: GPL-3.0-or-later
cd "$(dirname "$0")/.."
OUT=$1; shift
export UP DATA=${DATA:-$UP/data}
scenes() {
    echo '|150|-|seed=1'
    echo 'COPYPROT=1|60|9000:4,12000:28|megahit 2 seed=5'
    for l in $(seq 1 14); do
        for fix in '' 'ENHANCED=1'; do
            echo "$fix|100|$(python3 - "$l$fix" <<'PY'
import random, sys
r = random.Random(sys.argv[1])
t, k = 3000, []
while t < 98000:
    hid = r.choice(['4f', '4f', '4f', '50', '52', '52', '51', 'e5'])
    hold = r.choice([80, 200, 600, 1500])
    mods = 2 if hid == 'e5' else 0
    k.append(f'{t}:{hid}:{mods}:{hold}')
    if r.random() < .3: k.append(f'{t + 60}:{r.choice(["e5", "52"])}:0:{hold}')
    t += hold + r.choice([50, 150, 400])
print(','.join(k))
PY
)|megahit $l seed=$l"
        done
    done
}
# the replays SDLPoP tests itself with, and tours with the cheats: every room
# (H J U N), flips, blind, feather fall, quick save and load, the next level
more() {
    n=0
    for f in "$UP"/doc/replays-testcases/*.p1r; do n=$((n + 1)); echo "|60|-|r$n.p1r"; done
    for i in 1 2 3 4 5 6 7 8; do
        echo "$([ $((i % 2)) = 0 ] && echo ENHANCED=1)|150|$(python3 - "$i" <<'PY'
import random, sys
r = random.Random('tour' + sys.argv[1])
t, k, n = 3000, [], 0
moves = ['b', 'd', '18', '11', 'b', 'd', '18', '11', '4f', '50', '52', 'e', '3f', '42', '6']
shifted = ['17', '16', '1a', 'c', '5', 'e5']
while t < 146000:
    n += 1
    if n % 45 == 0: k.append(f'{t}:f:2')
    elif r.random() < .15: k.append(f'{t}:{r.choice(shifted)}:2')
    else: k.append(f'{t}:{r.choice(moves)}:0:{r.choice([80, 300])}')
    t += r.choice([150, 300, 450])
print(','.join(k))
PY
)|megahit $((i * 2 - 1)) seed=$i"
    done
}
one() {
    IFS='|' read -r env secs keys args <<< "$2"
    d=$OUT/$1
    mkdir -p "$d/ref/run" "$d/port/run"
    for side in ref port; do ln -sfn "$DATA" "$d/$side/run/data"; cp "$OUT/$side/game" "$d/$side/game"
        rm -f "$d/$side"/run/*.SAV "$d/$side"/run/*.HOF "$d/$side"/.SDLPoP/*.SAV "$d/$side"/.SDLPoP/*.HOF   # an earlier run's
        n=0
        for f in "$UP"/doc/replays-testcases/*.p1r; do n=$((n + 1)); ln -sf "$f" "$d/$side/run/r$n.p1r"; done
        [ -n "$MODS" ] && ln -sfn "$MODS" "$d/$side/run/mods"
    done
    echo "$secs @ 0 $keys $args" > "$d/args"; echo "$env" > "$d/env"
    (env $env RUN=1 bash tools/host_game.sh "$d/ref" "$secs" 0 "$keys" $args > "$d/ref.log" 2>&1) &
    (unset UP; env $env RUN=1 bash tools/host_game.sh "$d/port" "$secs" 0 "$keys" $args > "$d/port.log" 2>&1)
    wait
    python3 - "$d" "$1 $env $args" <<'PY'
import sys
d, name = sys.argv[1:]
a, b = ([l.split() for l in open(f'{d}/{s}/frames.txt')] for s in ('ref', 'port'))
n = next((i for i, (x, y) in enumerate(zip(a, b)) if x[2] != y[2]), min(len(a), len(b)))
late = max((abs(int(x[0]) - int(y[0])) for x, y in zip(a[:n], b[:n])), default=0)
san = sum('runtime error' in l or 'ERROR: Addr' in l for l in open(f'{d}/port.log', errors='replace'))
ok = n == len(a) == len(b)
print(f"{'same     ' if ok else 'DIFFERENT'} {name}: {n} of {len(a)}/{len(b)} pictures" + ('' if ok else f", first at {a[n][0] if n < len(a) else '-'} ms") + (f', {late} ms apart' if late else '') + (f', {san} sanitizer lines' if san else ''))
PY
}
if [ "$1" = one ]; then shift; one "$@"; exit; fi
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
export OUT
(bash tools/host_game.sh "$OUT/ref" 1 0 - seed=1 > "$OUT/ref.log" 2>&1) &
(unset UP; bash tools/host_game.sh "$OUT/port" 1 0 - seed=1 > "$OUT/port.log" 2>&1)
wait
n=0
if [ $# -gt 0 ]; then printf '%s\n' "$@"; else (scenes; more) | grep -E "${ONLY:-.}"; fi | while read -r s; do n=$((n + 1)); printf '%s\0%s\0' "$n" "$s"; done |
    xargs -0 -n 2 -P "${JOBS:-6}" bash tools/host_compare.sh "$OUT" one
