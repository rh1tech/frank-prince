#!/bin/bash
#
# release.sh - Build release variants of frank-prince
#
# Creates UF2 files for every frank-sdk board with a picture (M1 M2 NA NB FZ FN
# Z0 OP TW AF OL PB), each output it has (HDMI, plain DVI on the same image
# while the sound is not on HDMI; VGA on M1/M2/PC, both back-ends on M2/PC;
# composite on M2; the one-pin composite on PB).
#
# Output format (frank-neogeo's): <board>_frank-prince_A_BB.uf2 for HDMI,
# every board's default; <board>_frank-prince-<output>_A_BB.uf2 for the
# others (vga, vgapio, composite, cvbs)
#   A  = Major version
#   BB = Minor version (zero-padded)
#

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# Colors
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m' # No Color

# Version file
VERSION_FILE="version.txt"

# Read last version or initialize
if [[ -f "$VERSION_FILE" ]]; then
    read -r LAST_MAJOR LAST_MINOR < "$VERSION_FILE"
else
    LAST_MAJOR=1
    LAST_MINOR=0
fi

# Calculate next version (for default suggestion)
NEXT_MINOR=$((LAST_MINOR + 1))
NEXT_MAJOR=$LAST_MAJOR
if [[ $NEXT_MINOR -ge 100 ]]; then
    NEXT_MAJOR=$((NEXT_MAJOR + 1))
    NEXT_MINOR=0
fi

# Version input: from command line arg or interactive prompt
echo ""
echo -e "${CYAN}┌─────────────────────────────────────────────────────────────────┐${NC}"
echo -e "${CYAN}│                    frank-prince Release Builder                 │${NC}"
echo -e "${CYAN}└─────────────────────────────────────────────────────────────────┘${NC}"
echo ""
echo -e "Last version: ${YELLOW}${LAST_MAJOR}.$(printf '%02d' $LAST_MINOR)${NC}"
echo ""

DEFAULT_VERSION="${NEXT_MAJOR}.$(printf '%02d' $NEXT_MINOR)"
if [[ -n "$1" ]]; then
    INPUT_VERSION="$1"
    echo -e "Version from command line: ${GREEN}${INPUT_VERSION}${NC}"
else
    read -p "Enter version [default: $DEFAULT_VERSION]: " INPUT_VERSION
    INPUT_VERSION=${INPUT_VERSION:-$DEFAULT_VERSION}
fi

# Parse version (handle both "1.00" and "1 00" formats)
if [[ "$INPUT_VERSION" == *"."* ]]; then
    MAJOR="${INPUT_VERSION%%.*}"
    MINOR="${INPUT_VERSION##*.}"
else
    read -r MAJOR MINOR <<< "$INPUT_VERSION"
fi

# Remove leading zeros for arithmetic, then re-pad
MINOR=$((10#$MINOR))
MAJOR=$((10#$MAJOR))

# Validate
if [[ $MAJOR -lt 1 ]]; then
    echo -e "${RED}Error: Major version must be >= 1${NC}"
    exit 1
fi
if [[ $MINOR -lt 0 || $MINOR -ge 100 ]]; then
    echo -e "${RED}Error: Minor version must be 0-99${NC}"
    exit 1
fi

# Format version string
VERSION="${MAJOR}_$(printf '%02d' $MINOR)"
echo ""
echo -e "${GREEN}Building release version: ${MAJOR}.$(printf '%02d' $MINOR)${NC}"

# Save new version
echo "$MAJOR $MINOR" > "$VERSION_FILE"

# Create release directory
RELEASE_DIR="$SCRIPT_DIR/release"
mkdir -p "$RELEASE_DIR"

# Build configurations: "BOARD OUTPUT [BACKEND]". One image each: it starts
# at the safe clocks (378 / 66 / 66 MHz; PIO HDMI and composite 504) and runs
# at the settings' (504 / 126 / 126 by default). VGA: hstx (DispHSTX,
# GPIO12-19) and pio (any pins). No DVI images (the HDMI image is DVI while
# the sound is not on HDMI). The UKTailwind (TW) is left out: frank-sdk marks
# it unstable.
CONFIGS=()
for b in M1 M2 NA NB FZ FN Z0 OP AF OL; do CONFIGS+=("$b hdmi"); done
CONFIGS+=("M2 vga hstx" "M2 vga pio" "OP vga hstx" "OP vga pio" "M1 vga pio" "M2 composite" "PB cvbs")

BUILD_COUNT=0
TOTAL_BUILDS=${#CONFIGS[@]}

echo ""
echo -e "${YELLOW}Building $TOTAL_BUILDS firmware variants...${NC}"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"

for config in "${CONFIGS[@]}"; do
    read -r BOARD OUT BACKEND <<< "$config"
    BUILD_COUNT=$((BUILD_COUNT + 1))
    EXTRA=()
    [[ -n "$BACKEND" ]] && EXTRA=(-DFRANK_VGA_BACKEND="$BACKEND")

    echo ""
    echo -e "${CYAN}[$BUILD_COUNT/$TOTAL_BUILDS] $BOARD $OUT $BACKEND${NC}"

    rm -rf build
    if cmake -S . -B build -DFRANK_BOARD="$BOARD" -DFRANK_VIDEO_OUT="$OUT" \
            "${EXTRA[@]}" -DCMAKE_BUILD_TYPE=Release > /dev/null 2>&1 && cmake --build build -j8 > /dev/null 2>&1; then
        # build/<board>_prince_<output>.uf2 -> <board>_frank-prince[-<output>]_<version>.uf2
        UF2=$(ls build/*_prince_*.uf2 | head -1)
        NAME=$(basename "$UF2" .uf2)
        B=${NAME%%_prince_*}
        O=${NAME##*_prince_}
        SUFFIX=""
        [[ "$O" != hdmi ]] && SUFFIX="-$O"
        OUTPUT_NAME="${B}_frank-prince${SUFFIX}_${VERSION}.uf2"
        cp "$UF2" "$RELEASE_DIR/$OUTPUT_NAME"
        echo -e "  ${GREEN}✓ Success${NC} → release/$OUTPUT_NAME"
    else
        echo -e "  ${RED}✗ Build failed${NC}"
    fi
done

# Clean up build directory
rm -rf build

echo ""
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo -e "${GREEN}Release build complete!${NC}"
echo ""
echo "Release files in: $RELEASE_DIR/"
echo ""
ls -la "$RELEASE_DIR"/*_frank-prince*_${VERSION}.uf2 2>/dev/null | awk '{print "  " $9 " (" $5 " bytes)"}'
echo ""
echo -e "Version: ${CYAN}${MAJOR}.$(printf '%02d' $MINOR)${NC}"
