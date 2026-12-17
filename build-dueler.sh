#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Build Dueler from source: open-smc-mixer at the commit below, plus platform/open-smc-mixer.patch
# (USB and Bluetooth audio, the build flags) and Dueler itself (firmware/drone_*), then package
# the images the installer writes into docs/firmware/.
#
#   ./build-dueler.sh            # clones open-smc-mixer into build/open-smc-mixer on first use
#   DUELER_SRC=/path/to/checkout ./build-dueler.sh
#
# Needs Docker (linux/amd64 emulation on Apple silicon) and JieLi's Linux toolchain and post-build
# tools, which cannot be redistributed: unpack them into the checkout's tools/jl-toolchain and
# tools/jl-postbuild (open-smc-mixer's fw/README.md, "Building").
set -euo pipefail

project=$(cd "$(dirname "$0")" && pwd)
upstream=https://github.com/blen2r/open-smc-mixer
commit=45ae04f48986835e1613911c5627b11adb2eada6
src="${DUELER_SRC:-$project/build/open-smc-mixer}"
out="$project/build"
mkdir -p "$out"

if [ ! -d "$src/.git" ]; then
    git clone "$upstream" "$src"
    git -C "$src" checkout -q "$commit"
    git -C "$src" submodule update --init --recursive
fi
cd "$src"
# The patch goes on once; a checkout that already has it is left as it is.
if git apply --check "$project/platform/open-smc-mixer.patch" 2>/dev/null; then
    git apply "$project/platform/open-smc-mixer.patch"
elif ! git apply --reverse --check "$project/platform/open-smc-mixer.patch" 2>/dev/null; then
    echo "platform/open-smc-mixer.patch does not apply to $src (expected commit $commit)" >&2
    exit 2
fi
cp "$project"/firmware/drone_audio.{c,h} "$project"/firmware/drone_synth.{c,h} fw/smcpad/examples/mixer/

# The packaging takes its directory template (VM, BTIF, EXIF and USRFLASH entries, cfg_tool.bin)
# from a flash image; our own bootloader area has the mixer's, so no M-VAVE file is needed.
template="$out/template.bin"
python3 - "$project/docs/firmware/boot_area.bin" "$template" <<'EOF'
import sys
area = open(sys.argv[1], "rb").read()
open(sys.argv[2], "wb").write(b"\xff" * 0x1000 + area)
EOF

BOARD=mixer fw/boot/build.sh
SMCPAD_OUT="$out/app" BOARD=mixer TEXT_BASE=0x1E08120 SMCPAD_TINYUSB=1 SMCPAD_USB_AUDIO=1 \
    SMCPAD_BT_AUDIO=1 SMCPAD_BT_AUDIO_FULL_STACK=1 fw/build.sh
MIXER_STOCK_DUMP="$template" MIXER_FLASH_DIR="$out/flash" BOARD=mixer host/package_fw.sh bootonly
MIXER_STOCK_DUMP="$template" MIXER_APP_BIN="$out/app/app.bin" MIXER_FLASH_DIR="$out/flash" BOARD=mixer \
    host/package_fw.sh mixerapp

echo
echo "built: $out/flash/mixer_area.bin (the application, DFU alt 0)"
echo "       $out/flash/boot_area.bin  (the bootloader area the installer stages)"
echo "       fw/boot/out-mixer/install.bin in $src (the one-shot installer)"
echo "To publish: copy them to docs/firmware/ as dueler.bin, boot_area.bin and install.bin,"
echo "then run tools/make_site.py."
