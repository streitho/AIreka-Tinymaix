#!/usr/bin/env bash
# Build AIreka-Tinymaix firmware (.bin + drag-and-drop .uf2) for Sipeed M0sense (BL702).
# Automatically uses Debian proot RISC-V toolchain when run from Termux on Android.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_NAME="${1:-aireka_tinymaix}"

if [ "$APP_NAME" = "clean" ]; then
    rm -rf "$ROOT_DIR/bl_mcu_sdk/build" "$ROOT_DIR/bl_mcu_sdk/out" "$ROOT_DIR/dist/"*.bin "$ROOT_DIR/dist/"*.uf2
    echo "[build] Cleaned build artifacts."
    exit 0
fi

if [ "$APP_NAME" = "all" ]; then
    "$0" aireka_tinymaix
    "$0" aireka_tinymaix_ble
    exit 0
fi

# If running inside Termux Android host (not inside Linux/Debian), re-invoke inside Debian proot
if [ -d "/data/data/com.termux" ] && [ ! -f "/etc/debian_version" ]; then
    if ! command -v riscv64-unknown-elf-gcc >/dev/null 2>&1 && ! command -v riscv32-esp-elf-gcc >/dev/null 2>&1; then
        echo "[build] Termux detected — building inside Debian proot RISC-V environment..."
        exec proot-distro login debian -- bash -lc "cd '$ROOT_DIR' && ./build.sh '$APP_NAME'"
    fi
fi

# Auto-add Espressif or xPack RISC-V GCC to PATH if present
for tc_dir in /root/.espressif/tools/riscv32-esp-elf/*/riscv32-esp-elf/bin /opt/riscv/bin; do
    if [ -d "$tc_dir" ]; then
        export PATH="$tc_dir:$PATH"
    fi
done

"$ROOT_DIR/tools/setup_sdk.sh"

if [ ! -f "$ROOT_DIR/apps/$APP_NAME/CMakeLists.txt" ]; then
    echo "[build] Error: apps/$APP_NAME/CMakeLists.txt not found" >&2
    exit 1
fi

BLE_LIB="std"
if [ "$APP_NAME" = "aireka_tinymaix_ble" ]; then
    BLE_LIB="m0s1s"
fi

echo "[build] Building apps/$APP_NAME for Sipeed M0sense (BL702)..."
cd "$ROOT_DIR/bl_mcu_sdk"
rm -rf build
make APP="$APP_NAME" APP_DIR="../apps" BOARD=bl702_iot \
     SUPPORT_FLOAT=y SUPPORT_USBSTDIO_ENABLE=y SUPPORT_BLECONTROLLER_LIB="$BLE_LIB"

BIN_OUT="$ROOT_DIR/bl_mcu_sdk/out/../apps/$APP_NAME/${APP_NAME}_bl702.bin"
if [ ! -f "$BIN_OUT" ]; then
    BIN_OUT="$(find "$ROOT_DIR/bl_mcu_sdk/out" -name "${APP_NAME}_bl702.bin" | head -n 1)"
fi

mkdir -p "$ROOT_DIR/dist"
cp -f "$BIN_OUT" "$ROOT_DIR/dist/${APP_NAME}_bl702.bin"
python3 "$ROOT_DIR/tools/uf2_conv.py" "$ROOT_DIR/dist/${APP_NAME}_bl702.bin" "$ROOT_DIR/dist/${APP_NAME}.uf2"

ls -lh "$ROOT_DIR/dist/${APP_NAME}_bl702.bin" "$ROOT_DIR/dist/${APP_NAME}.uf2"
