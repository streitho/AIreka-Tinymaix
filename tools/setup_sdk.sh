#!/usr/bin/env bash
# Fetches Bouffalo Lab bl_mcu_sdk v1.4.5 (4b4e4c9544) and applies all Sipeed M0sense + AIreka patches.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SDK_DIR="$ROOT_DIR/bl_mcu_sdk"
SDK_COMMIT="4b4e4c95449e902206e0d92025c6dc05f3e355d5"
SDK_REPO="https://github.com/bouffalolab/bouffalo_sdk.git"

if [ -d "$SDK_DIR/.git" ]; then
    echo "[setup_sdk] bl_mcu_sdk already initialized at $SDK_DIR"
    exit 0
fi

echo "[setup_sdk] Fetching bl_mcu_sdk ($SDK_COMMIT)..."
rm -rf "$SDK_DIR"
mkdir -p "$SDK_DIR"
cd "$SDK_DIR"
git init -q
git remote add origin "$SDK_REPO"
git fetch --depth 1 origin "$SDK_COMMIT"
git checkout -q FETCH_HEAD

git config user.email "aireka@sipeed.local"
git config user.name "AIreka-Tinymaix"
echo "[setup_sdk] Applying M0sense & AIreka SDK patches..."
git am --keep-cr "$ROOT_DIR/misc/sdk_patch/"*.patch
echo "[setup_sdk] Ready!"
