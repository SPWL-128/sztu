#!/usr/bin/env bash
# Install CPU-only LibTorch 2.3.0 with the cxx11 ABI required by ROS 2 Humble.
# Usage:
#   scripts/install_libtorch_cpu.sh [--dest DIR] [--archive ZIP] [--force]
# Environment overrides:
#   LIBTORCH_URL, LIBTORCH_SHA256
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="$ROOT/.deps"
ARCHIVE=""
FORCE=0

usage() {
  cat <<'USAGE'
usage: scripts/install_libtorch_cpu.sh [--dest DIR] [--archive ZIP] [--force]

  --dest DIR      install root (default: <repo>/.deps)
  --archive ZIP   use a local zip instead of downloading
  --force         reinstall even if the target already exists
USAGE
}

while [ "$#" -gt 0 ]; do
  case "$1" in
    --dest) DEST="$2"; shift 2 ;;
    --archive) ARCHIVE="$2"; shift 2 ;;
    --force) FORCE=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

VERSION="2.3.0"
DIR_NAME="libtorch-cpu-${VERSION}"
URL="${LIBTORCH_URL:-https://download.pytorch.org/libtorch/cpu/libtorch-cxx11-abi-shared-with-deps-${VERSION}%2Bcpu.zip}"
SHA256="${LIBTORCH_SHA256:-f60009d2a74b6c8bdb174e398c70d217b7d12a4d3d358cd1db0690b32f6e193b}"
TARGET="$DEST/$DIR_NAME"
CONFIG="$TARGET/share/cmake/Torch/TorchConfig.cmake"

if [ -f "$CONFIG" ] && [ "$FORCE" -eq 0 ]; then
  echo "[libtorch] already installed: $TARGET"
  exit 0
fi

for tool in unzip sha256sum; do
  if ! command -v "$tool" >/dev/null 2>&1; then
    echo "[libtorch] missing tool: $tool" >&2
    exit 1
  fi
done

TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

ZIP="$ARCHIVE"
if [ -z "$ZIP" ]; then
  ZIP="$TMP_DIR/libtorch.zip"
  if command -v curl >/dev/null 2>&1; then
    echo "[libtorch] downloading $URL"
    curl -L --fail --retry 3 -o "$ZIP" "$URL"
  elif command -v wget >/dev/null 2>&1; then
    echo "[libtorch] downloading $URL"
    wget -O "$ZIP" "$URL"
  else
    echo "[libtorch] curl or wget is required" >&2
    exit 1
  fi
fi

if [ ! -f "$ZIP" ]; then
  echo "[libtorch] archive not found: $ZIP" >&2
  exit 1
fi

echo "[libtorch] verifying sha256"
echo "$SHA256  $ZIP" | sha256sum -c -

mkdir -p "$DEST"
rm -rf "$TARGET"
unzip -q "$ZIP" -d "$TMP_DIR/extract"

if [ ! -d "$TMP_DIR/extract/libtorch" ]; then
  echo "[libtorch] archive does not contain libtorch/" >&2
  exit 1
fi

mv "$TMP_DIR/extract/libtorch" "$TARGET"
if [ ! -f "$CONFIG" ]; then
  echo "[libtorch] invalid install, missing: $CONFIG" >&2
  exit 1
fi

echo "[libtorch] installed: $TARGET"
