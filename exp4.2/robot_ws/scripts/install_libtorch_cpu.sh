#!/usr/bin/env bash
# Install the pinned Linux x86_64 C++11-ABI CPU runtime inside the workspace.
set -euo pipefail
CPU_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CPU_TORCH_VERSION=2.3.0
CPU_TORCH_DEST="${1:-$CPU_WORKSPACE/.deps/libtorch-cpu-$CPU_TORCH_VERSION}"
CPU_ARCHIVE="$CPU_WORKSPACE/.deps/downloads/libtorch-cxx11-abi-$CPU_TORCH_VERSION-cpu.zip"
CPU_ARCHIVE_NAME="libtorch-cxx11-abi-shared-with-deps-$CPU_TORCH_VERSION%2Bcpu.zip"
# SHA256 of the pinned archive retrieved from the official PyTorch endpoint.
CPU_ARCHIVE_SHA256=f60009d2a74b6c8bdb174e398c70d217b7d12a4d3d358cd1db0690b32f6e193b

if [[ "$(uname -s)" != Linux || "$(uname -m)" != x86_64 ]]; then
    echo '此下载脚本仅支持 Linux x86_64；其他架构请自行安装匹配的 CPU LibTorch。' >&2
    exit 1
fi
if [[ -f "$CPU_TORCH_DEST/share/cmake/Torch/TorchConfig.cmake" ]]; then
    echo "已安装 LibTorch：$CPU_TORCH_DEST"
    exit 0
fi
if [[ -e "$CPU_TORCH_DEST" ]]; then
    echo "目标路径已存在但不是完整的 LibTorch 安装：$CPU_TORCH_DEST" >&2
    exit 1
fi
for dependency in curl unzip sha256sum; do
    command -v "$dependency" >/dev/null || { echo "请先安装 $dependency" >&2; exit 1; }
done
mkdir -p "$(dirname "$CPU_ARCHIVE")" "$(dirname "$CPU_TORCH_DEST")"
touch "$CPU_WORKSPACE/.deps/COLCON_IGNORE"
if [[ ! -f "$CPU_ARCHIVE" ]]; then
    # Both endpoints are operated by PyTorch. TLS verification stays enabled.
    for host in https://download.pytorch.org https://download-r2.pytorch.org; do
        echo "下载 CPU LibTorch $CPU_TORCH_VERSION：$host"
        if curl --fail --location --retry 1 --retry-all-errors --connect-timeout 15 --max-time 600 \
            --output "$CPU_ARCHIVE.part" "$host/libtorch/cpu/$CPU_ARCHIVE_NAME"; then
            mv "$CPU_ARCHIVE.part" "$CPU_ARCHIVE"
            break
        fi
    done
fi
if [[ ! -f "$CPU_ARCHIVE" ]]; then
    echo '下载失败；可从 PyTorch 官网获取同名 CPU 安装包，再通过 LIBTORCH_ROOT 指定解压目录。' >&2
    exit 1
fi
printf '%s  %s\n' "$CPU_ARCHIVE_SHA256" "$CPU_ARCHIVE" | sha256sum --check --status || {
    echo "安装包校验失败，请检查或重新下载：$CPU_ARCHIVE" >&2
    exit 1
}
unzip -tq "$CPU_ARCHIVE" >/dev/null
CPU_EXTRACT_DIR="$(mktemp -d "$(dirname "$CPU_TORCH_DEST")/.libtorch-extract.XXXXXX")"
trap 'rm -rf -- "$CPU_EXTRACT_DIR"' EXIT
unzip -q "$CPU_ARCHIVE" -d "$CPU_EXTRACT_DIR"
test -f "$CPU_EXTRACT_DIR/libtorch/lib/libtorch_cpu.so"
test -f "$CPU_EXTRACT_DIR/libtorch/share/cmake/Torch/TorchConfig.cmake"
if [[ -f "$CPU_EXTRACT_DIR/libtorch/lib/libtorch_cuda.so" ]]; then
    echo '安装包意外包含 CUDA 库，已停止安装。' >&2
    exit 1
fi
mv "$CPU_EXTRACT_DIR/libtorch" "$CPU_TORCH_DEST"
echo "CPU LibTorch 安装完成：$CPU_TORCH_DEST"
