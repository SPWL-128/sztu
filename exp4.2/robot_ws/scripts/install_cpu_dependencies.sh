#!/usr/bin/env bash
# Install distribution packages only. LibTorch is supplied in the bundle.
set -euo pipefail
CPU_WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CPU_MIRROR=ustc
CPU_ACTION=install
while (($#)); do
    case "$1" in
        --mirror) CPU_MIRROR="${2:?--mirror requires ustc or system}"; shift 2 ;;
        --check) CPU_ACTION=check; shift ;;
        --simulate) CPU_ACTION=simulate; shift ;;
        *) echo "用法：bash $0 [--mirror ustc|system] [--check|--simulate]" >&2; exit 2 ;;
    esac
done
source /etc/os-release
if [[ "$ID" != ubuntu || "$VERSION_ID" != 22.04 || "$(dpkg --print-architecture)" != amd64 ]]; then
    echo '此部署包仅适用于 Ubuntu 22.04 amd64/x86_64。' >&2
    exit 1
fi
mapfile -t CPU_PACKAGES < <(sed '/^[[:space:]]*#/d; /^[[:space:]]*$/d' "$CPU_WORKSPACE/deploy/apt-packages.txt")
if [[ "$CPU_ACTION" == check ]]; then
    CPU_MISSING=()
    for package in "${CPU_PACKAGES[@]}"; do
        [[ "$(dpkg-query -W -f='${Status}' "$package" 2>/dev/null || true)" == 'install ok installed' ]] || CPU_MISSING+=("$package")
    done
    if ((${#CPU_MISSING[@]})); then
        printf '缺少软件包：%s\n' "${CPU_MISSING[@]}" >&2
        exit 1
    fi
    echo 'APT 顶层依赖均已安装。'
    exit 0
fi
CPU_APT_OPTIONS=()
CPU_APT_DIR=''
CPU_SUDO=()
[[ "$CPU_ACTION" != install ]] || CPU_SUDO=(sudo)
if [[ "$CPU_MIRROR" == ustc ]]; then
    CPU_ROS_KEY="$CPU_WORKSPACE/deploy/ros-archive-keyring.gpg"
    [[ -f "$CPU_ROS_KEY" ]] || CPU_ROS_KEY=/usr/share/keyrings/ros-archive-keyring.gpg
    if [[ ! -f "$CPU_ROS_KEY" ]]; then
        echo '缺少 ROS 仓库公钥；请使用完整部署包，或 --mirror system 使用已配置的 ROS 源。' >&2
        exit 1
    fi
    CPU_APT_DIR="$(mktemp -d /tmp/unitree-cpu-apt.XXXXXX)"
    chmod 755 "$CPU_APT_DIR"
    cp "$CPU_ROS_KEY" "$CPU_APT_DIR/ros-key.gpg"
    chmod 644 "$CPU_APT_DIR/ros-key.gpg"
    mkdir -p "$CPU_APT_DIR/lists/partial"
    cat > "$CPU_APT_DIR/sources.list" <<EOF
deb [arch=amd64 signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] https://mirrors.ustc.edu.cn/ubuntu/ jammy main restricted universe multiverse
deb [arch=amd64 signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] https://mirrors.ustc.edu.cn/ubuntu/ jammy-updates main restricted universe multiverse
deb [arch=amd64 signed-by=/usr/share/keyrings/ubuntu-archive-keyring.gpg] https://mirrors.ustc.edu.cn/ubuntu/ jammy-security main restricted universe multiverse
deb [arch=amd64 signed-by=$CPU_APT_DIR/ros-key.gpg] https://mirrors.ustc.edu.cn/ros2/ubuntu/ jammy main
EOF
    CPU_APT_OPTIONS=(-o "Dir::Etc::sourcelist=$CPU_APT_DIR/sources.list"
        -o Dir::Etc::sourceparts=- -o "Dir::State::lists=$CPU_APT_DIR/lists"
        -o Acquire::Retries=3 -o APT::Update::Error-Mode=any)
    # Only the unique temporary index created above is removed.
    trap '"${CPU_SUDO[@]}" rm -rf -- "$CPU_APT_DIR"' EXIT
elif [[ "$CPU_MIRROR" != system ]]; then
    echo '--mirror 仅支持 ustc 或 system。' >&2
    exit 2
fi
if [[ "$CPU_ACTION" == simulate && "$CPU_MIRROR" == system ]]; then
    apt-get --simulate --no-install-recommends --no-remove install "${CPU_PACKAGES[@]}"
    exit 0
fi
"${CPU_SUDO[@]}" apt-get "${CPU_APT_OPTIONS[@]}" update
if [[ "$CPU_ACTION" == simulate ]]; then
    apt-get "${CPU_APT_OPTIONS[@]}" --simulate --no-install-recommends --no-remove install "${CPU_PACKAGES[@]}"
else
    sudo apt-get "${CPU_APT_OPTIONS[@]}" --no-install-recommends --no-remove install "${CPU_PACKAGES[@]}"
fi
