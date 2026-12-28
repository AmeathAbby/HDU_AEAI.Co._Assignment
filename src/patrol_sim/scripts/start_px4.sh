#!/usr/bin/env bash
set -euo pipefail

# PX4 安装路径由 launch 传入。
px4_root="${PX4_SITL_ROOT:?请在 launch 中设置 PX4_SITL_ROOT}"
build="$px4_root/build/px4_sitl_default"

if [[ ! -x "$build/bin/px4" || ! -d "$build/etc" ]]; then
    echo "找不到可用的 PX4 SITL 构建：$build" >&2
    exit 1
fi
mkdir -p "$build/rootfs"
cd "$build/rootfs"
# 倍速为 1 时使用 SITL 默认超时，避免 rcS 依赖可选的 bc。
if [[ "${PX4_SIM_SPEED_FACTOR:-}" == 1 ]]; then
    unset PX4_SIM_SPEED_FACTOR
fi
export PX4_SIM_MODEL=gazebo-classic_iris
exec "$build/bin/px4" -d "$build/etc"