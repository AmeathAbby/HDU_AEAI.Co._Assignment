#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mask=${1-1111}
if [[ $# -gt 1 || ! "$mask" =~ ^[01]{4}$ ]]; then
    echo "用法: bash run.sh [四位开关，例如 1101，顺序为左上、左下、右上、右下]" >&2
    exit 2
fi
task=$(cat <<'INNER'
set -eo pipefail
source /opt/ros/noetic/setup.bash
chmod +x src/*/scripts/*.py src/patrol_sim/scripts/start_px4.sh
catkin_make -j2
source devel/setup.bash
for root in "$PATROL_PX4" /home/ameath/ROS_Projects/project1/.container-home/px4-noetic-ground-check /home/ameath/PX4-Autopilot; do
  if [[ -n "$root" && -x "$root/build/px4_sitl_default/bin/px4" && -f "$root/build/px4_sitl_default/build_gazebo-classic/libgazebo_mavlink_interface.so" ]]; then
    source "$root/Tools/simulation/gazebo-classic/setup_gazebo.bash" "$root" "$root/build/px4_sitl_default"
    # Ameath 使用与宿主机内核驱动匹配的 GLX 库，其他环境沿用系统渲染设置。
    if [[ -f /.dockerenv && -r /proc/driver/nvidia/version ]]; then
      version=$(awk '/^NVRM/ {for(i=1;i<=NF;i++) if ($i ~ /^[0-9]+[.][0-9.]+$/) {print $i; exit}}' /proc/driver/nvidia/version)
      gl_dir="/opt/patrol-nvidia/$version"
      if [[ -n "$version" && -r "$gl_dir/libGLX_nvidia.so.0" ]]; then
        unset LIBGL_ALWAYS_SOFTWARE
        export LD_LIBRARY_PATH="$gl_dir:${LD_LIBRARY_PATH:-}"
        export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
      fi
    fi
    export PYTHONUNBUFFERED=1
    exec roslaunch patrol_bringup patrol.launch gui:="$GUI" set_round_boundary:="$SET_ROUND_BOUNDARY" px4_root:="$root"
  fi
done
echo "Missing PX4 SITL / Gazebo Classic plugins" >&2
exit 1
INNER
)
# 在原生 Noetic 或容器内直接运行，编译产物留在临时工作空间。
if [[ -f /opt/ros/noetic/setup.bash && ( -z "${CONTAINER:-}" || -f /.dockerenv ) ]]; then
    ws=$(mktemp -d /tmp/patrol.XXXXXX)
    echo "workspace: $ws"
    cp -R ./src "$ws/"
    cd "$ws"
    export SET_ROUND_BOUNDARY="$mask" GUI="${GUI:-true}"
    exec bash -c "$task"
fi

if ! command -v docker >/dev/null; then
    echo "未找到 /opt/ros/noetic/setup.bash 或 docker，请在已配置 Noetic 的环境中启动。" >&2
    exit 1
fi
container=${CONTAINER:-Ameath}
ws=$(docker exec "$container" mktemp -d /tmp/patrol.XXXXXX)
echo "workspace: $ws"
docker cp ./src "$container:$ws/"
run=(docker exec -i -w "$ws" -e SET_ROUND_BOUNDARY="$mask" -e GUI="${GUI:-true}"
     -e PATROL_PX4="${PATROL_PX4:-}" "$container")

# Gazebo 的深度相机在关闭 GUI 时仍要连接显示服务。
# 仅本机 Ameath 使用当前桌面会话的授权，随 roslaunch 退出释放。
if [[ "$container" == Ameath && "${DISPLAY:-}" == :* ]] &&
   command -v xauth >/dev/null && [[ "$(docker context show)" == default && -z "${DOCKER_HOST:-}" ]] &&
   ! docker exec "$container" python3 -c 'import ctypes,sys; sys.exit(not ctypes.CDLL("libX11.so.6").XOpenDisplay(None))' 2>/dev/null; then
    xauth extract - "$DISPLAY" | "${run[@]}" python3 -c '
import os, sys
fd = os.memfd_create("patrol-display", 0)
os.write(fd, sys.stdin.buffer.read())
os.environ["XAUTHORITY"] = "/proc/%d/fd/%d" % (os.getpid(), fd)
os.environ["DISPLAY"] = sys.argv[1]
os.execvp("bash", ["bash", "-c", sys.argv[2]])
' "$DISPLAY" "$task"
else
    "${run[@]}" bash -c "$task"
fi
