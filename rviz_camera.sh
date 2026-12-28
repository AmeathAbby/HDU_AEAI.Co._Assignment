#!/usr/bin/env bash
set -eo pipefail

# 桌面与容器共享同一个脚本。已在 Noetic 环境时直接运行。
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
    if [[ -f /.dockerenv ]] || ! command -v docker >/dev/null; then
        echo "未找到 ROS Noetic 或 Docker，请检查 Ameath 容器。" >&2
        exit 1
    fi
    flags=(-i)
    if [[ -t 0 && -t 1 ]]; then flags+=(-t); fi
    exec docker exec "${flags[@]}" Ameath bash /home/ameath/Desktop/rviz_camera.sh
fi

source /opt/ros/noetic/setup.bash
if [[ -f /.dockerenv && -r /proc/driver/nvidia/version ]]; then
    version=$(awk '/^NVRM/ {for(i=1;i<=NF;i++) if ($i ~ /^[0-9]+[.][0-9.]+$/) {print $i; exit}}' /proc/driver/nvidia/version)
    gl_dir="/opt/patrol-nvidia/$version"
    if [[ -n "$version" && -r "$gl_dir/libGLX_nvidia.so.0" ]]; then
        unset LIBGL_ALWAYS_SOFTWARE
        export LD_LIBRARY_PATH="$gl_dir:${LD_LIBRARY_PATH:-}"
        export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
    fi
fi

if ! topics=$(rostopic list 2>/dev/null); then
    echo "请先在另一个终端启动 Project03 仿真，等 ROS 就绪后再运行本脚本。" >&2
    exit 1
fi
if ! grep -qx /camera/depth/points <<< "$topics"; then
    echo "等待 Gazebo 发布相机数据，RViz 将自动接收。"
fi

# 相机光轴沿 +Z，视点放在相机一侧，向前看巡航高度附近的地面。
config=$(mktemp /tmp/patrol-camera.XXXXXX.rviz)
trap 'rm -f -- "$config"' EXIT
cat > "$config" <<'RVIZ'
Panels:
  - Class: rviz/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Enabled: true
  Global Options:
    Background Color: 28; 32; 38
    Fixed Frame: camera_optical_frame
    Frame Rate: 30
  Displays:
    - Class: rviz/PointCloud2
      Name: RGB-D Point Cloud
      Enabled: true
      Topic: /camera/depth/points
      Queue Size: 1
      Position Transformer: XYZ
      Color Transformer: RGB8
      Style: Points
      Size (Pixels): 2
      Decay Time: 0
      Alpha: 1
      Selectable: false
    - Class: rviz/Image
      Name: RGB Camera
      Enabled: true
      Image Topic: /camera/rgb/image_raw
      Transport Hint: raw
      Queue Size: 1
    - Class: rviz/Image
      Name: Depth Camera
      Enabled: true
      Image Topic: /camera/depth/image_raw
      Transport Hint: raw
      Queue Size: 1
      Normalize Range: false
      Min Value: 0.1
      Max Value: 4
  Tools:
    - Class: rviz/Interact
    - Class: rviz/MoveCamera
  Views:
    Current:
      Class: rviz/Orbit
      Distance: 5.8
      Focal Point: {X: 0, Y: 0, Z: 1.7}
      Pitch: -1.49
      Yaw: -1.5708
      Target Frame: <Fixed Frame>
Window Geometry:
  Width: 1280
  Height: 800
RVIZ
rviz -d "$config" __name:=patrol_camera_view
