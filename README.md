## 运行环境与一键启动
进入工程目录执行下方命令。脚本检测到 `/opt/ros/noetic/setup.bash` 后会在当前环境编译和运行，无需source
bash/roslaunch传参说明：地图中有4个粉色圆柱地标，左上，左下，右上，右下分别标为0-3号，传入4位二进制参数，对应位为1则视为障碍物，否则不视
```bash
bash run.sh 1101
```

如无法识别到PX4请以以下形式运行bash脚本 
| `PATROL_PX4=/实际路径/PX4-Autopilot bash run.sh` | 指定 PX4 构建所在的源码根目录 |

## 工程结构与数据流

| 功能包 | 主要文件 | 职责 |
| --- | --- | --- |
| `patrol_sim` | `launch/sim.launch`、`models/`、`scripts/world_pose.py` | 启动地图、相机、PX4 SITL和MAVROS，发布Gazebo世界位姿 |
| `navigate` | `config/mission.yaml`、`scripts/planner.py` | 读取航点和禁飞区，按 A*规划各段路径，监测禁飞区参数变化 ，注意修改目标航点在mission.yaml中进行 |
| `flight_control` | `scripts/fly.py` | 持续发送位置设定点，在 OFFBOARD 模式下起飞和循迹，返航后切换 AUTO.LAND |
| `vision` | `scripts/detect.py` | 同步RGB深度和位姿，用HSV检查红蓝边框并估算距离 |
| `target_map` | `scripts/display.py` | 独立订阅检测结果，按颜色和0.55m空间阈值去重，发布目标标记 |
| `patrol_bringup` | `launch/patrol.launch` | 一次启动上述五个功能包 |

规划器将禁飞区按余量膨胀，并为栅格保留半格对角线的额外距离。在向右上方航点规划时，A* 在同代价的路径中优先选东侧通道，使下视相机经过地图右侧目标附近。
飞控每个周期根据gazebo世界位置计算目标偏差，并加到MAVROS当前局部位置上，减少里程计坐标偏移

| ROS 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/patrol/pose` | `geometry_msgs/PoseStamped` | 无人机在 `world` 坐标系中的位姿 |
| `/navigate/path` | `nav_msgs/Path` | 规划路径。空路径通知飞控暂停推进 |
| `/camera/rgb/image_raw`、`/camera/depth/image_raw` | `sensor_msgs/Image` | 下视相机 RGB 图像和深度图 |
| `/vision/targets` | `std_msgs/String` | JSON 字段包括图像时间 `t`、无人机三维位置 `drone`、按距离升序排列的 `targets`。每个目标包含颜色 `color`、世界平面坐标 `xy` 和斜距 `distance`，位置和距离单位为米 |
| `/patrol/markers` | `visualization_msgs/MarkerArray` | 去重后的目标分布。在 RViz 中将 Fixed Frame 设为 `world`，添加 MarkerArray 并选择该话题 |
| `/mavros/setpoint_position/local` | `geometry_msgs/PoseStamped` | PX4 局部位置目标 |
| `/mavros/state`、`/mavros/extended_state` | `mavros_msgs/State`、`mavros_msgs/ExtendedState` | 连接状态、控制模式、解锁状态和着陆状态 |

## 参数说明

参数在 [mission.yaml](src/navigate/config/mission.yaml) 中定义，启动时加载到 `/mission` 命名空间。地图坐标和距离均以米为单位。

| 参数 | 默认值或格式 | 含义 |
| --- | --- | --- |
| `frame_id` | `world` | 路径坐标系 |
| `bounds` | X、Y 均为 −3 至 7 | 场地平面范围 |
| `home` | `[-1.30, 5.40]` | 起点，需与 `patrol_sim/launch/sim.launch` 的出生点一致 |
| `waypoints` | 5 个 `[x, y]` 点 | 按 YAML 顺序访问，最后一点为起点 |
| `flight_altitude` | `1.8` | 目标巡航高度 |
| `grid_resolution` | `0.10` | A* 栅格边长 |
| `clearance` | `0.40` | 规划使用的障碍及场地边界余量 |
| `no_fly_zones` | 四段灰墙 | 启动时规划器把选中的圆形禁飞区追加到该参数 |
| `cylinders` | 四个圆形区域 | 按编号保存圆心和半径，半径均为 0.26 m |

## 选择本次巡查的圆柱禁飞区

执行 `bash run.sh 1101`。四位开关从左到右对应下表，1 表示绕行，0 表示允许通过。省略参数时默认使用 `1111`，传入 `0000` 则只保留四段灰墙和场地边界。前导零需要保留。

| 编号 | 地图位置 | 圆心 (x, y) | 1101 |
| --- | --- | --- | --- |
| 0 | 左上 | (0.36, 1.73) | 启用 |
| 1 | 左下 | (0.37, −0.73) | 启用 |
| 2 | 右上 | (3.87, 1.75) | 关闭 |
| 3 | 右下 | (3.88, 0.51) | 启用 |

在已加载 ROS、工作空间和 PX4 仿真环境的终端，也可以直接执行 `roslaunch patrol_bringup patrol.launch set_round_boundary:=1101`。启动日志会打印本次启用的编号。规划器以 5 Hz 检查 `/mission/no_fly_zones`，区域变化时从当前位置重新规划剩余航点。
