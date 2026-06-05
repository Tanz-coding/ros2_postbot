# AutoCampusPost — 基于 SLAM+Nav2 的 ROS 2 校园快递机器人

本项目基于 ROS 2 Humble 平台，在 Gazebo 仿真环境中使用 TurtleBot3 实现：
**SLAM 建图 → 地图保存 → Nav2 自主导航 → 到点语音播报 → 彩色场景快照**。

## 功能概览

| 功能 | 说明 |
|------|------|
| SLAM 建图 | `slam_toolbox` 在线建图，生成二维栅格地图 |
| 地图保存与复用 | `nav2_map_server` 保存 `.pgm`/`.yaml`，后续导航直接加载 |
| 风险感知配送规划 | CD-RA* 在路径长度基础上叠加障碍贴近、转弯和动态障碍风险代价，并将路线交由 Nav2 执行 |
| Nav2 自主导航 | AMCL 定位 + 路线途经点执行 + 局部控制与行为树调度 |
| 实时可视化 | RViz 显示地图、路径、位姿、障碍物状态 Marker |
| 到点语音播报 | 导航成功后自动 TTS 播报（`espeak-ng`，支持自定义命令与参数） |
| 彩色场景快照 | 以小车为中心截取局部地图，叠加激光点着色，底部附带颜色图例 |
| **安全避障发声(New)** | 小车检测到危险距离障碍物时，发出语音警告并紧急刹车 1 秒 |
| **虚拟里程与电量(New)**| 订阅 `/odom` 里程计积分计算总行驶距离，并换算为虚拟电量印在快照上 |
| **校园配送场景(New)** | 自定义快递站、教学楼、宿舍取件柜、图书馆、食堂、门岗、自行车棚、校园道路、绿化岛及临时配送推车的 Gazebo 场景 |

## 环境要求

- Ubuntu 22.04 + ROS 2 Humble
- `turtlebot3_gazebo`、`slam_toolbox`、`nav2_bringup`
- Python 3.10+
- 语音播报需安装 `espeak-ng`（可选）

## 编译

```bash
git clone https://github.com/Tanz-coding/AutoCampusPost.git
cd slam_nav2_demo
colcon build --symlink-install
source install/setup.bash
export TURTLEBOT3_MODEL=burger
```

## 1) 可选：运行 SLAM 建图能力演示

配送演示默认已经附带与 Gazebo 场景匹配的静态地图，不需要手动跑建图。本节仅在需要展示 `slam_toolbox` 建图能力时使用。

终端 1（一键启动：校园快递 Gazebo 仿真环境 + SLAM Toolbox 节点）：
```bash
cd slam_nav2_demo
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch my_slam_launch auto_mapping.launch.py
```
该模式启动自定义校园场景。若需要重新制作不含临时障碍的基准静态地图，可在 Gazebo 中先删除红色 `temporary_delivery_cart` 后再保存地图。
```bash
脱离卡死：killall -9 gzserver gzclient gazebo
```
终端 2（仅用于手动遥控小车）：
```bash
cd slam_nav2_demo
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## 2) 默认静态地图（无需手动建图）

项目已经包含：

```text
src/my_slam_launch/maps/campus_delivery.pgm   # Nav2 真实占据栅格
src/my_slam_launch/maps/campus_delivery.yaml  # 地图坐标与分辨率配置
src/my_slam_launch/maps/campus_delivery_occupancy_preview.png # PGM 静态障碍预览
src/my_slam_launch/maps/campus_delivery_preview.png   # 彩色语义场景预览
src/my_slam_launch/maps/campus_delivery_semantic.svg  # 带场所名称的展示图
```

`.pgm` 只包含 Gazebo 中的静态碰撞实体，保证导航数据与仿真环境对应；红色临时配送推车故意不写入静态地图，用于展示激光发现未知障碍后的 CD-RA* 动态绕行。

场景布局发生改变时，可直接重新生成静态地图和预览图：

```bash
python3 ~/ros2_ws/src/slam_nav2_demo/src/my_slam_launch/tools/generate_campus_map.py
```

## 3) 启动自主建好的场地进行导航配送

现在不再需要繁琐地分别启动环境、导航、可视化和监听节点，代码中合并出了一个高度集成的 Launch 文件。

终端 1（启动校园快递 Gazebo 仿真环境，机器人出生在快递站派发区）：
```bash
cd src/slam_nav2_demo
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch my_slam_launch campus_world.launch.py
```

终端 2（一键启动：Nav2 导航栈 + RViz 可视化 + 配送规划节点 + 任务监督节点）：
```bash

cd src/slam_nav2_demo
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch my_slam_launch auto_delivery.launch.py
```

在自动弹出的 RViz 中：
1. 点击 **2D Pose Estimate** 设置小车初始位姿（位置 + 朝向）。
2. 点击 **Publish Point** 并在地图上选择快递目标点，目标会进入自定义配送规划节点。
3. 为 RViz 添加两个 `Path` 显示，话题分别选择 `/campus_delivery/risk_path` 和 `/campus_delivery/baseline_path`，可直接对比改进路线与普通 A* 路线。
4. 添加 `MarkerArray`，话题选择 `/campus_delivery/landmarks`，地图上会标注快递站、教学楼和宿舍取件柜。

成功标志：出现规划路径，小车自动移动到目标点，终端显示节点活动并伴随语音播报：`Speaking: Arrived at destination...`。

## 4) 校园配送场景与任务点

`worlds/campus_delivery.world` 和 `maps/campus_delivery.yaml` 构成配套场景与静态导航地图，场景不是默认测试房间，而是面向快递任务设计的校园微缩环境。除配送地点外，图书馆、食堂、门岗和自行车棚会构成实际静态障碍轮廓，使规划路线具有校园道路结构：

| 地点 | 坐标 (m) | 用途 |
|------|----------|------|
| 快递站派发区 | `(-5.7, -2.2)` | 机器人初始出发点 |
| 教学楼投递点 | `(-5.7, 2.2)` | 西侧教学区域配送 |
| 宿舍 A 取件柜 | `(5.6, 2.2)` | 东北侧配送终点 |
| 宿舍 B 取件柜 | `(5.6, -2.2)` | 东南侧配送终点 |
| 校园十字路口 | `(0.0, 0.0)` | 主路与支路交汇区域 |

场景中央有四块绿化岛，形成路线选择；新增图书馆、食堂、门岗和自行车棚保持为低开销静态盒体。南侧道路中的红色 `temporary_delivery_cart` 不写入静态地图，用于演示临时障碍出现后 CD-RA* 的风险绕行与重新规划。

## 5) 校园配送风险感知加权 A*（CD-RA*）

项目在普通 A* 路径搜索之上加入配送场景的风险代价，总代价由以下四项组成：

```text
总代价 = 路径距离 + 障碍物贴近惩罚 + 转弯次数惩罚 + 动态障碍风险惩罚
```

- 路径距离：维持配送效率，避免无意义绕行。
- 障碍物贴近惩罚：让机器人优先通过更宽、更安全的通道。
- 转弯次数惩罚：减少频繁转向，提高差速底盘行驶稳定性。
- 动态障碍风险惩罚：将实时 `/scan` 中落在静态可通行区域的临时障碍加入风险场；既定路线受阻时自动重规划。

`campus_delivery_planner` 会发布两条路径用于对照展示：

| 话题 | 内容 |
|------|------|
| `/campus_delivery/baseline_path` | 仅计算路径距离的普通 A* 基线 |
| `/campus_delivery/risk_path` | 加入上述三类惩罚后的 CD-RA* 执行路线 |

也可以通过命令直接指定配送目标：

```bash
ros2 topic pub --once /campus_delivery/goal geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}"
```

## 6) 到点自动"彩色场景快照"

导航成功后，`mission_supervisor` 会在 `photos/` 目录自动保存快照（`.png`）。

快照内容（以小车为中心的局部区域，方向与实际场景一致）：
- 可通行区域（Free）：浅色 `(245,245,245)`
- 障碍物（Occupied）：红色 `(230,60,60)`
- 未知区域（Unknown）：灰色 `(130,130,130)`
- 小车位置（Robot）：蓝色 `(30,144,255)`
- 激光点 — 危险（≤0.35m）：红色 `(255,0,0)`
- 激光点 — 警告（≤0.6m）：黄色 `(255,215,0)`
- 激光点 — 安全（>0.6m）：绿色 `(0,200,0)`

快照底部自动绘制颜色图例（Legend），便于阅读。

可调参数：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `speech_enabled` | `true` | 是否启用语音播报 |
| `speech_cmd` | `espeak-ng` | TTS 命令（支持带参数） |
| `speech_cooldown_sec` | `8.0` | 连续播报最小间隔（秒） |
| `local_snapshot_size_m` | `6.0` | 快照截取范围边长（米） |
| `photos_dir` | `~/ros2_ws/.../photos` | 快照保存目录 |
| `danger_distance` | `0.35` | 障碍物危险距离阈值（米） |
| `warn_distance` | `0.6` | 障碍物警告距离阈值（米） |

## 7) 常用检查命令

```bash
# 检查监督节点是否在运行
ros2 node list | grep mission_supervisor

# 检查改进规划节点是否在运行
ros2 node list | grep campus_delivery_planner

# 查看最新快照文件
ls -lt /home/tenz/ros2_ws/src/slam_nav2_demo/photos | head

# 直接测试语音命令（排障用）
espeak-ng "test speech"
```

## 目录说明

```
slam_nav2_demo/
├── photos/                      # 自动生成的彩色场景快照（含图例）
└── src/my_slam_launch/
    ├── launch/                  # SLAM launch 文件
    ├── config/                  # slam_toolbox 参数 / 检查点
    ├── maps/                    # 校园配送 PGM/YAML 静态地图与语义预览图
    ├── worlds/                  # 自定义校园快递 Gazebo 场景
    ├── tools/                   # 可复现生成静态地图的脚本
    └── my_slam_launch/
        ├── mission_supervisor.py       # 任务监督节点（语音+快照+Marker）
        ├── risk_aware_astar.py         # CD-RA* 栅格搜索与代价模型
        └── campus_delivery_planner.py  # 规划可视化、动态重规划与 Nav2 执行
```

## 技术架构

```
Gazebo 仿真
   │
   ├── /scan (LaserScan)     ──→ campus_delivery_planner ──→ 动态风险重规划
   ├── /map  (OccupancyGrid) ──→ CD-RA* ──→ 风险路线 / 普通 A* 对照路线
   ├── /scan, /map           ──→ mission_supervisor ──→ 彩色场景快照 (.png)
   └── Nav2 Action Status    ──→ mission_supervisor ──→ 语音播报 (espeak-ng)
                                        │
                              TF (map→base_footprint) → 位姿获取
```

## License

MIT
