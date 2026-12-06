# s300_nav —— Nav2 导航 / 规划一键仿真

> 本机**没有安装 `nav2_bringup`**（只有 nav2 的各功能包），所以这里的 `nav2.launch.py`
> 是手工把 map_server / amcl / planner / controller / behaviors / bt_navigator /
> waypoint_follower / velocity_smoother / lifecycle_manager 全部拉起来的，等价于 nav2_bringup。

---

## 1. 三条命令

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash

# ① 静态地图 + AMCL 定位 + 巡逻任务 + RViz（最常用，一条命令全起）
ros2 launch s300_nav patrol_bringup.launch.py

# ② 同上但不要巡逻任务，自己用 RViz 点 "2D Goal Pose" 发目标
ros2 launch s300_nav patrol_bringup.launch.py patrol:=false

# ③ 只起 Gazebo + Nav2，不启 RViz（无显示器 / SSH / 容器）
ros2 launch s300_nav patrol_bringup.launch.py headless:=true gui:=false

# ④ 不依赖先验地图：slam_toolbox 边建图边导航
ros2 launch s300_nav slam_bringup.launch.py
```

启动后 RViz 里应该看到：灰色地图、红色激光点（与墙体重合）、绿色全局路径 `/plan`、
`Navigation 2` 面板；机器人在地图左上角的走廊里。

**手动给目标点**：RViz 工具栏选 `2D Goal Pose` → 在地图上拖箭头 → Nav2 规划并行驶。
命令行等价：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.6, y: 3.6}}}}"
```

---

## 2. 启动参数

`patrol_bringup.launch.py`：

| 参数 | 默认 | 说明 |
|---|---|---|
| `headless` | `false` | `true` = 只起 gz server（无 GUI） |
| `software_rendering` | `auto` | `auto/true/false`，无 GPU 时自动用 llvmpipe |
| `gui` | `true` | 是否启动 RViz |
| `patrol` | `true` | 是否启动 `s300_patrol` 巡逻任务 |
| `patrol_delay` | `20.0` | 延迟多少秒再发第一个巡逻目标（等 Nav2 激活） |
| `map` | `patrol_world.yaml` | `maps/` 下的地图 |
| `params_file` | `nav2_params.yaml` | Nav2 参数文件 |
| `waypoints_file` | `s300_patrol/config/patrol_waypoints.yaml` | 巡逻路径点 |
| `spawn_x/y/yaw` | `-8.8 / 0 / 0` | 出生位姿（AMCL 初始位姿与之对应） |
| `enable_camera` | `false` | 给机器人加 RGB 相机 |

只起 Nav2（仿真已经跑着的时候）：

```bash
ros2 launch s300_nav nav2.launch.py                # 静态地图 + AMCL
ros2 launch s300_nav nav2.launch.py use_slam:=true # slam_toolbox + Nav2
```

---

## 3. 导航链路

```
AMCL ──map→odom TF──┐
                    ├─> global_costmap (static + obstacle + inflation) ──> planner_server (NavFn)
/scan ──────────────┤
/odom ──────────────┴─> local_costmap  (obstacle + inflation)          ──> controller_server (RPP)
                                                                              │ cmd_vel_nav
                                                                              ▼
                                                                     velocity_smoother
                                                                              │ /cmd_vel
                                                                              ▼
                                                                    Gazebo DiffDrive
```

* **定位**：AMCL 已配置 `set_initial_pose: true` + `initial_pose = (-8.8, 0, 0)`，与出生点一致，
  所以不需要在 RViz 里点 `2D Pose Estimate`。换了出生点记得同步改 `nav2_params.yaml` 里的
  `initial_pose.x/y/yaw`（或者关掉 `set_initial_pose` 手动给）。
* **全局规划**：`nav2_navfn_planner::NavfnPlanner`（Dijkstra，`allow_unknown: true`，tolerance 0.30 m）
* **局部控制**：`nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`
  - 巡航 0.45 m/s，前视 0.30–0.90 m（随速度调整）
  - `use_rotate_to_heading: true`：航向偏差 > 45° 时先原地转正再走（差速车比 DWB 更干脆）
  - 曲率限速 + 碰撞预测，窄门洞里会自动减速
* **速度平滑**：`velocity_smoother` 限加速度 `[1.0, 0, 2.0]`、限速 `[0.5, 0, 1.2]`

### 全局规划器：NavFn / 自定义 PatrolPlanner

`planner_server` 同时加载了两个插件，可在线切换（不需要重启）：

```bash
ros2 topic pub --once /planner_selector std_msgs/msg/String "{data: PatrolPlanner}"
ros2 topic pub --once /planner_selector std_msgs/msg/String "{data: GridBased}"
```

* `GridBased` = `nav2_navfn_planner::NavfnPlanner`（默认，成熟稳定）
* `PatrolPlanner` = `s300_planner::PatrolPlanner`（A* + 任务区禁行/惩罚 + 视线拉直，参数与任务区格式见
  [s300_planner/README.md](../s300_planner/README.md)）

### 换控制器 / 换规划器

`config/nav2_params.yaml` 里已经**把备选参数注释好了**：

* 想用 **DWB**：把 `controller_server.FollowPath` 换成本文件里注释的 `dwb_core::DWBLocalPlanner` 段
* 想用 **MPPI**（Jazzy 默认，但吃 CPU）：`plugin: "nav2_mppi_controller::MPPIController"`
* 想用 **Smac Hybrid-A\***：把 `planner_server.GridBased` 换成本文件里注释的 `nav2_smac_planner/SmacPlannerHybrid` 段

所有可调的量（速度、内切半径/膨胀半径、容差、代价地图尺寸）都在同一个文件里，注释用中文标了。

---

## 4. 地图

`maps/patrol_world.pgm` + `.yaml`：400 × 280 @ 0.05 m，origin `(-10, -7)`，与仿真世界 1:1 对应。
`maps/patrol_world_preview.png` 是给人眼看的预览（白 = 自由，黑 = 障碍，灰 = 离墙 < 30 cm）。

**重生成地图**（改了场景之后必须做）：

```bash
python3 src/s300_sim/tools/build_patrol_assets.py
```

**用自己的 SLAM 地图导航**：

```bash
# 1) 先跑建图（slam_bringup 里已含 slam_toolbox），用遥控或巡逻任务把地图跑全
ros2 launch s300_nav slam_bringup.launch.py headless:=true gui:=false patrol:=true

# 2) 保存地图
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/s300_nav/maps/mymap

# 3) 用这张图跑导航（AMCL 初始位姿要改）
ros2 launch s300_nav patrol_bringup.launch.py map:=mymap.yaml
```

---

## 5. 目录

```
s300_nav/
├── launch/
│   ├── patrol_bringup.launch.py   # ★ 一键：Gazebo + Nav2 + 巡逻 + RViz
│   ├── slam_bringup.launch.py     # ★ 一键：Gazebo + slam_toolbox + Nav2
│   └── nav2.launch.py             # 仅 Nav2 导航栈（静态地图 / SLAM 两种模式）
├── config/
│   ├── nav2_params.yaml           # ★ Nav2 全部参数（含 DWB / Smac 备选注释）
│   ├── slam_params.yaml           # slam_toolbox（在线建图）
│   └── nav2.rviz                  # RViz：地图 / 激光 / 路径 / 代价地图 / Nav2 面板
└── maps/
    ├── patrol_world.pgm/.yaml     # 自动生成，与仿真世界一致
    └── patrol_world_preview.png
```

---

## 6. 端到端自检（改完参数建议重跑一遍）

```bash
# 终端 1：跑仿真 + 导航 + 巡逻
ros2 launch s300_nav patrol_bringup.launch.py headless:=true gui:=false

# 终端 2：记录 400 s 的轨迹与任务状态
python3 src/s300_nav/tools/monitor_patrol.py 400 /tmp/patrol_run

# 终端 3：分析——穿墙？离障碍多近？速度？路径多长？
python3 src/s300_nav/tools/analyze_patrol_trajectory.py \
    /tmp/patrol_run_traj.csv /tmp/patrol_trajectory.png
```

输出示例（本机实测，一次完整巡逻）：

```
轨迹点: 517   时长: 399.8s
路径总长: 122.42 m
速度: 平均 0.36 m/s, 最大 0.50 m/s
穿墙点: 0
离障碍 < 0.3 m 的点: 0
越界点: 0
覆盖 1m×1m 网格数: 56
SAFETY: PASS
```

蓝色是实际走的轨迹，绿色圆点是起点、红色是终点：

![巡逻轨迹](maps/patrol_trajectory.png)

**可以看到**：每个房间都是「进门 → 到点 → 原路出门 → 走廊横移 → 下一个门」，
在接待台/木箱/货箱处都是从另一侧绕过去，没有蹭墙，门洞居中对齐。

---

## 7. 已验证（本机实测）

| 项目 | 结果 |
|---|---|
| Gazebo Harmonic RTF | ≈ 1.00（headless + llvmpipe 软件渲染，无 GPU 驱动） |
| `/scan` | 360 线 @ 10 Hz，帧 `laser_link`，0.12–12 m |
| `/odom` | 50 Hz，帧 `odom` → `base_footprint` |
| Nav2 生命周期 | map_server / amcl / controller_server / planner_server / behavior_server / bt_navigator / waypoint_follower / velocity_smoother 全部 `active` |
| 长距离导航 | 出生点 → `room_C (2.6, 3.6)`（约 12.5 m 绕走廊+门洞）`SUCCEEDED`，终点误差 0.14 m |
| 跨房间导航 | `room_C → room_D`（需绕行走廊，路径 ≈ 9 m），27.3 s，均速 0.36 m/s，`SUCCEEDED` |
| **完整巡逻一圈** | 10 个路径点按序全部到达并进入第 2 圈；399.8 s 内行驶 **122.42 m**，均速 0.36 m/s、峰值 0.50 m/s |
| **安全性** | 穿墙 0 次、离障碍最近距离 > 0.30 m（机器人内切半径）、越界 0 次 |
| 巡逻中断/恢复 | `pause` / `resume` / `skip` / `stop` 四个服务实测生效，目标被拒时自动进入 `WAITING` 重试（不消耗 retry） |
| SLAM 模式 | `slam_toolbox` active、`/map` 正常发布；边建图边导航 4.84 m `SUCCEEDED` |

