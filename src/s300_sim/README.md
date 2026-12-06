# s300_sim —— WHEELTEC S300 巡逻机器人 Gazebo 仿真场景

把 `S300_urdf`（纯 URDF + 世界）升级成一个**可以直接跑 Nav2 导航规划**的仿真环境：

* 一个 20 × 14 m、8 个房间 + 中央走廊的室内巡逻场景（`worlds/patrol_world.sdf`）
* 一份与场景**严格一致**的 Nav2 静态地图（由同一份布局数据生成，见 `tools/`）
* 一份干净的机器人描述：雷达 / IMU / 轮式里程计 / 关节状态，frame 全部符合 ROS 习惯
* 把 gz 的「作用域 frame 名」（`s300_robot::base_link::lidar` 这种）洗成标准 `/scan`、`/odom`、`/imu`

---

## 1. 场景（patrol_world.sdf）

![场景俯视图](../s300_nav/maps/patrol_world_preview.png)


```
        y
   6.4  ┌──────────┬──────────┬──────────┬──────────┐
        │  room A  │  room B  │  room C  │  room D  │
        │  桌子    │  货架    │  两箱    │  长桌    │
   1.4  ├────门────┼────门────┼────门────┼────门────┤
        │        中央走廊 (接待台 / 木箱 / 货箱)     │
  -1.4  ├────门────┼────门────┼────门────┼────门────┤
        │  room A2 │  room B2 │  room C2 │  room D2 │
        │  柜子    │  立柱    │  立柱    │  托盘    │
  -6.4  └──────────┴──────────┴──────────┴──────────┘
      -9.4                                      9.4   x
```

* 墙体：15 cm 厚、1.2 m 高，**门洞宽 1.4 m**（机器人 0.80 × 0.60 m，够走但必须规划绕行）
* 室内障碍：斜放的桌子、货架、立柱、贴墙木箱 —— 全局规划器必须真正绕障
* 地面 60 × 60 m，物理引擎 DART，`max_step_size=0.004`，`real_time_update_rate=250`（实测 RTF ≈ 1.0）
* 出生点：`(-8.8, 0.0, yaw=0)`，也就是走廊西端、车头朝东

**场景的唯一数据源是 `tools/patrol_layout.py`**。想改房间、加障碍、改巡逻点，只改这一个文件然后：

```bash
python3 src/s300_sim/tools/build_patrol_assets.py
```

它会同时重生成 `worlds/patrol_world.sdf`、`../s300_nav/maps/patrol_world.pgm(.yaml)`，
并做**可通行性自检**：逐个检查巡逻点在栅格上是否离墙 ≥ 30 cm，并在「按机器人内切半径腐蚀后的
自由空间」上做 BFS，确认相邻路径点之间一定存在可行路径（不通过就直接报错）。
所以「仿真世界」和「Nav2 地图」永远对得上，不会出现地图跟现实不一致的玄学问题。

---

## 2. 机器人模型（urdf/s300_gz.urdf.xacro）

| 项目 | 值 |
|---|---|
| 车体 | 0.80 × 0.60 × 0.27 m（离地 0.07 m） |
| 轮距 / 轮半径 | 0.56 m / 0.08375 m |
| 驱动 | gz `DiffDrive`，最大 0.8 m/s、1.8 rad/s |
| 雷达 | `gpu_lidar`，**前向 180°**（xacro 参数 `lidar_fov_deg`，默认 180），360 点 @10 Hz，0.12–12 m，噪声 1 cm |
| IMU | 100 Hz（含高斯噪声） |
| 相机 | 可选，`enable_camera:=true` 开启 320×240 @10 Hz |

坐标系（Nav2 标准）：

```
map ──(AMCL 或 slam_toolbox)──> odom ──(轮式里程计)──> base_footprint ──(固定 0)──> base_link
                                                          ├── left/right_wheel_link
                                                          ├── front/rear_caster_link
                                                          ├── laser_link   (x=0.30, z=0.36)
                                                          └── imu_link     (z=0.20)
```

> `base_footprint` 与 `base_link` 重合：模型本身就是以「地面接触点」为原点建的（轮子挂点 z = 轮半径），
> 所以两者之间是恒等变换，由 launch 里的 `static_transform_publisher` 发布。

---

## 3. gz → ROS 2 话题

| gz 侧 | ROS 2 侧 | 说明 |
|---|---|---|
| `/clock` | `/clock` | 仿真时间 |
| `/scan_raw` | `/scan` | `gazebo_normalizer` 把 frame 换成 `laser_link` |
| `/odom_raw` | `/odom` | 换成 `odom` → `base_footprint`，z 归零，补协方差 |
| `/imu_raw` | `/imu` | frame 换成 `imu_link` |
| `/joint_states` | `/joint_states` | 车轮关节，喂给 robot_state_publisher |
| `/cmd_vel` | `/cmd_vel` | ROS → gz（Nav2 下发） |

`scripts/gazebo_normalizer.py` 是必需的：gz 传感器的 frame 是 `s300_robot::base_link::lidar`
这种作用域名，直接给 AMCL / costmap 会报 `Invalid frame ID`。

---

## 4. 单独使用

```bash
# 带 GUI
ros2 launch s300_sim gazebo.launch.py

# 无显示器 / SSH / 容器（只起 server，仍然会离屏渲染雷达）
ros2 launch s300_sim gazebo.launch.py headless:=true

# 换世界、换出生点、开相机
ros2 launch s300_sim gazebo.launch.py world:=patrol_world.sdf \
    spawn_x:=-6.0 spawn_y:=2.0 spawn_yaw:=1.57 enable_camera:=true
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `world` | `patrol_world.sdf` | `worlds/` 下的文件名或绝对路径 |
| `world_name` | `patrol_world` | SDF 里的 `<world name>`，spawn 时要用 |
| `headless` | `false` | `true` = `gz sim -s`，不起 GUI |
| `software_rendering` | `auto` | `auto/true/false`；无 GPU 驱动时用 Mesa llvmpipe |
| `spawn_x/y/z/yaw` | `-8.8 / 0 / 0.05 / 0` | 出生位姿 |
| `enable_camera` | `false` | 是否给模型加 RGB 相机 |

> **没有 GPU 驱动也能跑**：`headless:=true` 时默认设 `LIBGL_ALWAYS_SOFTWARE=1`，
> gz 用 llvmpipe 做离屏渲染，雷达数据照常输出（实测 10 Hz 稳定，RTF ≈ 1.0）。

---

## 5. 目录

```
s300_sim/
├── urdf/s300_gz.urdf.xacro     # 机器人模型（xacro 参数化）
├── worlds/patrol_world.sdf     # 自动生成，勿手改
├── launch/gazebo.launch.py     # 世界 + 机器人 + 桥接 + TF 规范化
├── scripts/gazebo_normalizer.py
└── tools/
    ├── patrol_layout.py        # ★ 场景唯一数据源
    └── build_patrol_assets.py  # 生成 world + map + 自检
```

导航/巡逻请看 `s300_nav/README.md`（一键启动）和 `s300_patrol/README.md`。

---

## 6. 图形排障（本机实测记录）

### 症状
`ros2 launch s300_nav patrol_bringup.launch.py` 后看不到 Gazebo / RViz 窗口，或者窗口一闪就没了。

### 本机的真实原因（2026-12-02 实测）

1. **NVIDIA 驱动没加载**：`nvidia-smi` 报错、`lsmod | grep nvidia` 为空、
   GPU 的 `/sys/bus/pci/devices/0000:01:00.0/driver` 没有绑定。
   系统开着 **Secure Boot**，580 版驱动的模块没有完成 MOK 签名注册，内核拒绝加载。
2. 于是 OpenGL 落到 Mesa，而 Mesa 会先去试 **ZINK(Vulkan)** / NVIDIA EGL，报：
   ```
   libEGL warning: MESA-LOADER: failed to retrieve device information
   MESA: error: ZINK: failed to choose pdev
   libEGL warning: egl: failed to create dri2 screen
   ```
   gz GUI 拿不到 GL 上下文 → 渲染线程挂掉 → `Escalating to SIGKILL on [Gazebo Sim Server]`
   → 旧 launch 里的 `on_exit_shutdown: true` 把 RViz / Nav2 一起关掉（窗口一闪而过）。

### 已修（launch 内已生效）

* `software_rendering` 默认改 **true**，并补齐 Mesa 软渲染环境：
  `LIBGL_ALWAYS_SOFTWARE=1`、`GALLIUM_DRIVER=llvmpipe`、
  `__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json`、
  `LIBGL_DRIVERS_PATH=/usr/lib/x86_64-linux-gnu/dri`
* `on_exit_shutdown` 默认 **false**：gz 崩了不再牵连 RViz / Nav2。

实测结果（GUI 全开、软渲染）：Gazebo 窗口 + RViz 窗口都在、连续到达 4 个巡逻点、
`libEGL` 报错 0 次、**RTF 仍为 1.00**。

### 想彻底用上显卡（可选，需要 sudo + 重启）

```bash
sudo mokutil --import /var/lib/shim-signed/mok/MOK.der   # 设置一个一次性密码
sudo reboot
# 重启时在蓝色 MOK 界面选 Enroll MOK -> Continue -> 输入刚才的密码
# 进系统后验证：
nvidia-smi
lsmod | grep nvidia
```
如果不想注册 MOK，也可以在 BIOS 里关掉 Secure Boot。

### 自检三件套

```bash
xwininfo -root -tree | grep -E "Gazebo Sim|RViz"   # 窗口存在吗
ros2 topic info /scan | grep "Publisher count"     # 必须是 1（多了说明有残留仿真）
pgrep -af "gz sim" | wc -l                         # 正常 2~3 个进程
```

