# 真机部署与参数调整

本文件对应参数档 `config/nav2_params_robot.yaml`（由 `nav2_params_escape.yaml` 派生，含脱困行为树）。

## 1. 到手先改这 5 组（其余保持默认）

| # | 参数 | 位置 | 说明 |
|---|---|---|---|
| 1 | 车长 / 车宽 | `local_costmap` 与 `global_costmap` 的 `footprint` | 见下方公式，**两处都要改** |
| 2 | `max_vel_x` / `max_speed_xy` | `RotationShim` 段 | 真机安全上限，建议先 0.25 再逐步提到 0.40 |
| 3 | `acc_lim_x` / `decel_lim_x` | `RotationShim` 段 | 底盘实测加速度，给 70% 值 |
| 4 | `inflation_radius` | 两个 costmap | 见公式 |
| 5 | `FrontStop` 半宽 | `collision_monitor` | 见公式 |

## 2. footprint 换算

车身长 `L`、宽 `W`（米），以车体中心为原点，角点顺序固定为：

```
[[L/2, W/2], [L/2, -W/2], [-L/2, -W/2], [-L/2, W/2]]
```

- `local_costmap`：填**真实**尺寸（0.80 x 0.60 对应 `[[0.40,0.30],[0.40,-0.30],[-0.40,-0.30],[-0.40,0.30]]`）。
- `global_costmap`：填**规划用**尺寸，比真实每边小 5 cm 左右，否则窄门里"起点被占据"会直接规划失败。0.80x0.60 的车用 0.70x0.70（`[[0.35,0.35],...]`）已验证可过 0.90 m 门。

## 3. 两个联动公式

- `inflation_radius` >= 车体半宽 + 0.05；规划通行最小门宽 ≈ 门宽 = 规划足迹宽 + 2 x 内切半径（内切半径 = 规划足迹短边的一半）。
- `FrontStop` 半宽 <= (最小要通过的门宽 - 车宽) / 2，否则窄门里会误停。0.70 m 门 + 0.60 车宽 -> 半宽 <= 0.05 太苛刻，实测用 **0.22** 在 0.90 m 门上不会误触发。

## 4. 行为树与脱困

```bash
ros2 launch s300_nav patrol_bringup.launch.py \
  params_file:=nav2_params_robot.yaml bt_xml:=navigate_to_pose_escape.xml \
  collision_monitor:=true
```

脱困依赖 `/stall_event`（`std_msgs/Bool`）：**真机必须由底盘驱动发布**（电机电流 + 轮速判堵转），仿真里由 `sim_stall_bridge.py` 从 Gazebo 接触话题生成。没有这个信号，倒车段就退化为"盲倒固定距离"，撞到东西不会回退。

脱困参数在 `config/bt/navigate_to_pose_escape.xml` 的 `S300Escape` 一行：`backup_dist`(0.40) / `step`(0.06) / `forward_dist`(0.08) / `spin_clearance`(0.50)。

## 5. 上车前必须确认

1. `/stall_event` 有发布者且逻辑正确（人为堵住轮子时置 true）；
2. AMCL `initial_pose` 与真实停放位姿一致；
3. 物理急停可用，且 `collision_monitor` 的 `cmd_vel_out_topic` 串在最终输出链路上；
4. 先用 `max_vel_x=0.15` 跑一圈验证，再提速度。

## 6. 已知限制

- 脱困触发目前依赖 30 s 进度检查超时，真机"贴障不动但不报错"时会等满 30 s 才倒车；
- 0.70 m 级窄门仍需 `navigate_to_pose_west_door.xml` 这类站点专用兜底，不是通用能力。
