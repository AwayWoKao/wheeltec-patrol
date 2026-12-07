# 导航调参报告：树莓派 5 算力预算（2026-12-07）

## 一、结论先行

| 维度 | 结果 |
|---|---|
| 场景通过率 | **4 / 4** |
| 平均到达耗时 | 10.2 s（+13% vs 原配置） |
| nav2 CPU（本机 12 核） | **0.45 核**（原 0.76，−41%） |
| 换算 Pi 5 | 约 **1.2–1.4 核**（4 核留 2.5 核给驱动/相机/巡逻） |
| 脱困触发 | 0 次（场景均可正常通过） |
| Monitor 误停 | 0–1 次 |
| 硬件接触 | 0 |

## 二、最终参数（相对原配置只改 4 项）

| 参数 | 原值 | 新值 | 依据 |
|---|---|---|---|
| `expected_planner_frequency` | 5.0 | **1.0** | 规划 5 Hz 对 0.4 m/s 无收益 |
| `controller_frequency` | 20.0 | **10.0** | 拐点测试：8 Hz 无进一步收益 |
| `local_costmap.update_frequency` | 10.0 | **5.0** | 雷达 10 Hz，代价图无需更快 |
| `local_costmap.publish_frequency` | 5.0 | **2.0** | 仅可视化/监控用 |
| `bt_loop_duration` | 10 ms | **50 ms** | 行为树 100 Hz 空转，**CPU 大头** |

其余（DWB、footprint、inflation、速度）一律未动。

## 三、三档对比

| 配置 | 平均 CPU | 总耗时 | 通过 |
|---|---|---|---|
| 基线（仿真档） | 0.76 | 36.1 s | 4/4 |
| 降频一档（规划1/控制15/代价图5） | 0.66 | 39.5 s | 4/4 |
| **降频二档（+BT 50ms、控制10）** | **0.45** | 40.8 s | 4/4 |
| 降频三档（控制 8 Hz） | 0.46 | 41.0 s | 4/4 |

**关键发现**：只降控制/代价图频率仅 −13%；把 `bt_loop_duration` 从 10 ms 放到 50 ms 再降 32%。行为树是主要开销源。

## 四、实验台

`tools/nav_lab/`：场景驱动跑批，每个场景独立 domain/partition，跑完强杀进程组，输出指标表。

```bash
python3 src/s300_nav/tools/nav_lab/nav_lab.py src/s300_nav/tools/nav_lab/scenarios/ \
  --params nav2_params_escape.yaml
```

内置场景：`narrow_door_east`（0.90 m 门）、`narrow_door_prod`、`u_turn_stuck`（贴障）、`dead_end_u`（U 形）。

## 五、顺带修掉的根因

**AMCL 初始位姿写死在参数文件里**（`initial_pose: -8.2, 2.6` = 仿真出生点）。换场景/换出生点后定位直接错，表现为 "Failed to make progress"。

修复：`patrol_bringup` 把 `spawn_x/y/yaw` 透传给 `nav2.launch.py` 的 `initial_pose_x/y/yaw`，直接覆盖 AMCL。参数文件不再写死坐标；真车改由面板发 `/initialpose`。

这条与真车 2026-12-06 试跑失败**是同一个 bug**。

## 六、已知限制

1. **脱困链路未被场景覆盖**：四个场景都能正常导航通过，`S300StallGuard`/`S300Escape` 一次未触发。需要构造真正的封闭死路才能验证。
2. **车头贴死 <0.30 m** 时 Collision Monitor 锁死输出，恢复动作走同一 cmd_vel 链路，出不来。
3. **Pi 5 换算系数未实测**：0.45 核 → 1.2–1.4 核基于单核性能比估算，需真车 `top` 校准。

## 七、复现

```bash
cd ~/ros2_ws && source install/setup.bash
python3 src/s300_nav/tools/nav_lab/nav_lab.py \
  src/s300_nav/tools/nav_lab/scenarios/ \
  --params nav2_params_escape.yaml --domain 190
```
