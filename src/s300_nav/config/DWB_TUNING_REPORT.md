# DWB 局部控制器调参报告 —— 底盘特化档 A/B（2026-12-02）

固定起点 `(-8.2, 0, yaw 0)` → 固定目标 `(2.6, 3.6, yaw 0)`，同一套采集脚本
`src/s300_nav/tools/dwb_benchmark.py`，每个配置 3 次取中位数；地图系指标用 AMCL 的
`map->odom` 校正（不用 odom+常量平移）。每次 launch 都确认 `/scan` Publisher count = 1、
`controller_server` = active 才开跑。

## 1. 结论

| 项目 | baseline（`nav2_params.yaml`，当前默认） | chassis（`nav2_params_chassis.yaml`） | 判定 |
|---|---|---|---|
| 完成 | **3/3 SUCCEEDED** | **2/3**（run2 ABORTED，停在离目标 5.17 m 处） | ✗ |
| elapsed 中位 | **39.90 s** | **62.92 s**（+57.7%） | ✗ 远超 5% |
| stop_go 中位 | **0** | **3**（run1 = 6） | ✗ |
| min_clearance 中位 | 0.35 m | **0.50 m**（+0.15） | ✓ |
| final_xy_error 中位 | 0.0789 m | 0.0793 m | = |
| final_yaw_error 中位 | 0.429 rad | 0.468 rad | = 同在 goal_checker 0.5 rad 边界 |
| recoveries | 0 | 0（但 run2 触发 2 次） | ✗ |
| alpha_max（/odom） | 2.5 rad/s² | 3.75 rad/s² | — |

**结论：chassis 档整体拒绝，不并入默认档。** 唯一净收益是 min_clearance 从 0.35 提到 0.50 m，
代价是耗时 +57.7%、3 次里 1 次失败、出现 3 次停走抖动，按验收规则（elapsed 劣化不得超过 5%）
必须回滚。默认档继续用 `nav2_params.yaml`。

## 2. 归因（每次只改一组，逐步收敛）

| 复测配置 | run 数 | elapsed（各次 → 中位） | stop_go | 结论 |
|---|---|---|---|---|
| baseline | 3 | 41.16 / 39.90 / 39.06 → **39.90** | 0 | 基准 |
| chassis 全量 | 3 | 62.92 / 109.00(ABORT) / 47.26 → **62.92** | 3 | 拒绝 |
| G3 = baseline + 打分/时序组（prune_plan+prune_distance、PathAlign/GoalAlign.forward_point、PathDist/GoalDist/GoalAlign.scale、BaseObstacle.scale、RotateToGoal.slowing_factor） | 1 | 58.98 | 4（随后回巢 ABORTED） | **复现回归 → 元凶在这组** |
| baseline + `PathAlign.forward_point_distance 0.30` + `GoalAlign.forward_point_distance 0.25` | 2 | 40.45 / 39.20 → **39.83** | 0 | 中性，**排除** |
| baseline + `BaseObstacle.scale 0.08` | 2 | 56.57 / 48.31 → **52.44** | 2.5（4 / 1） | **主因**：单这一项就 +31.4% |

**被拒参数（按证据强度）**
1. `BaseObstacle.scale: 0.05 → 0.08` —— **主因**。单改即复现：中位 52.44 s（+31.4%）、
   stop_go 4 次、run1 里 DWB 在门口停止 8 s，触发 progress_checker「Failed to make progress」。
   障碍代价权重抬高后，DWB 在 1.8 m 门洞处宁可原地停住也不选穿越轨迹；随后 progress_checker
   超时 abort、清代价地图重试，耗时全部堆在这里。
2. `prune_plan / prune_distance`、`PathDist.scale 30`、`GoalDist.scale 20`、
   `GoalAlign.scale 18`、`RotateToGoal.slowing_factor 3.0` —— 与主因同组，G3 复测已复现回归，
   按「一次只加一组」原则随主因一并回滚，**未单独赋值**。
3. `PathAlign.forward_point_distance 0.30` / `GoalAlign.forward_point_distance 0.25` ——
   **单独测过，中性**（39.83 s / stop_go 0），不是元凶；但因为整档被拒，不单独保留。
4. `acc_lim_x 0.9 / decel -1.2`、`acc_lim_theta 3.0 / decel -3.0`、`vy_samples 5`、
   `vtheta_samples 40`、`sim_time 2.2`、`transform_tolerance 0.2`、
   `progress_checker 0.15/8.0`、`velocity_smoother 1.8/3.0` —— **未单独复测**。
   全量档已被拒且 G3 单独就能复现主要回归，没有继续拆分的价值；下一轮若要单独降
   `acc_lim_x`，必须单独成组再跑，不能和打分参数混在一起。

## 3. 逐次原始数据

**baseline（`/tmp/bench/base5.json`）**

| run | status | elapsed s | path m | v_max | a_max | alpha_max | stop_go | final_xy | final_yaw | min_clr | recov |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | SUCCEEDED | 41.161 | 13.484 | 0.40 | 1.25 | 2.5 | 0 | 0.0502 | 0.4292 | 0.35 | 0 |
| 2 | SUCCEEDED | 39.904 | 13.348 | 0.40 | 1.05 | 2.5 | 0 | 0.0789 | 0.4657 | 0.35 | 0 |
| 3 | SUCCEEDED | 39.061 | 13.388 | 0.40 | 1.21 | 2.5 | 0 | 0.0811 | 0.4229 | 0.30 | 0 |
| **中位** | 3/3 | **39.904** | 13.388 | 0.40 | 1.21 | 2.5 | **0** | **0.0789** | 0.4292 | **0.35** | 0 |

**chassis（`/tmp/bench/chassis.json`）**

| run | status | elapsed s | path m | v_max | a_max | alpha_max | stop_go | final_xy | final_yaw | min_clr | recov |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | SUCCEEDED | 62.921 | 13.467 | 0.40 | 1.25 | 3.75 | 6 | 0.0736 | 0.4896 | 0.30 | 0 |
| 2 | **ABORTED** | 109.004 | 7.215 | 0.40 | 1.25 | 3.75 | 3 | **5.1692** | 0.0396 | 0.60 | 2 |
| 3 | SUCCEEDED | 47.261 | 13.419 | 0.40 | 1.25 | 3.75 | 2 | 0.0793 | 0.4683 | 0.50 | 0 |
| **中位** | 2/3 | **62.921** | 13.419 | 0.40 | 1.25 | 3.75 | **3** | 0.0793 | 0.4683 | **0.50** | 0 |

chassis 档参数已核对真实生效：`ros2 param get /controller_server FollowPath.acc_lim_x` = 0.9、
`acc_lim_theta` = 3.0、`vtheta_samples` = 40、`prune_plan` = true、
`/velocity_smoother max_velocity` = [0.5, 0.0, 1.8]。

**归因复测原始数据**

| 配置 | 各次 elapsed s | 各次 stop_go | 各次 min_clr |
|---|---|---|---|
| G3 组（1 次有效） | 58.981 | 4 | 0.40 |
| baseline + forward_point（2 次） | 40.451 / 39.201 | 0 / 0 | 0.40 / 0.35 |
| baseline + BaseObstacle 0.08（2 次） | 56.571 / 48.311 | 4 / 1 | 0.45 / 0.30 |

数据文件：`/tmp/bench/{base5,chassis,g3,fp,ob}.json`，launch 日志
`/tmp/bench/launch_{base5,chassis2,g3,fp,ob}.log`。

## 4. 观察与下一轮建议

- `final_yaw_error` 两个档都在 0.43–0.47 rad（约 25–27°），顶在 `goal_checker.yaw_goal_tolerance
  0.5` 的边界上。这是**到点朝向精度**问题（RotateToGoal / GoalAlign / xy_goal_tolerance 0.08
  在 0.4 m/s 下偏紧），比底盘特化更值得下一轮单独调，但本轮没有改，也没有数据。
- `alpha_max` 3.75 rad/s²（chassis）超过 `acc_lim_theta 3.0`，是 /odom 单采样差分噪声；
  该指标只看趋势，不当绝对值用。
- 本仿真 plant（gz DiffDrive）把加速度削在 1.0 m/s² / 2.0 rad/s²（见 `SLIP_REPORT.md`），
  所以 `acc_lim_x 0.9` 与 baseline 的 `1.2` 在仿真里差别很小（1.2 也被削成 1.0），
  这一组参数在仿真里本来就测不出区别，不能据此说它更好或更坏。

## 5. 复现命令

```bash
bash /tmp/killall.sh          # 单独一条
cd ~/ros2_ws && source install/setup.bash
ros2 launch s300_nav patrol_bringup.launch.py headless:=true gui:=false patrol:=false \
  params_file:=/home/okashi/ros2_ws/src/s300_nav/config/nav2_params.yaml \
  > /tmp/bench/launch_base5.log 2>&1
# 等 controller_server active、/scan Publisher count == 1
python3 /tmp/bench/drive.py --tag base5 --log /tmp/bench/launch_base5.log --runs 3 --home-first
```
