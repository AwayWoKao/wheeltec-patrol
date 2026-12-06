# DWB 调参进度（暂停快照）

> 暂停时间：2026-12-02T13:5x（Asia/Shanghai）。原因：同一台机器上要给用户做实时 GUI 演示，
> 两套 Gazebo+Nav2 会互相污染数据。**恢复时先 `bash /tmp/killall.sh`（独立一次调用）**。

## 已完成

| 步骤 | 状态 | 说明 |
|---|---|---|
| Step 0 清配置 | ✅ 无需改动 | `nav2_params.yaml` 里 `controller_plugins: ["FollowPath"]`、`FollowPath.plugin: dwb_core::DWBLocalPlanner`，全仓库 `grep PatrolController` 无命中，`package.xml` 也没有对应 exec_depend。当前 sim 基线值已核对：vtheta_samples 20、acc/decel_lim_theta ±2.0、无 prune_plan/prune_distance、无 Oscillation.oscillation_reset_dist、progress_checker 0.30/12.0、goal_checker 0.25/0.5 |
| Step 0 重建 | ⏳ 未执行 | 只改了 `src/s300_nav/CMakeLists.txt`（新增 `install(PROGRAMS tools/dwb_benchmark.py DESTINATION lib/${PROJECT_NAME})`），**还没 colcon build** |
| Step 1 基准脚本 | ✅ 已写 | `src/s300_nav/tools/dwb_benchmark.py`（单 run → JSON，含 min_clearance EDT、recoveries 计数、odom→map 偏移自动判定） |
| Step 2+ 实测 | ❌ 0 个 run | 尚未启动过任何仿真，**没有任何测量数据**；报告里的表全部为空，不得编造 |

## 恢复后的执行顺序

1. `bash /tmp/killall.sh`（单独调用）→ `colcon build --packages-select s300_nav` → 确认
   `install/s300_nav/share/s300_nav/config/nav2_params.yaml` 与源码一致。
2. 起 baseline：
   `ros2 launch s300_nav patrol_bringup.launch.py headless:=true gui:=false patrol:=false params_file:=<abs>`，
   log 重定向到 `/tmp/bench/launch_<tag>.log`；等 `ros2 lifecycle get /controller_server` = active
   且 `ros2 topic info /scan | grep "Publisher count"` == 1。
3. 每个配置 3 个 run（目标 `(2.6, 3.6, yaw 0)`），run1/run2 之间用 `(‑8.2, 0, yaw 0)` 回巢，
   只统计出程；3 个 run 取中位数。
4. 代数：baseline → A → A+B → A+B+C → (+D)，一次只加一组，按验收门槛（min_clearance / elapsed_s
   恶化 ≤5%，且 stop_go_count / alpha_max / final_xy_error / recoveries 至少一项改善）决定收/弃。

## 已知风险 / 注意

- 速度链是 `controller_server → cmd_vel_nav → velocity_smoother → /cmd_vel`，smoother 的
  `max_velocity[2]=1.2`、`max_accel[2]=2.0` 会**截断** DWB 的 `max_vel_theta 1.8` /
  `acc_lim_theta 3.0`，所以 /cmd_vel 上测到的 alpha_max 上限只有 ~2.0 rad/s²；报告里要显式说明
  （不改 smoother，因为不在允许的改动组里）。
- `/odom` 来自 gz DiffDrive：脚本用首个采样自动判定它是「相对出生点」还是「世界系」，
  偏移量写进 JSON（`start_xy`）。
- 产物：`/tmp/bench/<tag>_run{1,2,3}.json`、`/tmp/bench/<tag>.json`（中位数）、
  `/tmp/bench/launch_<tag>.log`。

---

# 停止时的状态（2026-12-02 14:20）

用户要求停止。**没有进程在跑**（`ps -eo args | grep -E "gz sim|controller_server|..."` 无残留，
最后一次 chassis launch 被 SIGTERM 杀掉），未再做任何 launch / build / benchmark。

## 实际跑过的配置与 run 数

| 配置 | 参数文件 | 启动次数 | 完成的测量 run | 数据文件 |
|---|---|---|---|---|
| baseline（第 1 版 harness，odom 系指标） | `nav2_params.yaml` | 1 | 3/3 全部 SUCCEEDED | `/tmp/bench/base_run{1,2,3}.json` |
| baseline（第 2 版，只修了时基） | `nav2_params.yaml` | 1 | 3/3 全部 SUCCEEDED | `/tmp/bench/base3_run{1,2,3}.json` |
| **baseline（最终版 harness，AMCL 校正）** | `nav2_params.yaml` | 1 | **3/3 全部 SUCCEEDED** | `/tmp/bench/base4_run{1,2,3}.json` |
| **chassis profile** | `nav2_params_chassis.yaml` | 1（已起来，被杀） | **0/3** | 无（`launch_chassis.log` 只有启动日志） |
| slip 测量 | — | 0 | **0/3 机动** | 无 |

判据：`ros2 lifecycle get /controller_server` = active、`/scan` Publisher count = 1 都确认过才开跑。

## baseline 真实数字（最终版 harness，3 run，路线 spawn → (2.6, 3.6, yaw 0)）

| run | status | elapsed_s | path_len_m | v_max | a_max | alpha_max | stop_go | final_xy_err | final_yaw_err | min_clearance | recoveries |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | SUCCEEDED | 40.251 | 13.478 | 0.40 | 1.25 | 2.5 | 1 | 0.0913 | 0.438 | 0.35 | 0 |
| 2 | SUCCEEDED | 40.901 | 13.323 | 0.40 | 1.25 | 2.5 | 0 | 0.0585 | 0.438 | 0.40 | 0 |
| 3 | SUCCEEDED | 39.601 | 13.415 | 0.40 | 1.25 | 2.5 | 0 | 0.0993 | 0.438 | 0.40 | 0 |
| **中位数** | 3/3 成功 | **40.251** | 13.415 | 0.40 | 1.25 | 2.5 | 0 | **0.0913** | 0.438 | **0.40** | 0 |

（`v_mean` 中位数 0.3304，`distance_actual_m` 11.16 m —— 轨迹确实走了 11 m 以上，不是「日志说成功」，
是 odom 位移 > 0。`wall_rtf` ≈ 1.01。）

早期两版数据保留在 `/tmp/bench/base*.json`，但**不要用**：第 1 版的地图系指标用的是
`odom + 固定平移(-8.2,0)`，而 `/odom` 是轮速积分，5 个 run 后相对真值漂了约 0.5 m
（实测：AMCL 认为车在 (2.636, 3.559)，odom+平移给出 (2.417, 4.015)），所以
`min_clearance` / `final_xy_error` 会被里程计漂移污染。最终版改成用 TF `map->odom`（AMCL）
把 odom 位姿变换到地图系后再算，两个指标才可信。

## 已经能站得住的结论

1. baseline 在固定路线上**可重复**：3/3 成功，elapsed 39.6–40.9 s（±2%），
   final_xy_error 0.06–0.10 m，min_clearance 稳定在 0.35–0.40 m，recovery 0 次。
   这条路线 + 这套测量方法**已经校准好**，随时可以拿 chassis 档来 A/B。
2. **chassis 档一个数字都没有**，所以「chassis 更好/更差」目前**无任何实测依据**，不得写进任何结论。
3. 观测到 `final_yaw_error` 三次都是 0.438 rad（≈25°），是 `goal_checker` yaw 容差 0.5 rad 的边界，
   属于值得单独调的项（RotateToGoal / GoalAlign），但同样只有 baseline 一侧的数据。

## 文件状态：最终 vs 未完成

| 文件 | 状态 |
|---|---|
| `src/s300_nav/config/nav2_params_chassis.yaml` | **可用**。已 yaml 校验 + 语义 diff：只动了 `controller_server.FollowPath`、`progress_checker`、`velocity_smoother`，其余段落（全局规划/代价地图/AMCL/BT/goal_checker）与 baseline **逐段完全相等**。按 spec 还额外把 `min_velocity[2] -1.2 → -1.8`（否则顺时针旋转仍被 1.2 截断，左右不对称）——这是与 spec 的唯一偏差，须在报告里写明。**未实测**。 |
| `src/s300_nav/tools/dwb_benchmark.py` | **可用**（已装到 `install/s300_nav/lib/s300_nav/`）。含 15 个指标 + AMCL 校正 + PGM EDT 净空 + log 恢复计数；baseline 3 run 全跑通。 |
| `src/s300_nav/tools/slip_benchmark.py` | **未验证**，只做了语法检查，**一次都没执行**。实际 gz 话题名 / TFMessage 帧名 / 采样率都没确认过，不能当成可用工具。 |
| `src/s300_sim/urdf/s300_gz.urdf.xacro` | 已加 `gz-sim-pose-publisher-system`（`publish_model_pose=true`），**未 build、未启动验证**。 |
| `src/s300_sim/launch/gazebo.launch.py` | 已加 `/world/patrol_world/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V` bridge，**未 build、未验证**（`gz topic -l` 里 `/world/patrol_world/pose/info` 存在，但没有桥接验证）。 |
| `src/s300_nav/config/SLIP_REPORT.md` | **不存在**（一步都没跑）。 |
| `src/s300_nav/CMakeLists.txt` | 已加 `install(PROGRAMS tools/dwb_benchmark.py ...)`；`colcon build --symlink-install --packages-select s300_nav` 通过。`s300_sim` **未 build**。 |

## 恢复时的注意事项

- 先 `bash /tmp/killall.sh`（独立一次调用）→ `colcon build --symlink-install --packages-select s300_sim s300_nav`。
- 直接复用：`python3 /tmp/bench/drive.py --tag chassis --log /tmp/bench/launch_chassis.log --runs 3 --home-first`
  （launch 用 `params_file:=/home/okashi/ros2_ws/src/s300_nav/config/nav2_params_chassis.yaml`），
  和 `base4` 对比即可，方法是同一套。
- 别忘了 `/scan` Publisher count 必须是 1；每个配置只起一次 launch，run 之间回巢 `(-8.2, 0, yaw 0)`。
