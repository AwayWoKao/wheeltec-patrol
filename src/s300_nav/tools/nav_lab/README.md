# nav_lab — 导航调参实验台

## 用法

```bash
cd ~/ros2_ws && source install/setup.bash
python3 src/s300_nav/tools/nav_lab/nav_lab.py src/s300_nav/tools/nav_lab/scenarios/u_turn_stuck.yaml
python3 src/s300_nav/tools/nav_lab/nav_lab.py src/s300_nav/tools/nav_lab/scenarios/   # 跑全部
```

每个场景独立 `ROS_DOMAIN_ID` / `GZ_PARTITION`，跑完按进程组强杀，不会残留。

## 场景格式

```yaml
name: u_turn_stuck
world: patrol_complex.sdf
world_name: patrol_world      # gz 服务名，注入障碍要用
map: patrol_complex.yaml
spawn: [-8.2, 2.6, 0.0]
obstacles:                    # 用 gz service 注入，不改地图
  - {name: lab_front, pose: [-7.60, 2.60, 0.6], size: [0.15, 1.2, 1.2]}
goal: [-4.5, 2.6, 0.0]
expect:
  max_contacts: 0
  max_duration_s: 60
  max_recoveries: 3
```

## 输出

- `/tmp/nav_lab/results.json`：每场景的 status / 耗时 / 脱困次数 / Monitor 停车次数
- 终端打印对比表，直接看 PASS/FAIL

## 已内置场景

| 场景 | 验证点 |
|---|---|
| `u_turn_stuck` | 车头前 0.125 m 有障碍：脱困能否触发并绕出 |
| `narrow_door_east` | 0.90 m 门洞能否通过 |

## scenarios_archive/

`west_door_fallback` 依赖 Lattice 规划器专用的西门兜底行为树（`navigate_to_pose_west_door.xml` 里原本硬编码 `planner_id="Lattice"`，已改为 `GridBased`）。
当前的 `nav2_params_escape.yaml` 不带 Lattice 插件，该场景在 NavFn 下会在进门前的对正段失败，故移出默认场景集，保留作回归参考。
