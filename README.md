# wheeltec-patrol

Wheeltec S 系列差速小车的巡逻调度工作区（ROS 2 Jazzy）。本仓库只放**自己写的**包，
厂商包（radar / mic / camera / 语音等，约 700 MB）不进版本库。

## 包含

| 路径 | 作用 |
|---|---|
| `src/wheeltec_patrol/` | 巡逻调度、Web 控制台、工位叫车、重定位状态机 |
| `src/turn_on_wheeltec_robot/` | 底盘/EKF/雷达启动与参数（按本车实测改过） |
| `src/wheeltec_robot_nav2/` | Nav2 参数、BT、launch |
| `src/my_laser_filter/` | 激光滤波 |
| `src/wheeltec_mapping_bringup/` | 一键建图 |
| `src/cbgl_ros2/` | 整圈重定位搜索后端 |
| `src/wheeltec_robot_slam/` | slam_toolbox 封装 |
| `src/interfaces/` | 自定义消息 |
| `tools/` | 冒烟测试、配网页、日志轮转等运维脚本 |
| `maps/` | 地图、停车点、工位、特殊点 |

## 构建（在车上）

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select wheeltec_patrol turn_on_wheeltec_robot \
  wheeltec_nav2 my_laser_filter wheeltec_mapping_bringup cbgl_ros2 interfaces
source install/setup.bash
python3 tools/smoke_test.py     # 67 项自检，只读/零速
```

## 项目管理文档

见另一仓库 `wheeltec-patrol-pm`（`pm/` 目录）。

## 安全约束

网页"取消任务"不是硬件急停；真车测试必须有人守着实体急停。
