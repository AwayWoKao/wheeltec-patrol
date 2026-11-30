# slam_toolbox 定位迁移说明（AMCL → slam_toolbox localization）

## 改动清单
1. `patrol_node.py`：新增 ROS 参数 `localization_source`（默认 `amcl`，可设 `slam_toolbox`）。
   - `amcl`：行为与原来完全一致（订阅 /amcl_pose）。
   - `slam_toolbox`：位姿从 TF `map->base_footprint` 读取（lookup，10Hz），`/pose` 仅作心跳；
     快照 `state.amcl` 键保留（网页无需改），新增 `source` 字段标识后端。
2. `slam_toolbox_localization.yaml`：定位模式参数（odom_combined/base_footprint 帧、加载 my_map 位姿图、地图 2s 刷新）。
3. `wheeltec_nav2_slam_loc.launch.py`：导航启动（slam_toolbox 定位版）。
4. 巡逻服务启动加参数：`-p localization_source:=slam_toolbox`。

## 前置条件：位姿图文件
slam_toolbox 定位模式需要序列化位姿图：`/home/gdut/ros2_ws/maps/my_map.posegraph`（+`.data`）。
当前只有 my_map.pgm/yaml（nav2_map_server 格式），两者不能互转，必须用 slam_toolbox 重建一次图：

1. 用原有建图方式建图（online_async，slam_toolbox）：
   ~~~bash
   ros2 launch wheeltec_slam_toolbox online_async_launch.py
   ~~~
2. 建完后**不要关节点**，手动序列化（新地图名 my_map_v2，避免覆盖）：
   ~~~bash
   ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph      "{filename: '/home/gdut/ros2_ws/maps/my_map_v2'}"
   ~~~
   生成 my_map_v2.posegraph + my_map_v2.data（+ 若 use_map_saver=true 还会存 pgm/yaml）。
3. 把 `slam_toolbox_localization.yaml` 的 `map_file_name` 指到 `my_map_v2`。
4. Web 停车点是按 my_map.pgm 的坐标存的——slam_toolbox 重建图时**从同一个起点建**
   （或建图后用 /initialpose 校准一次），坐标系保持一致即可复用旧点。

## 服务切换步骤（真机）
~~~bash
# 1) 改 patrol 服务启动参数（加 localization_source）
systemctl --user edit wheeltec-patrol.service
#   ExecStart 追加： -p localization_source:=slam_toolbox
# 2) 重启巡逻服务
systemctl --user restart wheeltec-patrol.service
# 3) 导航栈改用新 launch（手动测试时）
ros2 launch wheeltec_nav2 wheeltec_nav2_slam_loc.launch.py
~~~

## 回滚（30 秒）
- 巡逻服务：去掉 `-p localization_source:=slam_toolbox`（或不加参数=默认 amcl），重启服务。
- 导航栈：仍用 `ros2 launch wheeltec_nav2 wheeltec_nav2.launch.py`。
- patrol_node 两种模式下 API/网页完全一致，无状态残留。

## 已知差异（AMCL vs slam_toolbox 定位）
| 项 | AMCL | slam_toolbox |
|---|---|---|
| 初始位姿 | 粒子云扩散，可远距收敛 | 需要接近真实位置（图匹配） |
| 里程计 TF | amcl 发 map->odom | slam_toolbox 发 map->odom_combined |
| 地图更新 | 静态 | 2s 内刷新栅格（动态障碍可感知） |
| 位姿话题 | /amcl_pose | /pose（patrol 从 TF 取，不依赖话题） |
| 雷达话题 | /scan_filtered | /scan（原始） |
