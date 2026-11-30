# wheeltec_mapping_bringup — 一键建图

    ros2 launch wheeltec_mapping_bringup one_key_mapping.launch.py
    ros2 launch wheeltec_mapping_bringup one_key_mapping.launch.py rviz:=true

启动：底盘串口 + EKF + URDF + X10 雷达(/scan) + laser_filter(/scan_filtered)
     + slam_toolbox(async 建图，自动激活)。每个节点只启动一份，杜绝重复冲突。

建图完成、**关节点之前**序列化位姿图（定位模式必需）：

    ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
      "{filename: '/home/gdut/ros2_ws/maps/my_map_v2'}"
    ros2 run nav2_map_server map_saver_cli -f /home/gdut/ros2_ws/maps/my_map_v2

之后切换 slam_toolbox 定位（详见 wheeltec_nav2/SLAM_LOC_MIGRATION.md）。
