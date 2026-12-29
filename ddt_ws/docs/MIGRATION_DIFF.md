# 迁移来源与副本差异

- 来源：`../ros2_ws/src/`（不含 `sw01_ros_control`）及 `../ros2_ws/scripts/`。
- 保留原目录不动。复制完成时用 `diff -qr` 确认一致，再做以下迁移兼容改动。
- `ROS2_SOURCE_SHA256.json` 记录迁移来源文件 SHA256，便于后续检查原工程与比对副本；不跟踪运行缓存、编辑器文件和构建产物。
- `sru_nav/sru` 的相对符号链接已原样保留。`odin_ros_driver` 原目录为空。
- 新增 `setup.bash`、当前 README 与 D1 适配/来源文档；初次迁移时 D1 桥未修改。2026-11-30 已在副本中按 SW01 对齐桥软件策略，详见 `D1_BRIDGE.md`；原 SW01 与 D1 桥来源目录仍保留不动。

## 与来源不同的文件

- `src/d1_ros_control/user_command/`：速度策略、ROS 节点、launch/config、构建依赖及新增离线测试。

- `src/atomic_move/src/atomic_move_node.cpp`
- `src/map_planner/scripts/odin_slam_temporal_filter.py`
- `src/mission_manager/src/mission_manager_node.cpp`
- `src/neupan_ros/scripts/neupan_action_node.py`
- `src/odin_vlm_terminal/scripts/ros_vlm_terminal.py`
- `src/ons2_bringup/package.xml`
- `src/ons2_bringup/test/test_robot_profile_bridge.py`
- `src/pointcloud_saver/package.xml`
- `src/sru_nav/setup.py`
- `scripts/node_health_monitor.py`
- `scripts/start_sru_ros2.sh`
- `scripts/test_nav_control_chassis.py`
- `scripts/test_nav_control_ros2.py`

具体修改原因与验证结果见 `../CHANGELOG.md`。
