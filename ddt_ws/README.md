# ddt_ws：D1 全功能迁移工作空间

> **实机操作请先读 [D1 机械狗导航使用说明](../robots/d1/README.md)**：启动、建图、导航、停车、调速与排障。下文保留迁移阶段的记录，驱动和包清单以当前源码及 `colcon list` 为准。

目标：**Ubuntu 22.04 / ROS2 Humble / D1**。

已迁移 `ros2_ws` 中现有的导航、SRU、视觉语言、点云建图导出及辅助脚本，**不迁移旧底盘控制包 `sw01_ros_control`**。原 `ros2_ws` 和 `/home/luo/odin_ws` 不修改，D1 控制使用已有 `src/d1_ros_control/`。

> 当前完成的是源码迁移、Humble 编译兼容和部分离线验证；**尚未完成 D1 实机适配**。传感器驱动、现场地图、模型依赖、D1 参数和安全保护仍需落实。

详细改动清单见 **[D1_ADAPTATION.md](docs/D1_ADAPTATION.md)**；已完成事项见 [CHANGELOG.md](CHANGELOG.md)。

## 功能范围

| 功能包 | 功能 | 当前状态 |
| --- | --- | --- |
| `nav_interfaces` | 任务、规划服务、导航 action 接口 | 已迁移、编译 |
| `ons2_bringup` | 档案驱动的 TF、扫描链路、规划器与桥启动 | 已迁移；D1 档案已有，现场参数待验收 |
| `sliding_map` | 动态障碍记忆、局部栅格、虚拟 360° 扫描 | 已迁移；轮廓/TF 待标定 |
| `map_planner` | 全局 A*、路径安全验证、扫描/点云滤波 | 已迁移；现场地图/安全距离待配置 |
| `neupan_ros` | NeuPAN MPC/DUNE 的 ROS2 导航 action | 已迁移；D1 运动模型待配置 |
| `mission_manager` | 多路点任务、重规划、恢复及对齐交接 | 已迁移；任务链路待联调 |
| `atomic_move` | 短距离移动、转向、最终对齐 | 已迁移；D1 控制参数待标定 |
| `pointcloud_saver` | 点云积累、滤波、PCD 导出 | 已迁移；点云/TF 待验证 |
| `sru_nav` | 深度视觉无图导航 | 已迁移；ONNX 模型和 `onnxruntime` 缺失 |
| `odin_vlm_terminal` | 相机图像与本地 VLM 推理服务交互 | 已迁移；相机/推理服务待配置 |

加上已有 `d1_bringup`、`ddt_msgs`、`user_command`，共 **13 个可识别 ROS2 功能包**。
`d1_ros_control` 是包含这三个包的容器目录。

`src/odin_ros_driver/` 保留原目录，但原工程该子模块未初始化，目录为空，**并未迁移可运行的 Odin 驱动实现**。
编辑器缓存 `.vscode/` 和原工作空间的构建产物不迁移。

## 辅助脚本

原 `ros2_ws/scripts/` 的 8 个脚本已迁移到 `scripts/`：

- `mock_odin_driver.py`：模拟传感器输入。
- `waypoint_goal_bridge.py`：RViz/Foxglove 目标与路点任务转换。
- `node_health_monitor.py`：节点健康和导航停止联动。
- `remote_monitor.py`：远程状态监测。
- `sru_cmd_vel_relay.py`：SRU 速度使能门控与转发。
- `start_sru_ros2.sh`：SRU 环境、模型检查和启动，已切换 Humble/ddt_ws。
- `test_nav_control_ros2.py`：交互任务控制台，默认只读，已去掉旧底盘服务默认绑定。
- `test_nav_control_chassis.py`：控制台使能入口的测试。

D1 桥已按 SW01 对齐三轴限速、50 Hz 发送、断流归零及 `~/enable` 软件门控，详见 [D1_BRIDGE.md](docs/D1_BRIDGE.md)。控制台仍默认不绑定使能服务；核对实际命名空间后显式配置 `D1_CHASSIS_ENABLE_SERVICE`（例如 `/d1/user_command_node/enable`）。**软件门控不验证硬件控制权，也不是硬件急停。**
原 `scripts/ons2_sw01*.sh` 位于仓库根目录，不属于 `ros2_ws`，未复制，也不能直接用于 D1。

## 编译与环境

建议使用新的 Bash 终端，避免同时加载 Jazzy 或原 `ros2_ws`。

```bash
source /opt/ros/humble/setup.bash
cd ~/Odin-Nav-Stack2/ddt_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2 \
  colcon build --symlink-install --executor sequential \
  --cmake-args -DBUILD_TESTING=OFF

source ~/Odin-Nav-Stack2/ddt_ws/setup.bash
colcon list --base-paths src
```

`setup.bash` 只加载环境，不启动节点、不发送运动指令。它补充了共享算法与档案助手路径；不要只加载 `install/setup.bash` 后就假定 bringup 的 `robot_profile` 可导入。

共享依赖仍位于仓库根目录：

- `../NeuPAN/`：算法与 ROS2 shim。
- `../sru/src/`：SRU 共享代码，通过包内相对符号链接使用；迁移时保留了链接。
- `../scripts/lib/robot_profile.py`：档案读取和 launch 参数转换。
- `../robots/`：模板与参考档案，D1 配置位于 `../robots/d1/`，现场参数仍需验收。

因此 **ddt_ws 目前不是脱离原仓库可独立运行的分发包**。不要单独搬走它而丢弃上述共享目录。

系统运行依赖还包括 `pointcloud_to_laserscan`、`tf2_ros`、`nav2_map_server`、`cv_bridge` 等；可先检查清单中的依赖：

```bash
cd ~/Odin-Nav-Stack2/ddt_ws
rosdep check --from-paths src --ignore-src --rosdistro humble
```

NeuPAN Python 依赖见 `../NeuPAN/pyproject.toml`；SRU 见 `../sru/requirements.txt`。
本次仅检查了 Python 模块可发现性：NeuPAN 主要模块可发现，`onnxruntime` 不可发现；这不等于算法、求解器、视觉 ABI 或模型推理运行通过。

## 安全的启动文件检查

```bash
source ~/Odin-Nav-Stack2/ddt_ws/setup.bash
ros2 launch ons2_bringup bringup.launch.py --show-args
ros2 launch mission_manager mission_manager.launch.py --show-args
ros2 launch atomic_move atomic_move.launch.py --show-args
ros2 launch sru_nav sru_nav.launch.py --show-args
```

`--show-args` 不启动节点，不验证地图、TF、模型或底盘通信。
D1 档案、传感器和桥保护未确认前，不要移除该参数尝试实机导航，也不要运行带 `--allow-motion` 的控制台。

原工作空间 README 仅作为来源记录保存在 `docs/ROS2_WS_ORIGINAL.md`，其中的 Jazzy/SW01 操作说明不适用于 D1。

## D1 网页控制台

沿用根目录网页，已适配 Humble / `ddt_ws` / D1 直连底盘桥：

```bash
cd ~/Odin-Nav-Stack2
# 先按实机确认 ROS_DOMAIN_ID 和 D1_CHASSIS_NAMESPACE。
bash scripts/ons2_d1_web.sh --port 18090
```

打开网页不启动导航；网页启动导航默认将桥锁定零速，需要确认底盘就绪后显式允许非零指令。
地图、任务、手控、软件门控、录包与部署细节见 [D1_WEB_CONSOLE.md](docs/D1_WEB_CONSOLE.md)。
实机相机、音频、录包与完整导航仍未验收。
