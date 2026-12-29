# D1 适配改动清单

环境：Ubuntu 22.04、ROS2 Humble。更新日期：2026-12-01。

## 一、已经完成，不要与实机适配混淆

- [x] 从 `ros2_ws` 拷贝 10 个现有功能包和全部 8 个辅助脚本。
- [x] 不迁移 `sw01_ros_control`，保留已有 D1 底盘桥三个包。
- [x] 在副本中修复 Humble 服务/客户端 QoS 参数接口，切换脚本的 Jazzy/旧工作空间路径。
- [x] 新增环境加载脚本，保留 NeuPAN、SRU 与档案助手的共享源码依赖。
- [x] 去掉控制台对旧底盘使能服务的默认绑定，缺少真实 D1 服务时使能入口明确不可用。
- [x] 13 个包编译成功，部分离线回归测试通过；未运行实机控制。

## 二、必须改动或补齐：按优先级执行

### P0：底盘接口与安全（先于任何上车测试）

**涉及文件**

- `src/d1_ros_control/user_command/src/sdk_command_node.cpp`
- `src/d1_ros_control/user_command/include/sdk_command/sdk_command_node.hpp`
- `src/d1_ros_control/user_command/launch/user_command.launch.py`
- `src/d1_ros_control/user_command/config/param.yaml`
- `src/d1_ros_control/d1_bringup/include/d1_utils/topic_names.hpp`
- `scripts/test_nav_control_ros2.py`

**2026-11-30 已实现：按 SW01 对齐上层速度策略，保留 D1 底层协议**

用户确认 D1 与 SW01 的运动能力一致，桥按 vx/vy/wz 三轴能力实现，不屏蔽横移。
详细参数、接口和测试步骤见 [D1_BRIDGE.md](D1_BRIDGE.md)。

- [x] `/cmd_vel` → 缓存最新速度 → 50 Hz wall timer → D1 `UserCommand`；不再依赖上游频率直接转发。
- [x] vx/vy 分别限幅至 ±1.0 m/s，wz 限幅至 ±1.0 rad/s；NaN/Inf 对应分量归零。
- [x] steady clock 超时 0.5 s 持续输出零速；支持 `cmd_vel_decay_window`，默认 0.0，与 SW01 一致。
- [x] `~/enable` (`std_srvs/SetBool`) 软件门控；默认 `require_enable=false`，重新使能后只执行新指令。
- [x] 默认只有 `/cmd_vel` 一个入口。网页入口显式设置 `web_cmd_vel_topic` 才打开；兼容模式采用最新到达指令覆盖同一缓存，不提供人工优先权，不会回退到旧来源。
- [x] launch 声明并传入限速、超时、控制频率、命名空间及输入/输出话题参数；档案 `robots/d1/robot.yaml` 已接入。
- [x] 保留序列号命名空间、相对输出 `command/user_command`、`frame_id=cmd`、高度 0.2 和空 `fsm_mode`。D1 档案与包级默认值一致，桥直接向底盘控制器发布 `/<底盘命名空间>/command/user_command`，不经过 `network_cmd_node`；实机仍需核对桥与底盘 namespace 一致。
- [x] 正常退出时，在 ROS context 失效之前尽力发送零速；输出队列 depth=1、volatile，不保留历史运动指令。
- [x] 新增软件策略、隔离 ROS 节点以及档案/launch 接线测试；编译和离线验证通过。

**仍需实机核对**

- [ ] 与 D1 底层核对输出话题、QoS、FSM 和高度字段语义，以及三轴速度单位、方向和坐标系。
- [ ] 确认底层具备独立 watchdog：桥进程卡死、SIGKILL 或网络断开时，桥无法继续发送零速。
- [ ] 核对底层控制权、运动模式和故障反馈协议；当前提供的 D1 消息接口不足以实现 SW01 的 SDK 控制权/故障/MOVE 门控。软件使能成功不代表获得底层控制权。
- [ ] 验证硬件急停、人工接管以及上游速度 mux；开启网页兼容入口时尤其需要验证来源仲裁。
- [ ] 在测试台验证方向、限幅、断流和停止，再在受控场地低速测试；本次没有连接或控制实机。

控制台仍要求显式设置 `D1_CHASSIS_ENABLE_SERVICE`；默认 `/d1` 命名空间时可设置为
`/d1/user_command_node/enable`。这只是本桥的软件门控，不是硬件急停。

### P1：建立真实 D1 档案和 NeuPAN 运动模型

**已有文件**：仓库根目录 `robots/d1/robot.yaml`、`robots/d1/neupan/config.yaml`、`robots/d1/neupan/planner.yaml`。
本次只修改档案的 `bridge` 配置，不修改用户准备的策略、DUNE 权重、几何或外参；已有配置仍需结合实际标定验收。

- [ ] 实测 `geometry.footprint` 的长度、宽度、半径与安全边界，明确控制旋转中心。
- [ ] 实测 `geometry.sensor_mount`；模板方向是“传感器 parent → 底盘 child”，不要把变换方向弄反。
- [ ] 明确 `supports_strafe` 与 NeuPAN 的 `robot.kinematics`（diff/omni 等）相符。
- [ ] 在 `planner.yaml` 配置 `robot.length/width/max_speed/max_acce`、`ref_speed`、`step_time` 等，不沿用旧平台的运动边界。
- [ ] 在 `config.yaml` 配置 `topic`、`frame`、`planner_config_file`、速度反馈与执行延迟补偿。
- [ ] 选择 DUNE：`pan.dune_use_analytic: true` 的解析模式不依赖 MLP checkpoint；若使用学习模式，确认 D1 的几何与 checkpoint 对应，并核对实际模型路径。

D1 桥档案中的 ROS2 包名应该是：

```yaml
bridge:
  ros2:
    package: user_command
    launch: user_command.launch.py
```

`d1_ros_control` 不是可 launch 的 ROS2 包。`user_command.launch.py` 已声明桥参数，档案的 common → native → ros2 合并结果会以明确类型传给节点，限速和超时现在实际生效。

### P1：传感器驱动、话题与 TF

**涉及文件**

- `src/odin_ros_driver/`：当前为空，需要单独准备 Humble 可用的真实驱动。
- `src/ons2_bringup/launch/bringup.launch.py`
- `src/sliding_map/config/sliding_map.yaml`
- `src/map_planner/config/odin_cloud_filter.yaml`
- `src/map_planner/scripts/odin_slam_temporal_filter.py`
- D1 档案与 NeuPAN 的 `config.yaml`

**待完成**

- [ ] 如果继续用 Odin，补齐驱动并验证 `/odin1/odometry`、`/odin1/cloud_slam`、图像和深度流。
- [ ] 如果换传感器，修改对应参数、remap 或副本源码，不能只改档案顶层 `topics/frames`。
- [ ] 明确 `map → odom → base_link` 及传感器 TF 的发布方、方向、时间戳和唯一性。
- [ ] 检查 bringup 中仍固定的 Odin 内部外参、`imu`/Odin frame 以及点云输入话题。
- [ ] 修改局部地图的 `base_frame`、`footprint_frame`、`input_scan_topic` 等，并确认机身自过滤正确。
- [ ] 按安装高度调整 `min_height/max_height`、扫描距离和地面/近场过滤参数。
- [ ] 若更换点云话题，修改滤波器的 `check_stack_config()` 默认 Odin 话题校验；仅改 YAML 可能被拒绝。

**重要**：`robot_profile.py` 只映射部分参数；它不会自动替换所有节点中的固定话题/坐标系。

### P1：地图与定位

**涉及文件/外部组件**

- `src/map_planner/maps/` 中现有地图资产；它们已随源码拷贝，但不保证适用于 D1 的现场。
- `src/map_planner/config/nav_params.yaml`
- D1 档案 `navigation` 节点。
- 系统 `nav2_map_server` 及实际定位/重定位来源。

- [ ] 准备对应现场的地图 YAML/图像或重新建图，确认分辨率、原点、地图 frame。
- [ ] 配置地图服务器及 configure/activate 生命周期。
- [ ] 确认谁提供 `map → odom`；地图服务器本身不提供定位。
- [ ] 按 D1 轮廓修改 `inflation_radius`、安全距离、动态障碍代价、路径有效性阈值。
- [ ] 验证窄通道、起点自遮挡、动态障碍记忆与地图更新时间，不套用旧底盘安全半径。

### P2：末端对齐与任务调度

**涉及文件**

- `src/atomic_move/config/atomic_move.yaml`、`src/atomic_move/launch/atomic_move.launch.py`
- `src/mission_manager/launch/mission_manager.launch.py`
- `src/map_planner/config/nav_params.yaml`
- 必要时 `src/mission_manager/src/mission_manager_node.cpp`

- [ ] 标定原子运动的 PID、最小/最大线角速度、容差、脉冲与 settle 时间；当前参数含旧平台经验值。
- [ ] 核对 `control_frame`、`base_frame`、里程计与 TF 新鲜度。
- [ ] 核对导航 action、规划服务、停止/使能话题及任务结束后的控制权交接。
- [ ] 配置超时、分段长度、重规划频率、恢复策略；先验证基本导航，再启用复杂恢复/跟随。
- [ ] 如需不同 D1 参数，增加 launch 参数或配置覆盖；不要假定档案 `mission` 所有字段已被现有 ROS2 launch 使用。

### P2：D1 启动/停止编排与控制台

**2026-12-01 已实现**：`scripts/ons2_d1.sh`、`ons2_d1_stop.sh`、`ons2_d1_mapless.sh`、`ons2_d1_web.sh`；沿用根目录网页，详见 `D1_WEB_CONSOLE.md`。

- [x] 编排地图服务器、`ons2_bringup`、`mission_manager`、`atomic_move`、路点桥与健康监控；默认复用外部 Odin 驱动，可显式指定外部 launch。
- [x] 网页启动脚本默认给 D1 桥传 `require_enable=true`，锁定零速；网页通过桥的 SetBool 服务解除，并显示真实软件门控话题状态，不伪造硬件反馈。
- [x] 停止仅作用于 `ons2_d1` 会话：尝试关闭门控、SIGINT、关闭 panes；不全局 pkill，不停止外部底盘/驱动及独立录包。
- [x] D1 网页及其启停/录包加载 Humble 与 `ddt_ws/setup.bash`，不使用原 Jazzy/SW01 脚本、地图目录或 SDK 话题预设。
- [x] 隔离 HTTP→ROS 2 假外围联调与脚本桩测试，验证地图/TF、航点请求、三轴手控、门控停止/解除和 namespace 接线；未启动真实桥或发送实机指令。
- [ ] 实机核对地图定位、TF、相机/音频、录包及任务/健康监控/手控速度来源交接；离线通过不等于安全停车验收。

统一 `ons2_bringup` **不自动启动整个任务系统**；地图服务器、任务管理与原子运动仍需要外层编排。
`node_health_monitor.py` 和 `sru_cmd_vel_relay.py` 含停止/速度转发行为，并非完全被动监控，不要在未确认话题的情况下运行到真实底盘上。

## 三、可选功能：需要时再适配

| 功能 | 涉及文件 | 需要改动/准备 |
| --- | --- | --- |
| SRU 无图视觉导航 | `src/sru_nav/config/sru_nav_ros2.yaml`、`src/sru_nav/launch/sru_nav.launch.py`、`scripts/start_sru_ros2.sh`、`scripts/sru_cmd_vel_relay.py` | 准备 `vae_encoder.onnx`、`nav_policy.onnx` 和 `onnxruntime`；核对深度格式/尺度、odom twist 坐标系、`policy_scale`、5 Hz 控制与门控；同一 TF 不重复发布 |
| VLM 图像交互 | `src/odin_vlm_terminal/launch/odin_vlm_terminal.launch.py`、`scripts/ros_vlm_terminal.py`（位于该包内） | 配置 D1 相机 topic、raw/compressed 类型、本地 llama-server 地址和模型；客户端迁移不等于推理服务器/模型已部署，也不自动实现语义导航 |
| 点云建图导出 | `src/pointcloud_saver/launch/pointcloud_saver.launch.py`、`src/pointcloud_saver/scripts/pointcloud_saver_node.py` | 配置 `cloud_topic`、`target_frame`、保存目录、点数和体素大小；PCD 导出不是自动生成可导航栅格地图，离线处理参考根目录 `docs/` 与 `scripts/map_processing/` |
| 远程界面 | `scripts/remote_monitor.py`、`scripts/waypoint_goal_bridge.py`、控制台 | 校对 topic/frame/网络；rosbridge/Foxglove 为外部部署项；控制台路点默认保存在 `~/.d1_waypoints`，旧数据未自动迁移 |
| RTK 控制台扩展 | 控制台的可选 `rtk_nav_control` 导入 | 原工程当前没有该模块，基础控制台允许缺失；若使用 RTK，需单独补模块与定位系统，不能将入口存在视为 RTK 已移植 |

共享 SRU 核心仍位于 `../sru/src/`，NeuPAN 核心仍位于 `../NeuPAN/`；需要修改算法时在这些共享目录另行管理，不假称已在 ddt_ws 中复制独立核心。

## 四、哪些通常无需修改源码

- `nav_interfaces`：若沿用现有任务与规划接口，通常无需改消息定义。
- `ddt_msgs`：若 D1 底层协议不变，通常无需改 SDK 消息定义。
- A*、NeuPAN、任务状态机的主体算法：先调整配置和接口，只有遇到明确的 D1 能力限制时再改算法。
- `mock_odin_driver.py`：可保留作离线测试，不能用模拟输出替代真实驱动验收。

## 五、验收顺序

1. **静态/编译**：包发现、接口导入、launch 参数和配置检查。
2. **离线/模拟**：地图规划、目标转换、action/服务交接、停止与超时测试。
3. **底盘测试台**：协议、方向、限幅、断流、仲裁、急停和模式切换。
4. **受控低速场地**：真实 TF、扫描与定位、单目标、对齐，再到多路点和动态障碍。
5. **可选功能**：SRU、VLM、远程操作和 RTK 逐项验收，不默认全部启用。

已完成第 1 步及桥软件逻辑的离线回归；硬件控制、停止保护和完整导航仍需后续实机验收。
