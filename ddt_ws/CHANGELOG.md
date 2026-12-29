# ddt_ws 变更日志

记录 D1 导航适配工作空间的文件变更、验证结果和待处理问题。

## 工作空间信息

- 机器人型号：D1。
- 目标环境：Ubuntu 22.04、ROS2 Humble。
- 工作空间：`Odin-Nav-Stack2/ddt_ws/`。
- 原则：已完成的变更与尚未实施的建议分开记录；编译通过不等于实机验证通过。

## 维护规则

- 按日期倒序记录；同一天的后续工作可追加到该日期下。
- 每项变更注明涉及的文件或功能包，以及验证结果。
- 测试注明是静态检查、编译、离线验证还是实机验证。
- 待办仅在实际完成并验证后勾选，不能将评审建议记为已实现。

## 2026-12-01

### 原网页适配 D1 / Humble

- 根目录 `web_console/runtime.py` 增加机器人运行配置，D1 选择 `ddt_ws`、Humble、D1 namespace 和独立导航/录包会话；保留显式 SW01 入口。
- 更新网页 hub、stack、recorder、ROS 2 adapter 与前端：地图目录、启停脚本、录包环境和预设不再硬编码 SW01；D1 默认仅提供 NeuPAN，不引入 ONNX 依赖。
- 网页软件停止/解除连接 D1 桥的 SetBool 门控与 transient-local 状态话题；服务失败不报告停止成功或解锁，停止锁定期间不允许用继续/接管隐式解除。
- 新增 `scripts/ons2_d1{,_stop,_mapless,_web}.sh`：默认复用外部 Odin，按依赖启动地图/导航/任务/对齐/路点/监控；桥初始锁定零速。停止仅关闭 D1 自己的 tmux panes，不全局清理进程，不影响外部底盘/驱动或独立录包。
- `ons2_bringup` 增加可选 D1 namespace 与启动门控覆盖参数；不修改机器人档案、NeuPAN 策略、DUNE 权重、几何或外参。
- 新增用户级 `scripts/systemd/d1-web-console.service` 示例与 `docs/D1_WEB_CONSOLE.md`；未安装/启用服务，未做音频、真实录包、整机导航或硬件停止验收。
- 保留原网页 CLI 的 SW01 默认值，D1 专用脚本显式选择 D1；门控断连清空手控缓存，退出手控后继续服务失败如实报告。
- 离线验证：网页测试、bringup 桥接与控制台回归共 **110 项通过**，含 loopback/domain 232 的假 ROS 2 外围 HTTP 联调；脚本启停测试使用假的 ros2/tmux，未启动真实导航、桥、驱动或录包。Bash/前端 JavaScript 语法、用户级 systemd unit 静态校验、bringup `--show-args` 和 `git diff --check` 通过。

### 修正 D1 导航指令链路：桥直接对接底盘

- 根据用户澄清，当前导航链路为 `NeuPAN /cmd_vel → user_command_node → /<底盘命名空间>/command/user_command → D1 底盘控制器`，与 `network_cmd_node` 无关。
- 撤销此前针对接收器的错误档案覆盖：`robots/d1/robot.yaml` 恢复相对输出 `command/user_command`，与包配置、launch 和 C++ 默认值一致；保留序列号派生 namespace，不硬编码实机 namespace。
- 修正 `docs/D1_BRIDGE.md`、`docs/D1_ADAPTATION.md` 与档案/launch 回归测试，验证输出随桥 namespace 解析，并明确 bridge namespace 必须匹配实际底盘接口。
- 未修改底盘桥 C++、接收器、NeuPAN/DUNE、几何或传感器外参；未启动实机桥或导航。
- 验证：`ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=232` 下档案/launch 与控制台 Python 回归 14 项通过；`git diff --check` 通过。仅离线验证，未发送实机运动指令。

## 2026-11-30

### D1 档案对接实机接收器（错误假设，已于 2026-12-01 撤销）

以下仅保留历史记录，不代表当前导航链路。

- `robots/d1/robot.yaml` 的 `bridge.native.command_topic` 改为 `/command/user_command`，匹配本地接收器源码的全局输入；接收器继续发布带序列号命名空间的底盘话题。
- 保留 `user_command` 包级相对话题默认值和序列号命名空间，不修改实机接收器或 NeuPAN/DUNE。
- 增加档案绝对话题在不同桥 namespace 下的解析回归测试，更新桥说明和适配清单。
- 隔离离线 Python 回归：14 项通过；未启动实机桥或发送运动指令，跨机 DDS 与实机安装版本仍需核对。

### D1 底盘桥按 SW01 对齐

- 用户确认 D1 与 SW01 运动能力一致；保留 vx/vy/wz，按各轴 ±1.0 的 SW01 运动边界限幅。
- 修改 `src/d1_ros_control/user_command/`：从即时转发改为 50 Hz 定频输出，steady-clock 0.5 s 断流归零，NaN/Inf 分量归零，可选线性衰减及软件使能门控。
- 新增 `~/enable`、`~/motion_enabled` 和 `~/cmd_sent`；使能清空旧指令，解除使能立即输出零速，正常退出在 ROS context 失效前尽力发送零速。
- 保留 D1 `UserCommand`、空 FSM、默认高度 0.2 和序列号派生命名空间；没有移植 ASTRALL SDK，没有伪造硬件控制权、故障或运动模式反馈。
- launch/config 及 `robots/d1/robot.yaml` 现在实际接入限速、超时、频率和话题参数；原本无效的 `pub_freq` 改为 `control_rate`。
- 默认关闭网页直通输入，与 SW01 单输入方式一致；可显式打开旧的最新到达覆盖模式，独占/人工优先仲裁仍需上游 mux。
- 新增两组 C++ 测试，更新真实档案与 launch 接线测试及桥说明 `docs/D1_BRIDGE.md`。
- 未修改用户的 NeuPAN 策略、DUNE 权重、几何或外参；未修改原 `ros2_ws` 或原 D1 桥来源目录。

### 验证（离线，无实机控制）

- ROS2 Humble `user_command` 编译通过；仅保留已有头文件安装目录提示，不影响编译。
- C++：10 项纯策略测试 + 7 项隔离 ROS 节点测试通过。7 项节点测试重复 12 轮通过。
- `colcon test-result`：38 tests，0 errors，0 failures，0 skipped（含行为与 lint；cppcheck 显式使用 googletest 配置并允许当前 2.7 版本运行）。
- 档案/launch 与控制台 Python 回归：13 项通过。
- 已安装 launch 的隔离进程验证通过：CLI 数值类型转换、私有话题三轴限幅、超时停车、SIGINT 退出前最终零速。
- `ros2 launch user_command user_command.launch.py --show-args` 通过；没有启动真实底盘、传感器或完整导航。
- 硬件控制权、FSM/高度语义、底层独立 watchdog、硬件急停和整机导航仍待实机验收。

## 2026-11-27

### 新增

- 创建 `ddt_ws/src/`，作为 D1 的 ROS2 工作空间源码目录。
- 新增 `.gitignore`，忽略工作空间内的 `build/`、`install/`、`log/`。
- 新增 `src/.gitkeep`，保留空源码目录。
- 从 `/home/luo/odin_ws/src/d1_ros_control/` 完整拷贝底盘桥到 `src/d1_ros_control/`，保留原目录不动。
  - `d1_bringup`：启动入口与辅助库。
  - `ddt_msgs`：D1 控制与状态接口定义。
  - `user_command`：将速度指令转换为 D1 的 `UserCommand` 消息。
- 新增本文件 `CHANGELOG.md`。

### 验证

- 空工作空间执行 `colcon build --symlink-install` 成功，生成 `install/setup.bash`。
- 拷贝完成时使用 `diff -qr` 校验，源目录与目标目录内容一致。
- `colcon list --base-paths src` 成功识别上述三个 ROS2 功能包。
- 在 ROS2 Humble 环境下完成三个功能包的编译验证：
  ```bash
  source /opt/ros/humble/setup.bash
  cd ~/Odin-Nav-Stack2/ddt_ws
  colcon build --symlink-install --executor sequential \
    --packages-up-to user_command --cmake-args -DBUILD_TESTING=OFF
  ```
  - 结果：3 个功能包编译成功。
  - `d1_bringup` 和 `user_command` 出现头文件安装目录提示，未导致编译失败。
  - 本次关闭 `BUILD_TESTING`，未执行功能包测试套件。
- 使用 `--show-args` 检查 `user_command.launch.py` 与 `sdk_launch.py`，两者均未声明 launch 参数。
- 离线检查话题解析：在 `/d1` 命名空间下，输出为 `/d1/command/user_command`；输入 `/cmd_vel` 和 `/web_cmd_vel` 保持全局话题。
- 上述验证未启动底盘控制节点，未发送运动指令，未执行实机测试。

### 全功能迁移（本次已完成）

- 从 `ros2_ws/src/` 拷贝 10 个功能包：`nav_interfaces`、`sliding_map`、`map_planner`、`neupan_ros`、`ons2_bringup`、`mission_manager`、`atomic_move`、`pointcloud_saver`、`sru_nav`、`odin_vlm_terminal`。
- 按用户要求**不迁移旧底盘控制包 `sw01_ros_control`**；只保留已有 D1 控制桥。当前共 13 个 ROS2 包。
- 完整拷贝原 `ros2_ws/scripts/` 的 8 个辅助脚本，保留路点桥、监控、模拟输入、控制台及 SRU 启动/速度门控功能。
- 保留空的 `src/odin_ros_driver/` 目录；原子模块未初始化，没有可运行驱动源码可拷贝。
- 不迁移 `.vscode/` 编辑器缓存及原工作空间构建产物；原 README 仅归档到 `docs/ROS2_WS_ORIGINAL.md`。
- 新增 `README.md`、`setup.bash`、`docs/D1_ADAPTATION.md`、`docs/MIGRATION_DIFF.md` 和来源文件 SHA256 清单。
- 保留根目录 `NeuPAN/`、`sru/src/`、`scripts/lib/robot_profile.py` 共享依赖；SRU 相对符号链接保持不变，不重复复制模型/算法核心。
- 原 `ros2_ws/`、原 D1 桥来源和用户 DUNE 训练文件未修改。

### 迁移兼容改动（副本内已实施）

- `atomic_move/src/atomic_move_node.cpp` 三处服务与 `mission_manager/src/mission_manager_node.cpp` 一处客户端，将 `ServicesQoS()` 转为 `.get_rmw_qos_profile()`，适配 Humble API，保持服务 QoS 语义。
- `scripts/start_sru_ros2.sh` 切换 Humble 和 `ddt_ws`，加载新环境脚本；保留外部 SRU 工作空间覆盖能力。
- `scripts/test_nav_control_ros2.py` 自举环境切换 Humble/ddt_ws，正确识别 isolated install 包前缀，路点默认目录改为 `~/.d1_waypoints`（未自动移动旧数据）。
- 控制台不再默认访问旧底盘使能服务；D1 服务需通过 `D1_CHASSIS_ENABLE_SERVICE` 显式配置。未配置时不创建空服务客户端，使能入口明确报不可用；**没有为 D1 桥新增使能服务或实现安全保护**。
- 更新 `scripts/test_nav_control_chassis.py` 的假服务测试，并增加“无 D1 服务时不尝试使能”的回归测试。
- `ons2_bringup` 的桥配置测试改为当前 D1 桥，扫描链路测试加载当前副本和临时模板档案，不依赖旧控制包；测试档案不是 D1 实测档案。
- 补全 `ons2_bringup/package.xml` 的默认链路运行依赖；补全 `pointcloud_saver/package.xml` 的 `std_msgs`、`sensor_msgs_py` 依赖。
- 更新 NeuPAN 的工作空间报错提示、VLM 的 Humble 安装提示、SRU 编译目录、健康监控旧平台提示和滤波配置校验提示；未更改滤波器算法或默认话题约束。

### 全功能迁移验证（已完成）

- `colcon list --base-paths src` 识别 13 个 ROS2 包，无旧控制包。
- Humble 下顺序/j2 编译，`BUILD_TESTING=OFF`：**13 个包成功**；最终副本再增量编译一次也为 13 个成功。
- 校验 13 个包的安装路径全部指向 `ddt_ws/install/`；共享档案助手、SRU 路径和 NeuPAN 上游路径正常。
- 导入 `nav_interfaces` 的导航 action/规划服务、`atomic_move` 服务、`pointcloud_saver/SaveMap` 和 `ddt_msgs/UserCommand` 成功。
- 对导航、任务、原子运动、建图导出、SRU、VLM 和 D1 桥共 **10 个 launch** 执行 `--show-args`，均可加载，未启动节点。
- 离线回归：三组点云滤波单元测试与 bringup/档案测试合计 **59 项通过**；无 D1 使能服务保护测试 **1 项通过**，同文件另 5 项 ROS 节点测试未运行。合计 **60 项通过**，不代表完整测试套件通过。
- 检查 46 个 Python 文件语法和两个 Bash 文件语法；环境脚本在 `set -u` 下能恢复调用方设置。
- Python 模块可发现性检查：NeuPAN 主要依赖可发现，`onnxruntime` 不可发现；未验证求解器、模型推理或视觉 ABI。
- `diff -qr` 确认已有 D1 桥仍与 `/home/luo/odin_ws/src/d1_ros_control/` 一致。
- 本次日志：`log/full_migration_2026-11-27/`（按工作空间规则忽略，不纳入版本管理）。
- 本次没有启动真实底盘控制节点、发送运动指令或执行 D1 实机测试。

### 底盘桥评审与待办（尚未实施）

现有桥具备基本消息转换能力，评审阶段未修改其源码。

- [ ] **断流保护**：增加指令超时检查和主动零速度输出；确认 D1 底层控制器的超时停车机制。
- [ ] **指令校验**：按 D1 能力增加速度限幅和非有限值检查。
- [ ] **控制仲裁**：明确 `/cmd_vel` 与 `/web_cmd_vel` 的控制权、优先级和急停策略，避免同时控制。
- [ ] **参数接入**：打通平台档案、launch 参数与节点参数；现有 `pub_freq: 160.0` 未被节点逻辑使用。
- [ ] **命名空间配置**：支持显式配置，并核对输出话题与 D1 底层订阅接口一致。
- [ ] **协议确认**：确认固定 `pose.position.z = 0.2`、空 `fsm_mode` 的含义，以及当前运动模式是否支持 `linear.y`。

### 当前范围与限制

- 已迁移原 `ros2_ws/` 的现有功能包与脚本（不含旧控制包）；源码迁移/编译不等于 D1 全功能运行通过。
- Odin 驱动目录为空；SRU ONNX 模型和 `onnxruntime` 缺失；VLM 推理服务、现场地图/定位与其他外部组件仍需准备。
- `ddt_ws` 仍依赖原仓库共享目录，不是独立分发包。
- 尚未创建实测 D1 平台档案（可放 `config/d1/` 或根目录 `robots/d1/`）和 D1 导航启动、停止编排。
- 尚未完成现场地图、传感器 TF、底层控制接口和完整导航链路的实机联调。
