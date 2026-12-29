# D1 底盘桥：对齐 SW01 的速度策略

更新：2026-12-01。用户确认 D1 与 SW01 运动能力一致；本次按三轴 vx/vy/wz 实现，**不修改 NeuPAN 策略、DUNE 权重、几何或传感器外参**。

## 相同的上层逻辑，不同的底层协议

```text
SW01: Twist → 三轴限幅 → 最新指令缓存 → 定频发送/超时归零 → ASTRALL SDK
D1:   Twist → 三轴限幅 → 最新指令缓存 → 定频发送/超时归零 → ddt_msgs/UserCommand
```

D1 代码位于 `src/d1_ros_control/user_command/`：

- `include/sdk_command/velocity_policy.hpp`：纯 C++ 速度限幅、超时/衰减、软件使能。
- `src/sdk_command_node.cpp`：ROS 参数、话题、定时器、软件门控服务、D1 消息编码。
- `src/main.cpp`：在 ROS context 失效前执行正常退出的零速发送。
- `launch/user_command.launch.py`：将档案/CLI 的字符串参数转换为节点声明的真实类型。

参考是 `../../ros2_ws/src/sw01_ros_control/src/sw01_bridge.cpp`。没有拷贝 ASTRALL SDK，也没有修改原 SW01 桥或 D1 接口消息定义。

## 默认参数

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `cmd_vel_topic` | `/cmd_vel` | 全局导航输入，`geometry_msgs/Twist` |
| `web_cmd_vel_topic` | 空字符串 | 默认关闭网页直接入口，保持与 SW01 一样的单输入 |
| `command_topic` | `command/user_command` | D1 输出；相对话题在节点命名空间下解析 |
| `max_linear_vel` | 1.0 | vx 和 vy **各自**限制在 ±1.0 m/s，不是合速度圆形限幅 |
| `max_angular_vel` | 1.0 | wz 限制在 ±1.0 rad/s |
| `cmd_vel_timeout` | 0.5 | 最后一次有效接收距今达到 0.5 s 后持续输出零速 |
| `cmd_vel_decay_window` | 0.0 | 默认不提前减速，与 SW01 一致；设置正值后在超时前线性衰减 |
| `control_rate` | 50.0 | wall timer 输出频率，不依赖上游消息频率 |
| `require_enable` | false | 与 SW01 档案一致，默认软件门控打开；设 true 后启动必须显式使能 |
| `body_height` | 0.2 | 保留原 D1 的 `pose.position.z` 字段 |
| `namespace`（仅 launch） | 序列号派生，读取失败回退 `d1` | 与原 D1 launch 一致，可显式覆盖 |

`robots/d1/robot.yaml` 已设置上述速度策略，`command_topic` 与包级默认值一致，使用相对话题 `command/user_command`，直接发布给同一命名空间下的底盘控制器。`ons2_bringup` 按 common → native → ros2 合并配置，launch 会实际传给节点。`pub_freq` 原本没有被旧桥使用，现已移除，用 `control_rate` 明确控制频率。

安全参数仅启动时可设，节点将它们声明为只读，避免运行时参数显示已修改而控制逻辑未改变。限速必须有限且在 (0, 1]，频率必须在 [25, 250] Hz，超时必须有限且 > 0，衰减窗口须在 [0, timeout]；错误配置直接拒绝启动，不静默忽略。

每个 NaN/Inf 速度分量归零，其余分量按限速正常处理，与 SW01 策略一致。watchdog 使用 `steady_clock`，即使 `use_sim_time=true` 且 `/clock` 停止，断流也会归零。归零发生于超时后的下一次控制 tick（50 Hz 正常调度约增加 0–20 ms）；非实时系统卡顿不保证该上界。

## 直连 D1 底盘

当前导航链路不经过 `network_cmd_node`，也不需要 UDP 接收器：

```text
NeuPAN /cmd_vel (geometry_msgs/Twist)
    → user_command_node（速度限幅、定频发送、超时归零、消息转换）
    → /<底盘命名空间>/command/user_command (ddt_msgs/UserCommand)
    → D1 底盘控制器
```

档案与包级默认配置均为 `command_topic: command/user_command`。
桥的 namespace 必须与底盘控制器一致；例如实际底盘 namespace 为 `d1` 时，
输出为 `/d1/command/user_command`。如果确认底盘使用 `d15041423`，
则桥也使用该 namespace，输出为 `/d15041423/command/user_command`。
此前接收器日志中的 namespace 不能单独证明底盘订阅话题。

launch 默认从本机序列号派生 namespace，读取失败回退 `d1`。桥运行在 PC 上时，
应按实机底盘接口显式设置 `bridge.native.namespace`，不能假设 PC 的默认值匹配实机。
也可将 `command_topic` 设置为已经核实的绝对底盘话题，但默认保留相对话题。

只读检查实际接口（底盘控制器运行时执行，无须启动接收器）：

```bash
ros2 topic list -t
# 将 d1 替换为已确认的底盘 namespace；检查订阅节点、消息类型与 QoS。
ros2 topic info /d1/command/user_command --verbose
```

档案通过 `ons2_bringup` 加载时生效，无须重新编译 C++。
单独启动桥只读取包配置及 launch 参数，不读取机器人档案。
若桥与底盘分处两台机器，还需确认 ROS_DOMAIN_ID 和 DDS 发现配置一致。
不要让其他命令来源同时向底盘话题发布，避免互相覆盖。

## 软件门控与观测

默认 `/d1` 命名空间时：

- 服务 `/d1/user_command_node/enable`：`std_srvs/SetBool`。
- 状态 `/d1/user_command_node/motion_enabled`：`std_msgs/Bool`，transient-local；仅表示本桥的软件门控。
- 观测 `/d1/user_command_node/cmd_sent`：`geometry_msgs/TwistStamped`；本桥发布的速度，不是底盘测量值或执行确认。
- 桥输出：档案与包级配置一致，默认 `/d1` 命名空间下为 `/d1/command/user_command`；其他 namespace 下相应变化。类型 `ddt_msgs/UserCommand`，reliable、volatile、depth=1。

`enable=false` 立即发布零速并锁住后续非零输入；即使 `require_enable=false`，人工解除使能也有效。
`enable=true`（包括重复调用）清空历史缓存，只执行之后处理的新输入，不恢复停机前指令。启动尚未收指令时持续发送零速。

消息保持 `header.frame_id="cmd"`、`pose.position.z=body_height`、空 `fsm_mode`，只填 `twist.linear.x/y` 和 `twist.angular.z`。不会自动站立、切换运动模式或发送未经核实的 FSM 字符串。

## 网页兼容入口

为了与 SW01 的单输入方式一致，默认不订阅 `/web_cmd_vel`。如确需原 D1 行为，显式设置 `web_cmd_vel_topic: /web_cmd_vel`。

打开后两个入口共享一个缓存，**最新到达的指令覆盖此前指令**，使用相同限幅/超时/使能规则；没有网页优先权，也不会在某来源超时后自动回退到旧导航指令。它只是兼容入口，不是人工接管仲裁器。需要网页优先、独占控制权或任务停止联动时，应在上游部署/验证速度 mux，桥只订阅其单一输出。

## 不可照搬的 SW01 部分

当前提供的 D1 桥接口没有 SW01 的 SDK 链路、控制权、系统故障及 MOVE 模式反馈。因此本桥**不实现或伪造** `request_control_authority`、`require_move_mode`、`blocking_error_mask` 和 SDK 心跳；使能成功仅打开软件门控，不保证底盘处于可执行模式或遥控器已释放。

正常退出零速属于尽力发送，不保证接收或执行。桥崩溃、SIGKILL、线程卡死、网络中断时，软件 timer 无法保护底盘；底层必须有独立指令超时保护，并保留可靠的硬件急停/遥控接管。实机应先核对命名空间、QoS、速度单位/方向、FSM 和高度字段，再测试台验证停止行为。

## 安全的离线验证

```bash
source ~/Odin-Nav-Stack2/ddt_ws/setup.bash
cd ~/Odin-Nav-Stack2/ddt_ws
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --packages-select user_command \
  --executor sequential --cmake-args -DBUILD_TESTING=ON
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=232 \
  colcon test --packages-select user_command \
  --executor sequential --ctest-args --output-on-failure
colcon test-result --test-result-base build/user_command/test_results --verbose
python3 -m pytest -q src/ons2_bringup/test/test_robot_profile_bridge.py \
  scripts/test_nav_control_chassis.py
ros2 launch user_command user_command.launch.py --show-args
```

测试使用独立 ROS context、domain 232 和带 PID 的私有命名空间，输入/输出是测试话题，不连接或控制真实 D1。`--show-args` 不启动节点。硬件闭环和整机导航仍未验收。
