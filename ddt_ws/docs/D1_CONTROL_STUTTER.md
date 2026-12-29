# D1 导航顿挫：控制时序修复（2026-12-02）

## 实机证据与边界

- 在 `10.2.10.116` 最新导航启动日志中，284 条求解记录中位数约 191 ms，最大约 427 ms；仍有 TF 过期和成功处理扫描超时停车记录。最近任务的行驶阶段没有重复的桥看门狗超时告警，不能继续把所有顿挫归因于桥。
- D1 在全局 `/tf` 发布了大量与 NeuPAN 全局 `base_link` 无关的命名空间底盘和关节变换。Python TF 回调与控制循环竞争执行时间。
- 在同机、同一段真实扫描、同一 D1 策略的**影子对照实验**中，普通 TF/导航 TF 过滤的求解中位数为 75.3/41.2 ms，P95 为 131.8/70.0 ms；最后一帧速度结果一致。实验没有发布速度或发送目标，不能代替带目标的实机行驶验收。
- 当前扫描样本没有落入足迹的点；没有证据要求修改切片高度、碰撞距离、地图或 SW01 策略。

## 实现

1. `neupan_ros/tf_relay_node` 以 C++ 订阅原始 `/tf`，输出 `/neupan/tf`。从当前 NeuPAN wrapper YAML 读取 map/base/lidar 目标坐标系，结合动态、静态 TF 找出所有祖先链，保留任意中间坐标系而非硬编码 `imu`。
2. 只将 NeuPAN action 节点的动态 TF 订阅重映射至 `/neupan/tf`。其他节点和全局 `/tf` 不受影响；`/tf_static` 不重映射、不重复发布。
3. 变换内容与原时间戳原样复制；没有定时重发、伪造新鲜 TF 或补偿位姿。中继断流仍触发原 TF 过期停车。
4. NeuPAN 先发布通过现有安全与任务代际检查的有效速度，再生成初始路径、优化路径、参考路径、RViz 点和机器人 marker。无订阅者时跳过可视化；可视化异常只记录警告，不把有效控制结果错误变成停车。
5. `[perf]` 日志使用固定格式串进行 2 秒节流，避免每次变化的数值生成一个新节流键。控制 trace 增加 `scan_processed_age_sec`，区分扫描收到时间与成功处理时间。

**保持不变**：SW01 策略、D1 尺寸与 Odin 安装外参、点云切片 `[-0.3, 0.3] m`（相对 Odin 原点）、TF 新鲜度阈值、扫描处理超时 0.5 秒、碰撞保护、软件门控。本次不再放宽桥看门狗：本地 D1 档案为 1.0 秒，但更新前实机档案和包配置已被改为 2.0 秒；本次保留该实机修改，生效值实测为 2.0 秒，没有覆盖成旧的本地值。没有增加缓存速度的定时重发。

## 编译与离线回归

```bash
source ddt_ws/setup.bash
cd ddt_ws
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 colcon build --packages-select neupan_ros --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/neupan_ros --output-on-failure
```

C++ 检查祖先闭包、父链变更、无关分支、环与斜杠前缀；launch 测试检查自定义/相对配置和仅动态 TF 的接线；集成测试在 localhost-only、非机器人 domain 和专用测试话题上验证原时间戳、原 payload、过滤与无定时刷新。测试不会创建速度发布器或目标客户端。

```bash
source ddt_ws/setup.bash
export ROS_DOMAIN_ID=119 ROS_LOCALHOST_ONLY=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
unset CYCLONEDDS_URI
python3 -m pytest -q --disable-warnings \
  NeuPAN/example/sw01_bench/test_neupan_ros_safety_gates.py \
  NeuPAN/example/sw01_bench/test_neupan_ros_message_types.py \
  ddt_ws/src/ons2_bringup/test/test_d1_sw01_config_parity.py \
  ddt_ws/src/ons2_bringup/test/test_robot_profile_bridge.py
```

## 实机生效与验收

启动文件改动需要重启对应导航 launch；只重启旧 launch 的 action 子进程不会添加新 TF remap。

更新时先核对任务结束且速度为零，再锁定网页软件停止；受控重启 `ons2_d1:navigation`，不重启独立底盘/Odin、map_server 或任务窗口。保留软件停止，操作者确认场地及硬件状态后在网页明确解除，再发送正常目标。

检查 `/neupan_tf_relay` 存在、`/neupan_node` 订阅 `/neupan/tf`、定位/扫描新鲜。带目标复测查看 `/neupan/control_trace`：重点关联 `mode`、`solve_ms`、`loop_gap_ms`、`scan_processed_age_sec`、`output_v/w` 与桥输出；若仍有 `WAIT_TF`/`WAIT_SCAN`，继续定位真实传感器断流或定位延迟，不能屏蔽停车保护。

### 本次已完成的验证

- 本地完整选定回归 52 项通过；本地与实机 CTest 均 3/3 通过，包含 12 项 launch 场景及真实中继集成检查；实机 ROS 消息/控制安全回归 25 项通过。实机环境的 anyio pytest 插件与系统 pytest 不兼容，测试/配置阶段设置 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` 隔离无关插件，没有修改机器人运行环境或安装依赖。
- 已无备份同步并仅重启 `ons2_d1:navigation`。tmux 的 remain-on-exit 将旧 launch 留成 zombie，确认旧子进程均退出后才 respawn 原窗口；未强杀存活进程。地图与任务进程 PID 保持，外部 Odin 和底层控制器未重启。
- 生效确认：`/neupan_node` 订阅 `/neupan/tf` 和原 `/tf_static`；动态输出只有当前链上的 `map`/`imu`，约 20 条消息/秒。切片上下界实测仍为 -0.3/0.3。
- 10 秒**待机**观察：NeuPAN CPU 从更新前约 71.3% 降至约 14.1%；500 条 trace 均为 IDLE，循环间隔中位 20.0 ms、P95 23.06 ms；TF 年龄中位 0.190 秒、最大 0.316 秒，预热后可查，没有超过 1 秒的样本；收到 95 条扫描。新启动日志无上述 TF 超时/运行错误记录，系统健康检查正常。
- 待机时核心未激活路径，`scan_processed_age_sec` 为 null 是未进行扫描到世界坐标转换的状态，不把“收到扫描”当作“活动任务扫描处理验收”。
- 网页 `estop_locked=true`、桥 `chassis_enabled=false` 保留；旧任务显示 CANCELLED。没有发送新的目标或非零运动指令。操作者需确认现场后明确解除软件停止并重新下发目标，带目标行驶连续性仍待复测。
