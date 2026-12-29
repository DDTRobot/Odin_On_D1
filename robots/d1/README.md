# D1 机械狗导航使用说明

适用环境：Ubuntu 22.04、ROS 2 Humble、Odin、`ddt_ws`、NeuPAN。以下命令在 **D1 主机的 Bash 终端**执行，假设仓库在 `~/Odin-Nav-Stack2`。使用其他路径时请替换。不要加载 SW01 的 `ros2_ws` 或 Jazzy 环境。

- **已部署、有地图**：从第 1 节开始。网页已运行时，直接访问已有页面，不要重复启动。
- **第一次编译**：先看第 6 节。**没有现场地图**：启动网页后先看第 3 节。
- **需要马上停车**：有碰撞风险时使用现场硬件急停。网页「软件停止（锁定零速）」只控制软件指令桥，不是硬件急停。关闭浏览器不会取消任务。

**双轮足 D1H**：先按[型号选择说明](../../README.md#选择机器人型号)在启动终端设置 `export D1_VARIANT=d1h`。下文的 `robots/d1/` 参数文件路径相应换成 `robots/d1h/`，脚本名和 `ons2_d1` 会话名不变。四轮足使用 `export D1_VARIANT=d1`。

## 1. 检查设备，打开控制台

确认底盘已按厂家流程就绪，硬件急停可用，机器人周围无人、无台阶。先保持自动运动禁用。检查本机 ROS 环境：

```bash
cd ~/Odin-Nav-Stack2
source ddt_ws/setup.bash
printenv ROS_DOMAIN_ID RMW_IMPLEMENTATION CYCLONEDDS_URI
ros2 node list | grep controller_manager
ros2 topic list | grep -E '^/odin1/(odometry|cloud_slam)$'
tmux ls
```

当前现场曾使用 `ROS_DOMAIN_ID=42`、底盘命名空间 `d15039687`。它们是**示例，不是所有 D1 的默认值**。若发现不到底盘，先向设备配置核对 ROS 域和 DDS 设置；若节点为 `/d15039687/controller_manager`，命名空间填 `d15039687`，不带前导 `/`。新终端也要加载相同环境。首次使用没有 tmux 会话是正常的。

```bash
# 仅在与本机配置一致时使用以下示例
export ROS_DOMAIN_ID=42
export D1_CHASSIS_NAMESPACE=d15039687
```

导航脚本默认使用外部 Odin 驱动。若确认驱动未运行且已正确配置，在另一个加载相同环境的终端运行 `ros2 launch odin_ros_driver odin1_ros2.launch.py`。**同一设备只运行一个驱动**。用下面的命令确认有持续数据，而不只是存在话题；每条观察几秒后按 `Ctrl+C` 结束。

```bash
ros2 topic hz /odin1/odometry
ros2 topic hz /odin1/cloud_slam
```

在仓库根目录启动网页，保持此终端运行：

```bash
bash scripts/ons2_d1_web.sh --port 18090
```

浏览器打开 `http://<D1主机IP>:18090`。仅在可信隔离网络使用，实时地图默认还需要 WebSocket 端口 `18091`。打开网页不会启动导航或解锁底盘。

## 2. 从已有地图开始导航

1. **选地图**：在导航管理选择与现场一致的地图，使用 NeuPAN，初次可保留默认模式 `replan_periodic`。双地图包需等待 Odin 重定位成功；普通二维图必须先单独确认 Odin 已在对应坐标系定位。
2. **启动导航**：点击「启动导航」，等启动日志完成。确认软件门控仍锁定。若状态未知、位姿跳动、机身朝向与现场不符，先排障，不要解锁。
3. **检查路线**：在实时地图点「点选航点」，先选开阔处、视线内的近距离目标。不要把目标放在墙边、门槛或不可通行区域。检查航点顺序，确认没有遗留任务或其他速度指令来源。
4. **执行任务**：确认底盘控制权和现场安全后，点击「解除软件停止 / 允许运动指令」，再点「执行任务」。首次试跑由操作员在旁监护，随时准备停车。暂停后要继续原任务用「继续」，要换目标先取消旧任务。
5. **结束导航**：锁定零速，确认机身停稳，取消未完成任务，再点「停止导航」。外部底盘和独立启动的 Odin 驱动不会随导航关闭。若要关闭网页服务，在其前台终端按 `Ctrl+C`。

### 看懂实时地图

| 图层 | ROS 话题 | 现场怎么看 |
|---|---|---|
| 紫色：全局路线 | `/waypoint_mission/global_path_vis` | 任务总体走向和航点顺序 |
| 青色虚线：当前跟踪路径 | `/neupan_initial_path` | NeuPAN 当前参考段，重规划后可能改变 |
| 橙色：局部预测轨迹 | `/neupan_plan` | 近期预测运动，不是已经走过的轨迹；避障时可以偏离青线 |

### 不用网页启动导航时

在已加载第 1 节环境的**仓库根目录**执行。以下两种启动方式二选一，地图名换成现场已有名称，不带扩展名。命令行和网页共用 `ons2_d1` 会话，不要重复启动。

```bash
# 双地图包：校验配对并等待重定位
bash scripts/ons2_d1.sh --pair=d1_site_01
```

```bash
# 普通栅格：仅加载二维图，不负责 Odin 重定位
bash scripts/ons2_d1.sh --map=office_01
```

`tmux attach -t ons2_d1` 查看运行窗口，按 `Ctrl+B` 再按 `D` 退出查看，不会停止导航。日志默认在 `~/d1_logs/`。确认停稳、任务已取消后，用 `bash scripts/ons2_d1_stop.sh` 关闭该导航会话。脚本不是急停手段。

## 3. 建图、PCD 转图与另存

地图目录：`ddt_ws/src/map_planner/maps/`。现场地图可能不随仓库分发；即使选择 `empty` 也需要已有的 `empty.yaml` 和 `empty.pgm`。

| 需求 | 操作 | 结果 |
|---|---|---|
| 新场地建图并供下次定位 | 停稳并关闭导航与底盘指令桥，保留 Odin 驱动。在「实时地图 → 建图管理 → 开始建图」等到正在采集，用独立手柄走场。停稳后「保存地图」，输入新名称，如 `d1_site_01`，等到地图包已发布 | 同一次采集生成定位 BIN 和导航栅格，按双地图包使用 |
| 已有 PCD | 将 `.pcd` 放在**运行网页的主机**的 `~/maps/`，打开「PCD 转二维地图」，刷新、选源文件、填新名称，再点「生成二维地图」 | 10 cm/格的 PGM + YAML，不生成定位 BIN |
| 修改二维地图 | 「二维栅格地图编辑 → 加载地图」，编辑并核对真实墙体、门框和禁行区域，点「另存为」，输入新名称，如 `office_01_v2`，确认另存 | 保留原图；新二维图不自动成为配对地图 |

切换地图前先结束任务并停止导航。加载新图后重新核对定位、朝向和障碍物位置。不要靠擦掉真实障碍让规划器通行。双地图的固件要求、采集失败处理见[建图说明](../../ddt_ws/docs/D1_MAPPING_README.md)。

## 4. 调整自主前进速度和转弯

先停稳、取消任务并停止导航。**以实机文件为准**，不要用另一台机器的整份配置覆盖现场标定。以下命令只查看参数：

```bash
cd ~/Odin-Nav-Stack2
grep -nE '^[[:space:]]*(ref_speed|receding|step_time|max_speed|q_s|q_theta|p_w|p_dw|eta|d_min|d_max):' robots/d1/neupan/planner.yaml
grep -A5 '^curvature_speed:' robots/d1/neupan/config.yaml
```

| 想调整什么 | 文件与字段 | 调整方法 |
|---|---|---|
| 自主前进速度 | [planner.yaml](neupan/planner.yaml) 顶层 `ref_speed` | 单位 m/s。若原值为 `0.6`，可先单独试 `0.4`。这是期望速度，不是硬限速，也不是网页手控速度 |
| 直线正常、入弯外冲 | [config.yaml](neupan/config.yaml) 的 `curvature_speed` | 先检查青线是否合理，再单独测试曲率减速；对比入弯速度与出弯偏差 |
| 橙线左右摆 | `adjust.p_dw`、`adjust.p_w` | 前者约束预测内相邻角速度变化，后者抑制转向幅度。逐项小幅调整，过大会导致转向迟滞 |
| 位置或航向偏差 | `adjust.q_s`、`adjust.q_theta` | 分别控制位置和航向跟踪。先确认青线没有切墙，不能靠加权重强迫贴线 |
| 机身尺寸与底盘 | [robot.yaml](robot.yaml) 和 `planner.yaml` 的 `robot` | 依据实测轮廓核对两边尺寸、传感器外参和所用 DUNE 模型，不要缩小虚拟机身来挤过门框 |

改上述 NeuPAN YAML 通常无需编译，停止并重新启动导航后加载。每轮只改一项，记录原值，在同一路段从低速开始测试。先测开阔区，再测窄道；贴墙、迟滞或停车增多时恢复原值。不要降低碰撞停车阈值或关闭走廊保护来消除报警。

## 5. 不动、顿挫或路径异常时

先确保现场安全。以下为只读检查，在加载了相同 ROS 环境的另一终端运行：

```bash
ros2 topic echo "/${D1_CHASSIS_NAMESPACE}/user_command_node/motion_enabled" --once
ros2 run tf2_ros tf2_echo map base_link   # 观察后 Ctrl+C
timeout 8s ros2 topic hz /scan_360
timeout 8s ros2 topic echo /neupan/control_trace --field data
timeout 8s ros2 topic echo /cmd_vel
timeout 8s ros2 topic echo /odin1/odometry --field twist.twist
```

需要比较同一时刻的指令和反馈时，分终端同时观察，或用网页录包。`timeout` 到时自动结束，空闲时 `mode=IDLE` 不能代表运行性能。

| 现象 | 优先检查 |
|---|---|
| 网页启动成功但不动 | 核对底盘命名空间、软件门控、硬件控制权和任务状态。门控未知时不要强制放行 |
| `WAIT_SCAN` / `WAIT_TF` | 检查 Odin 数据、`/scan_360` 和 TF 是否持续更新，核对 ROS 域 |
| 报 `min distance` 或门口反复停走 | 对照实时扫描、机身四角和实际门宽，排查自身回波、残留障碍和定位偏差。报警不等于已进入脱困模式 |
| `MPC` 时走走停停 | 连续查看 `planner_ms`、`loop_gap_ms`、`output_v`、`output_w`，区分规划慢、指令归零和底盘不响应 |
| 紫线、青线都绕远 | 先检查地图、膨胀区域和航点；只有橙线偏离时再查局部避障和速度 |

更多说明：[底盘桥与门控](../../ddt_ws/docs/D1_BRIDGE.md) · [控制时序](../../ddt_ws/docs/D1_CONTROL_STUTTER.md) · [网页与录包](../../ddt_ws/docs/D1_WEB_CONSOLE.md)。

## 6. 首次编译或更新源码

保留完整仓库，不能只复制 `ddt_ws`。确保已安装 Humble、`colcon`、`tmux`、ROS 依赖及 [NeuPAN Python 依赖](../../NeuPAN/pyproject.toml)。停止导航后，在未加载其他工作区的新 Bash 终端串行编译，避免实机内存压力过大。

```bash
source /opt/ros/humble/setup.bash
cd ~/Odin-Nav-Stack2/ddt_ws
colcon list
rosdep check --from-paths src --ignore-src --rosdistro humble
```

先解决缺失依赖。若 `colcon list` 没有 `odin_ros_driver`，检查驱动源码和 ROS 2 包清单是否齐全；需要时使用驱动提供的 `src/odin_ros_driver/script/build_ros2.sh`。若已识别，无需重复单独构建。

```bash
MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 \
  colcon build --executor sequential --event-handlers console_direct+ \
  --cmake-args -DBUILD_TESTING=OFF
```

确认构建成功后再加载环境并检查启动参数：

```bash
source ~/Odin-Nav-Stack2/ddt_ws/setup.bash
ros2 launch ons2_bringup bringup.launch.py --show-args
cd ~/Odin-Nav-Stack2
bash scripts/ons2_d1.sh --help
```

`BUILD_TESTING=OFF` 用于仅部署运行节点，跳过包括离线路径回放在内的测试目标。`--show-args` 和 `--help` 不启动导航，也不代表实机已完成验收。回到第 1 节检查设备。
