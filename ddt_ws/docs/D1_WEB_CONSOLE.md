# D1 网页控制台

更新：2026-12-01。沿用根目录 `web_console/`，按机器人选择工作空间和底盘接口，不复制另一套网页。

## 1. 已适配的功能

| 原网页功能 | D1 接线/变化 |
| --- | --- |
| 地图、机器人位姿、点选航点 | `/map`、TF `map → base_link`、`/waypoint_manager/start_mission`；地图目录改为 `ddt_ws/src/map_planner/maps/` |
| 多航点/循环任务、暂停、继续、跳过、取消、返回起点、重置 | 复用 `mission_manager`、`nav_interfaces` 与路点桥接口 |
| 一键启动/停止导航、查看进度日志 | `scripts/ons2_d1.sh`、`scripts/ons2_d1_stop.sh`，独立 tmux 会话 `ons2_d1` |
| 无地图启动 | 地图下拉框提供 `empty`，使用已存在的空地图；仍是 NeuPAN，不是 SRU |
| 网页前后/横移/转向手控 | `geometry_msgs/Twist → /cmd_vel → user_command_node → 底盘控制器`；单输入模式，无需打开桥的 `/web_cmd_vel` 兼容入口 |
| 网页软件停止/解除 | `/<底盘 namespace>/user_command_node/enable`（SetBool）；关闭门控持续输出零速，解除清空旧指令，**不是硬件急停或硬件控制权** |
| 软件门控状态 | 订阅 `/<底盘 namespace>/user_command_node/motion_enabled`，未连接显示未知；不将服务响应当成硬件反馈 |
| rosbag 录制、话题预设、空间显示 | Humble + `ddt_ws/setup.bash`，目录默认 `~/d1_bag_recordings`；独立会话 `ons2_d1_bag`；替换 SW01 SDK 话题，加入 D1 消息/桥观测；ROS 2 action 隐藏话题用 `--include-hidden-topics` |
| 相机按需查看、卡死/安全告警 | 保留原实现，默认相机 `/odin1/image/compressed`、里程计 `/odin1/odometry` |
| 语音/对讲 | 保留原实现；仍需要机器音频设备权限、外部音频工具和浏览器 HTTPS/麦克风权限，未做 D1 音频设备验收 |

D1 网页当前只提供已接入的 **NeuPAN**。不选择 SW01 的 SRU 权重，不要求安装 ONNX Runtime。
原网页入口未指定机器人时仍默认 SW01，保留原服务用法；也可显式使用 `--robot sw01`。D1 专用脚本显式选择 `--robot d1`，不会影响原 Jazzy、`ros2_ws` 与 SW01 脚本。

## 2. 启动网页

先确认已编译 `ddt_ws`，存在 `ddt_ws/install/local_setup.bash`。运行网页与管理导航/录包还需要 `tmux`；导航需要 `nav2_map_server`、点云转扫描及工作空间包。

在仓库根目录：

```bash
# ROS_DOMAIN_ID 必须和实机底盘/传感器一致；默认 0，不猜测实机使用哪个 domain。
# D1_CHASSIS_NAMESPACE 必须等于实际底盘 namespace；此处 d1 只是示例。
export ROS_DOMAIN_ID=0
export D1_CHASSIS_NAMESPACE=d1
bash scripts/ons2_d1_web.sh --port 18090
```

浏览器访问 `http://<运行网页的主机IP>:18090`。默认也提供同端口 HTTPS；对讲的浏览器权限配置沿用原方案。
仅打开网页**不会启动导航、底盘桥、传感器或录包**。网页按钮可以产生运动指令，因此只在可信隔离局域网部署；当前没有新增认证，不要直接暴露到公网。

在 PC 上运行时，不要使用 PC 的序列号回退值猜实机接口，也可明确指定：

```bash
bash scripts/ons2_d1_web.sh --chassis-namespace <实际底盘namespace>
```

`--chassis-namespace` 会同时用于网页使能服务、状态话题、D1 录包预设和后续导航启动，避免两端使用不同 namespace。
未指定时优先用 `D1_CHASSIS_NAMESPACE`，其次机器人档案的 namespace，否则按原 D1 launch 的序列号规则派生；读取失败回退 `d1`。
跨机器还需确认 DDS 能互相发现；不会把 UDP 接收器添加到导航链路。

## 3. 网页启动导航的顺序

1. **先运行真实 Odin 驱动与 D1 底盘控制器**。当前 `ddt_ws/src/odin_ros_driver/` 没有驱动源码，所以默认复用外部驱动，不虚构一个可用驱动。
2. 若使用真实地图，将 `<name>.yaml` 与 `<name>.pgm` 放在 `ddt_ws/src/map_planner/maps/`。外部驱动必须已经在该地图正确定位，页面存在地图不等于定位成功；重定位 `.bin` 由驱动管理。
3. 选地图（或 `empty` 无地图模式）、NeuPAN、导航模式，点击“启动导航”。脚本启动地图服务器、导航 bringup（含 D1 桥）、任务管理、原子对齐、路点桥和健康监控。
4. D1 网页启动脚本默认给桥传 `require_enable=true`，**启动后锁定零速**；并不修改 `robots/d1/robot.yaml` 的 SW01 对齐默认值。先检查定位、扫描、底盘方向、硬件急停与控制权，再点击“解除软件停止 / 允许运动指令”，确认桥状态变成允许非零指令。
5. 点选航点并开始任务，或接管网页手控。暂停/停止导航依然沿用原网页逻辑；D1 软件停止锁定期间，不能用“继续”或“接管”隐式解锁。
6. “停止导航”先尝试关闭桥门控，再向 `ons2_d1` 自己的 panes 发送 SIGINT 并关闭会话；**不使用全局 pkill，不停止外部底盘/驱动，不停止独立录包**。关闭浏览器、退出网页或重启网页服务本身不等于停止导航。

实际链路只有：

```text
网页任务 → mission_manager → NeuPAN → /cmd_vel
网页手控（先暂停导航）           → /cmd_vel
                                        ↓
                                user_command_node
                                        ↓
                /<底盘 namespace>/command/user_command
                                        ↓
                                D1 底盘控制器
```

沿用原工程暂停任务后接管手控的方式，未引入新的速度 mux；仍需实机验证暂停、末端对齐、健康监控等来源不会与手控争抢。桥的软件门控不是人工优先仲裁器。

如需让会话代启动已经配置好的外部 Odin ROS 2 launch，在启动网页前设置：

```bash
export D1_ODIN_LAUNCH=/absolute/path/to/odin1_ros2.launch.py
```

此方式只启动指定文件，不自动改驱动时间戳、重定位模式或地图路径。不要同时启动第二个 Odin 驱动。
脚本的传感器/节点检查主要验证 ROS 图发现，不证明数据新鲜度、定位有效或底盘真正收到命令。

## 4. 可选后台服务

提供用户级 unit `scripts/systemd/d1-web-console.service`，不覆盖原 SW01 服务：

```bash
mkdir -p ~/.config/systemd/user ~/.config/ons2
cp scripts/systemd/d1-web-console.service ~/.config/systemd/user/
# 按本机路径、实机 domain 和 namespace 编辑，不直接照抄示例值。
cat > ~/.config/ons2/d1-web-console.env <<'EOF'
ONS2_REPO_ROOT=/home/robot/Odin-Nav-Stack2
ROS_DOMAIN_ID=0
D1_CHASSIS_NAMESPACE=d1
EOF
systemctl --user daemon-reload
systemctl --user enable --now d1-web-console.service
journalctl --user -u d1-web-console.service -f
```

以上是部署示例，本次没有安装或启用系统服务。要开机无登录常驻，需要另行配置用户服务生命周期和音频设备权限。

## 5. 离线验证与实机待验收

```bash
source ddt_ws/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=232 python3 -m pytest -q \
  web_console/tests \
  ddt_ws/src/ons2_bringup/test/test_robot_profile_bridge.py \
  ddt_ws/scripts/test_nav_control_chassis.py
bash -n scripts/ons2_d1{,_stop,_mapless,_web}.sh
ros2 launch ons2_bringup bringup.launch.py --show-args
```

2026-12-01 上述离线 Python 测试共 **110 项通过**。Bash/前端 JavaScript 语法、用户级 unit 静态校验、bringup `--show-args` 与 `git diff --check` 通过。

测试中的 ROS 外围是 loopback/domain 232 的假服务与私有话题，启停脚本测试使用假的 ros2/tmux；未启动真实桥、导航、传感器或 rosbag。HTTP→ROS 2 联调覆盖地图/TF、航点请求、三轴手控、门控状态与停止/解除。
相机真实图像、浏览器交互、真实录包、音频、整机导航与停止保护仍需逐项实机验收。桥崩溃/网络中断必须依赖底层独立 watchdog 和硬件急停，网页软件不能提供硬件停止保证。

## 实时二维栅格分块

「二维栅格预览」和「建图管理」使用同一分块实现，但各自独立采集。默认
`0.05 m/格`、`256×256 格/块`，即每块覆盖 `12.8 m × 12.8 m`。
所有块沿同一个建图坐标系对齐；点云命中格和射线经过格才会分配块，未观测区域不分配块。

- `--max-cells` 限制的是已分配块的总格数，不是地图外接矩形，也不是进程总内存；默认最多 61 块，核心数组约 15.25 MiB。达到块预算后，如果下一帧需要新块，将拒绝整帧，不会留下更新了一半的地图。配对采集仍会把该错误视为本次采集失败。
- 网页和 `/web_console/live_map` 最多显示 `1024×1024` 格。大图显示最近成功采样位置附近的窗口，窗口原点随之变化；该话题不是导航用的 `/map`。
- 保存仍导出完整外接矩形，未观测区填未知值，PGM 按条带写盘而不是在内存里展开全图。默认另设 6400 万格的外接矩形上限，防止极稀疏的图生成超大文件。加载已导出的图仍可能由导航软件将其整张读入内存。
- 这是同一次采集内的稀疏存储，不做多次会话配准，也暂不把旧块换出到磁盘。Web 启动参数只影响二维栅格预览，不会覆盖独立配对采集的默认参数。
