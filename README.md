# 本末科技 D1 机械人自主导航（ONS2）

本项目基于 Manifold Tech 的开源项目 [Odin Navigation Stack 2](https://github.com/ManifoldTechLtd/Odin-Nav-Stack2.git)，面向**本末科技 D1 机器人**适配。项目将 Odin 建图与定位、二维栅格全局规划、NeuPAN 局部避障接入D1底盘控制 ，设置航点并执行自主导航任务。

**[D1 实机使用手册](robots/d1/README.md)** · [建图与定位](ddt_ws/docs/D1_MAPPING_README.md) · [Web 控制台](ddt_ws/docs/D1_WEB_CONSOLE.md) · [底盘控制与安全门控](ddt_ws/docs/D1_BRIDGE.md)

> 本仓库的 D1 入口是 `ddt_ws` 和 `scripts/ons2_d1*.sh`。

![D1 自主导航演示](figures/web.gif)

![D1 自主导航演示](figures/d1.gif)

![D1 自主导航演示](figures/d1h.gif)


## D1 如何完成自主导航

| 环节 | 实现 | 作用 |
|---|---|---|
| 建图与定位 | Odin、`odin_ros_driver` | 提供位姿与点云；支持同场采集定位 BIN 和导航栅格 |
| 障碍感知 | 点云滤波、`sliding_map` | 维护局部障碍栅格，生成 `/scan_360` 合成扫描 |
| 任务与全局规划 | `mission_manager`、`map_planner` | 管理多航点任务，在二维栅格上规划和更新路线 |
| 局部规划 | `neupan_ros`、NeuPAN | 根据参考路径、位姿和实时障碍预测局部轨迹，输出 `/cmd_vel` |
| 底盘执行 | `d1_ros_control/user_command` | 对运动指令进行门控、限速和断流归零，连接 D1 底盘控制器 |

Web 支持实时查看地图、下发与取消任务、人工接管和录包。在原工程的基础上添加路径跟踪可视化、二维格栅地图修改插件以及pcd to pgm 插件。

## 快速开始

以下命令在 D1 主机的 Bash 终端执行。环境为 Ubuntu 22.04、ROS 2 Humble，需已安装 `colcon`、`tmux`、ROS 依赖及 [NeuPAN 依赖](NeuPAN/pyproject.toml)。已部署的机器可跳过编译。

### 1. 首次编译

在停止导航后，使用未加载其他 ROS 工作区的新终端。先解决 `rosdep check` 报告的缺失依赖，再串行构建以降低内存占用。

```bash
cd ~/Odin-Nav-Stack2/ddt_ws
source /opt/ros/humble/setup.bash

MAKEFLAGS="-j1" CMAKE_BUILD_PARALLEL_LEVEL=1 \
colcon build \
  --executor sequential \
  --event-handlers console_direct+ \
  --packages-select \
    atomic_move d1_bringup ddt_msgs map_planner mission_manager \
    nav_interfaces neupan_ros odin_ros_driver odin_vlm_terminal \
    ons2_bringup pointcloud_saver sliding_map sru_nav user_command
```

### 2.建图
#### 启动前

在实机 Odin 驱动实际使用的 `config/control_command.yaml` 中设置：

```yaml
custom_map_mode: 1    #建图模式 
```
#### 终端 1：Odin 驱动

加载实机 Odin 驱动的 ROS 环境后启动：

```bash
ros2 launch odin_ros_driver odin1_ros2.launch.py

```

#### 终端 2：点云保存节点

```bash
cd ~/Odin-Nav-Stack2
source ddt_ws/setup.bash
mkdir -p "$HOME/Odin-Nav-Stack2/customer_file"
ros2 launch pointcloud_saver pointcloud_saver.launch.py \
  save_dir:="$HOME/Odin-Nav-Stack2/customer_file"
```
#### 第一步：终端 3：开始记录
```bash
cd ~/Odin-Nav-Stack2
source ddt_ws/setup.bash
ros2 service call /pointcloud_saver/start_recording std_srvs/srv/Trigger '{}'
```
#### 停止点云积累

在刚才调用 start_recording 的终端执行：

```bash
ros2 service call /pointcloud_saver/stop_recording std_srvs/srv/Trigger '{}'
```
#### 第二步：保存 PCD

```bash
cd ~/Odin-Nav-Stack2
source ddt_ws/setup.bash
ros2 service call /pointcloud_saver/save_map pointcloud_saver/srv/SaveMap \
  "{filename: 'd1_site_new.pcd', voxel_size: 0.1, apply_statistical_filter: true}"
```
确认返回 `success: true`、点数大于 0，并核对 `saved_path`。按前面的 `save_dir`，文件应在：

```text
/home/robot/Odin-Nav-Stack2/customer_file/d1_site_new.pcd
```
#### 第三步：保存 Odin 的 BIN

原工程 ROS 2 保存 BIN 的命令如下。先检查实机服务类型：

```bash
ros2 service type /odin1/save_map
```

**如果返回 `odin_ros_driver/srv/SaveMap`，且接口请求字段为 `value`**，执行：

```bash
cd ~/Odin-Nav-Stack2
source ddt_ws/setup.bash
ros2 service call /odin1/save_map odin_ros_driver/srv/SaveMap '{value: 1}'
```
等待驱动确认保存完成，从响应或驱动日志找到**本次生成的 BIN 文件路径**，再复制、重命名：
在实机 Odin 驱动实际使用的 `config/control_command.yaml` 中设置：

```yaml
mapping_result_dest_dir: "/home/robot/odin_maps" # "": if not specified, save to default location of {ws}/src/odin_ros_driver/map/{driver_start_time}/
mapping_result_file_name: "" # "": if not specified, save to location above with default file name of map_{map_save_time}.bin

```
#### 第四步：
确认```/home/robot/odin_maps```和```/Odin-Nav-Stack2/customer_file``` 目录下有.pcd和.bin文件

1. 在**点云保存 launch 的终端**按 `Ctrl+C`。
2. 在**Odin 驱动 launch 的终端**按 `Ctrl+C`，正常结束本次建图。
3. 然后才按第 2 节把 Odin 改成 `custom_map_mode: 2`、设置本次 BIN 路径并重启。


### 启动导航

```bash
cd ~/Odin-Nav-Stack2
bash scripts/ons2_d1_web.sh
```
#### 第二个终端
注意：在**Odin 驱动 launch 的终端**按 `Ctrl+C`，正常结束本次建图。

```bash
cd ~/Odin-Nav-Stack2
source ddt_ws/setup.bash
ros2 launch odin_ros_driver odin1_ros2.launch.py
```
### 四轮足(d1)和双轮足(d1h)导航参数
#### 四轮足(d1)
```bash 
...
  ref_speed: 0.6
...

  length: 0.75
  width: 0.50
...
  sensor_mount:
    parent: odin1_base_link
    child: base_link
    x: -0.27 # [m] Translation along sensor +X (forward)
    y: 0.0 # [m] Translation along sensor +Y (left)
    z: 0.12 # [m] Translation along sensor +Z (up)
    yaw: 0.0 # [rad] Yaw rotation from parent to child around +Z
...


```

#### 双轮足（d1h）

```bash 
...
  ref_speed: 0.4
...

  length: 0.35
  width: 0.50
...
  sensor_mount:
    parent: odin1_base_link
    child: base_link
    x: -0.12 # [m] Translation along sensor +X (forward)
    y: 0.0 # [m] Translation along sensor +Y (left)
    z: 0.12 # [m] Translation along sensor +Z (up)
    yaw: 0.0 # [rad] Yaw rotation from parent to child around +Z
...
```




## 来源与许可

感谢 [Manifold Tech / Odin-Nav-Stack2](https://github.com/ManifoldTechLtd/Odin-Nav-Stack2) 及相关开源项目。仓库许可见 [LICENSE](LICENSE)，各组件的版权声明和许可请参见相应源码及随附文件。
