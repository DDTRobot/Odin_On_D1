# D1 重新建图：简版

示例地图名统一使用 **`d1_site_new`**。建图前停稳机器人并关闭自动导航：

```bash
cd ~/Odin-Nav-Stack2
source ddt_ws/setup.bash
bash scripts/ons2_d1_stop.sh
```

> 下列 Odin 文件名、参数名按原工程驱动说明。实机若使用不同版本，以实际驱动为准；配置要改实机正在使用的文件，不要把修改源码目录误认为已更新实机运行的驱动。软件停止不是硬件急停。

## 推荐：同一次采集生成 Odin 双地图包（D1 / ROS 2 Humble）

上传的操作手册描述的是“建图 → 地图管理 → 定位导航”的产品流程，并未披露内部算法。在本项目中 Odin 固件负责 SLAM 和专用 BIN，主机用同次 `/odin1/cloud_slam` 与对应时间戳的 `odom ← imu` TF 累积导航用栅格，不解析 BIN，也不把栅格传给 Odin。

**一次部署**：在驱动主机编译本仓库的 `odin_ros_driver`（含新 `/odin1/get_map_state`），并使用该版本启动唯一的 Odin 驱动。CLI、驱动、地图目录须在同一主机/文件系统、同一 ROS domain。完整导航还要求 D1 workspace 已编译。若缺少 `mavros_msgs`，先安装 `ros-humble-mavros-msgs` 或通过 rosdep 补齐依赖。

```bash
source /opt/ros/humble/setup.bash
(cd ddt_ws && colcon build --packages-select odin_ros_driver)
source ddt_ws/setup.bash
# 若设备尚无驱动，再启动（不要开第二个）：
ros2 launch odin_ros_driver odin1_ros2.launch.py
```

使用支持运行时切换 SLAM 模式的固件；开启 `sendcloudslam`、`sendodom`、`send_odom_baselink_tf`，`mapping_result_dest_dir` 需可写、`mapping_result_file_name` 留空，由驱动生成新 BIN。`custom_map_mode` 是启动配置，不是这条流程的操作入口。

### 从现有 Web 控制台采集双地图

打开 Web 不会切换设备模式；已有地图可直接导航。要新建地图：**实时地图 → 建图管理 → 开始建图**。驱动就绪、导航栈和底盘指令桥已停止后，等待「正在采集」，用独立手柄走场。画布显示本次配对采集器低频输出的栅格，不要另外开启「二维栅格预览」。当前 Web 键盘手控需要底盘桥和任务暂停确认，不适用于此独立建图模式。

停稳后选择 **终止建图**（不保存，确认回 mode 0）或 **保存地图**（这时才输入名称，只允许 1–64 位英文字母、数字、下划线）。无效名或重名可重试，不丢弃采集。等「地图包已发布」后，才到导航管理选同名地图。刷新页面不结束采集；BIN 传输中不能终止或重复保存。

**命令行等价入口**（另一终端，机器人停稳、导航/底盘指令桥已停止）：

```bash
cd ~/Odin-Nav-Stack2
source ddt_ws/setup.bash
python3 scripts/odin_pair.py capture d1_site_new
```

1. CLI 调用 `/odin1/set_slam_mode(mode=1)`，等到新里程计后才采集。若已在 mode 1，会先离开旧建图会话再重新进入；不要拿它续建未保存的地图。
2. 看到“正在采集”再开始采集。工具不发运动指令。栅格使用 `imu` 高度切片（默认 −0.4～0.3 m），在本次 `odom` 坐标中累积，默认分辨率 0.10 m（10 cm/格）。回环优化后的 BIN 与在线栅格**不保证**完全重合。
3. 采集结束停稳，在原终端输入 **`save`** 回车。保持静止直到完成。CLI 冻结有效栅格，调用 `/odin1/save_map(value=1)`，等指定任务的 SDK 完成码及输出路径，再打包。结果在 `ddt_ws/src/map_planner/maps/pairs/d1_site_new/{odin.bin,grid.yaml,grid.pgm,manifest.json}`。同名不覆盖，临时目录不作为地图暴露。Ctrl-C 或超时不发布半包；不承诺回滚已经在设备上执行的命令，驱动原始 BIN 可能仍会落盘。

**导航**：机器人保持静止，另一次启动只指定包名。

```bash
bash scripts/ons2_d1.sh --pair=d1_site_new
```

亦可在 Web 导航栈的地图选择器中选 `d1_site_new（Odin 双地图）`。启动器验证三文件的 SHA-256 和 YAML 的图像引用 → `/odin1/set_reloc_map` 上传包内 BIN 并等实际完成 → `mode=2` → 等待本次 Odin 重定位数据及新里程计时间上的 `map ← imu` TF → 激活加载包内 YAML 的 map_server → 启动规划栈。旧 `--map=NAME` 是手工定位路径，不是 `--pair` 的替代。Web “二维栅格预览 / 保存 PGM/YAML”仍是独立二维工具。

**现场验收**：首次使用新场地/固件时，保持底盘软件门关闭；用 RViz 在 `map` 坐标系叠加 `/map`、实时点云、机器人位姿，在两个以上相距较远的已知位置检查墙面、朝向及距离。这样才能验证建图 `odom` 与 BIN 的地图基准，以及回环导致的偏差。未对齐不要使能，不要广播假单位 TF 掩盖问题。此流程不自动使能底盘，也不是运行中的失定位保护。请勿同时通过其他 ROS 客户端、驱动命令文件或第二个工作区操作设备。

**排错**：`rc=-2` 表示设备忙，不要连续重发；断线、模式/传输任务被替换、定位超时、哈希不符都会阻止双地图启动。若停在定位阶段，检查设备是否看见建图区域、`odom / imu / map` TF 和时间戳，再决定是否重试。旧驱动缺少 `/odin1/get_map_state` 时不会降级为猜测“最新 BIN”。

---

以下为原有独立二维和人工流程。

## 0. 网页实时 2D 建图（快速验证链路）

已有 Odin 驱动并正常发布 `/odin1/cloud_slam` 时，可先不启动完整导航栈，只用 Web 控制台验证：

```bash
cd ~/Odin-Nav-Stack2
bash scripts/ons2_d1_web.sh --port 18090
```

浏览器打开 `http://<机器人IP>:18090`，在“实时建图”卡片中点击“开始建图”。网页链路为：

```text
/odin1/cloud_slam (PointCloud2)
  → 变换到 odin1_base_link
  → 高度 -0.4 ~ 0.3 m、距离 0.05 ~ 30 m 过滤
  → 变换到 map、XY 投影、射线清除、log-odds 累积
  → 持久化 2D 栅格
  → 独立 WebSocket 推送 PNG
  → “静态地图 / 实时地图”切换显示
  → “保存 PGM/YAML”写入 ddt_ws/src/map_planner/maps/
```

默认参数来自 `robots/d1/robot.yaml`，也可在启动时覆盖，例如：

```bash
bash scripts/ons2_d1_web.sh \
  --port 18090 \
  --cloud-topic /odin1/cloud_slam \
  --height-frame odin1_base_link \
  --min-height -0.4 \
  --max-height 0.3 \
  --resolution 0.10
```



## 1. 启动哪两个 launch

### 终端 1：Odin 驱动

加载实机 Odin 驱动的 ROS 环境后启动：

```bash
ros2 launch odin_ros_driver odin1_ros2.launch.py
```

原工程对应文件是 `odin_ros_driver/launch_ROS2/odin1_ros2.launch.py`；D1 使用实机已有驱动的这个入口，若名称不同则用实机入口。

### 终端 2：点云保存节点

```bash
cd ~/Odin-Nav-Stack2
source ddt_ws/setup.bash
mkdir -p "$HOME/Odin-Nav-Stack2/customer_file"
ros2 launch pointcloud_saver pointcloud_saver.launch.py \
  save_dir:="$HOME/Odin-Nav-Stack2/customer_file"
```

对应文件：`ddt_ws/src/pointcloud_saver/launch/pointcloud_saver.launch.py`。



## 2. 改哪些参数

### 建图前

在实机 Odin 驱动实际使用的 `config/control_command.yaml` 中设置：

```yaml
custom_map_mode: 1    #建图模式 
```


### 建图后，准备导航

同一个配置文件改为：

```yaml
custom_map_mode: 2    # 原工程约定：重定位模式
relocalization_map_abs_path: "/home/robot/Odin-Nav-Stack2/customer_file/d1_site_new.bin"
```

路径中的用户名、仓库位置按实机修改。重启 Odin，确认成功重定位后再启动导航。

**点云保存 launch 不需要改模式参数，只通过 `save_dir` 指定保存目录。** 如果要保留更细的采集点云，可把该 launch 中 `online_voxel_size` 从默认 `0.10` 改为 `0.05`；不改则使用默认 10 cm 在线体素。

## 3. 地图怎么命名、怎么保存

本次地图统一叫 **`d1_site_new`**：

```text
Odin-Nav-Stack2/
├── customer_file/
│   ├── d1_site_new.bin    # Odin 保存的重定位地图
│   └── d1_site_new.pcd    # 点云保存节点输出
└── ddt_ws/src/map_planner/maps/
    ├── d1_site_new.pgm    # 从本次 PCD 转换的二维地图
    └── d1_site_new.yaml   # 与 PGM 配套
```

### 走动前：开始记录

另开终端执行，返回 `success: true` 后再手控走动：

```bash
cd ~/Odin-Nav-Stack2
source ddt_ws/setup.bash
ros2 service call /pointcloud_saver/start_recording std_srvs/srv/Trigger '{}'
```

**只启动 launch 不会自动开始记录点云，必须调用 start_recording。**

## 4. 走完后：结束建图并保存

顺序是：**机器人停稳 → 停止点云积累 → 保存 PCD → 保存 BIN → 确认文件 → 关闭两个 launch。不要先 Ctrl+C。**

### 第一步：停止点云积累

在刚才调用 start_recording 的终端执行：

```bash
ros2 service call /pointcloud_saver/stop_recording std_srvs/srv/Trigger '{}'
```

这只停止保存节点继续积累点云，**不会保存文件，也不会让 Odin 退出建图模式**。此时两个 launch 都保持运行。

### 第二步：保存 PCD

```bash
ros2 service call /pointcloud_saver/save_map pointcloud_saver/srv/SaveMap \
  "{filename: 'd1_site_new.pcd', voxel_size: 0.05, apply_statistical_filter: true}"
```

确认返回 `success: true`、点数大于 0，并核对 `saved_path`。按前面的 `save_dir`，文件应在：

```text
/home/robot/Odin-Nav-Stack2/customer_file/d1_site_new.pcd
```

### 第三步：保存 Odin 的 BIN

原工程 ROS 2 保存 BIN 的命令如下。先检查实机服务类型：

```bash
ros2 service type /odin1/save_map
```

**如果返回 `odin_ros_driver/srv/SaveMap`，且接口请求字段为 `value`**，执行：

```bash
ros2 interface show odin_ros_driver/srv/SaveMap
ros2 service call /odin1/save_map odin_ros_driver/srv/SaveMap '{value: 1}'
```

等待驱动确认保存完成，从响应或驱动日志找到**本次生成的 BIN 文件路径**，再复制、重命名：

```bash
# 将源路径替换为驱动本次实际生成的 BIN；不要复制旧地图。
cp -i /实际路径/本次生成的地图.bin \
  "$HOME/Odin-Nav-Stack2/customer_file/d1_site_new.bin"
```

若服务不存在、类型或字段不同，需要使用实机驱动提供的保存接口；当前仓库不能确认该外部版本的接口。**PCD 保存服务不会生成 BIN，不能只保存 PCD 就结束。**

### 第四步：确认保存，再关闭 launch

```bash
ls -lh "$HOME/Odin-Nav-Stack2/customer_file/d1_site_new.pcd" \
       "$HOME/Odin-Nav-Stack2/customer_file/d1_site_new.bin"
```

确认两份文件是本次采集、非空且驱动没有保存失败后：

1. 在**点云保存 launch 的终端**按 `Ctrl+C`。
2. 在**Odin 驱动 launch 的终端**按 `Ctrl+C`，正常结束本次建图。
3. 然后才按第 2 节把 Odin 改成 `custom_map_mode: 2`、设置本次 BIN 路径并重启。

**Ctrl+C 不是本文的保存操作，不要指望退出 launch 自动保存地图。**

## 5. 转成二维地图，再启动导航

用 `scripts/map_processing/pcd_to_pgm.py` 将本次 PCD 转为上述同名 PGM/YAML。转换时设置 `--lidar-height`、`--slice-below`、`--slice-above`，数值按本次点云的实际 Z 坐标选取，**不要直接照抄 0.545 m**。

文件名中的 `d1_site_new` 可以换成其他名字，但同一次地图保持统一，且 PCD/BIN 必须同源、坐标匹配；重新采集时换新名称，不覆盖旧图。YAML 的 `image` 应为 `d1_site_new.pgm`。

Odin 切回重定位模式、加载本次 BIN 并定位成功后，启动：

```bash
cd ~/Odin-Nav-Stack2
source ddt_ws/setup.bash
export D1_REQUIRE_ENABLE=true
bash scripts/ons2_d1.sh --map=d1_site_new
```

**`--map` 写地图名，不带扩展名；它只选择 PGM/YAML，不会自动让外部 Odin 加载 BIN。** 先静止检查地图与实时点云/定位是否重合，再由现场操作员做受控导航测试。

**双地图采集负载**：二维融合最高 2 Hz，优先融合有对应时刻 TF 的最新帧，不追赶历史积压；单帧耗时高时自动延长间隔。Web 预览仍最高约 1 Hz，不改变 Odin 驱动采样、10 cm 栅格或整图保存。低速走场，转角处检查覆盖；命令行采集日志每约 10 秒报告一次单帧融合耗时及采集器累计跳帧数（不含 DDS 丢帧）。
