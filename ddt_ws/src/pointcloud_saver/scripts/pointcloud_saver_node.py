#!/usr/bin/env python3
# Copyright 2026 Manifold Tech Ltd.(www.manifoldtech.com.co)
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#   http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# ROS 2 节点：通过 TF 把各帧点云变换到统一坐标系，累积成地图，再保存为 PCD 文件。
"""Accumulate TF-transformed point clouds into a map and save as PCD (ROS 2)."""

import os  # 用于处理路径、检查目录是否存在和创建目录。
import struct  # 用于按字节打包/解包 XYZ 和 RGB 字段。
import threading  # 用于创建线程锁，保护体素字典。
from datetime import datetime  # 用于用当前日期和时间生成默认文件名。

import numpy as np  # 用于存储点云数组、做矩阵运算和批量降采样。
import rclpy  # ROS 2 的 Python 接口，用于初始化、运行和关闭节点。
import tf2_ros  # 用于监听并查询 TF 坐标变换。
from rclpy.duration import Duration  # 用于指定查询 TF 的最长等待时间。
from rclpy.node import Node  # 导入 ROS 2 节点基类。
from rclpy.time import Time  # 用于指定查询 TF 的时间点；零值表示取最新可用变换。
from sensor_msgs.msg import PointCloud2  # 导入 ROS 2 点云消息类型。
from sensor_msgs_py import point_cloud2 as pc2  # 导入读写 PointCloud2 的辅助函数，简写为 pc2。
from std_msgs.msg import Header  # 导入消息头类型，用于填入时间戳和坐标系。
from std_srvs.srv import Trigger  # 导入通用触发服务：请求不带参数，响应包含成功标志和说明。

from pointcloud_saver.srv import SaveMap  # 导入本包定义的保存地图服务；请求可指定文件名和滤波选项。


class PointCloudSaver(Node):  # 定义节点类，管理点云订阅、录制状态、地图发布和保存服务。
    def __init__(self):  # 构造节点时，声明参数并准备数据容器和 ROS 接口。
        super().__init__("pointcloud_saver_node")  # 初始化父类，并把 ROS 节点命名为 pointcloud_saver_node。

        # 声明并读取输入点云话题，默认订阅 /odin1/cloud_slam。
        self.cloud_topic = self.declare_parameter("cloud_topic", "/odin1/cloud_slam").value
        # 声明并读取地图统一使用的坐标系，默认 map。
        self.target_frame = self.declare_parameter("target_frame", "map").value
        # 读取保存目录，默认把 ~/maps 展开为用户主目录下的 maps。
        self.save_dir = self.declare_parameter("save_dir", os.path.expanduser("~/maps")).value
        # 读取累积数量阈值：逐点模式统计点数，体素模式统计体素数。
        self.max_points = self.declare_parameter("max_points", 10000000).value
        # 读取是否定时发布累积地图，默认开启。
        self.auto_publish = self.declare_parameter("auto_publish", True).value
        # 读取在线体素边长（米）；大于 0 才在录制时合并同一体素的点。
        self.online_voxel_size = self.declare_parameter("online_voxel_size", 0.0).value
        self.save_rgb = self.declare_parameter("save_rgb", True).value  # 读取是否累积并保存 RGB 颜色，默认开启。
        # 读取统计滤波允许处理的最大点数，避免在大地图上耗时过长。
        self.max_stat_points = self.declare_parameter("max_stat_points", 200000).value
        # 读取 PCD 是否采用二进制格式；关闭后写为 ASCII 文本。
        self.pcd_binary = self.declare_parameter("pcd_binary", True).value

        self.is_recording = False  # 启动时不录制，收到开始录制服务请求后才累积点云。
        # Storage: online voxel dict (key=(vx,vy,vz) -> [sum_x,sum_y,sum_z,(sum_r,sum_g,sum_b,)count])
        # or raw numpy arrays when online_voxel_size <= 0.
        self.voxel_map = (  # 体素是三维网格中的一个小立方体；字典以格子索引为键，保存坐标、可选颜色的总和及点数。
            # 正边长启用字典模式；None 表示改用逐点数组模式。
            {} if self.online_voxel_size and self.online_voxel_size > 0 else None
        )
        # 只在体素模式下创建互斥锁，用于保护对字典的访问。
        self.map_lock = threading.Lock() if self.voxel_map is not None else None
        self.points_xyz = (  # 为逐点存储准备 XYZ 数组变量。
            # 按字典的真假值判断；此时即使启用了体素模式，空字典也会让这里创建空数组，后续体素模式不使用它。
            np.empty((0, 3), dtype=np.float32) if not self.voxel_map else None
        )
        self.points_rgb = (  # 为逐点存储准备 RGB 数组变量，行序与 XYZ 对应。
            np.empty((0, 3), dtype=np.uint8)  # 创建 0 行、3 列的无符号字节数组，每列对应一个颜色通道。
            # 字典为空且启用颜色时创建；如上，这也包括刚初始化的体素模式。
            if (not self.voxel_map and self.save_rgb)
            else None  # 其他情况下不创建颜色数组。
        )
        self.frame_count = 0  # 初始化已处理帧数，供进度日志和状态统计使用。

        self.tf_buffer = tf2_ros.Buffer()  # 创建 TF 缓存，用来查询坐标系之间的变换。
        # 创建监听器，将收到的 TF 变换写入缓存。
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        if not os.path.exists(self.save_dir):  # 检查地图保存目录是否已经存在。
            os.makedirs(self.save_dir)  # 递归创建保存目录以及缺失的父目录。
            self.get_logger().info(f"Created save directory: {self.save_dir}")  # 记录新建目录的实际路径。

        from rclpy.qos import qos_profile_sensor_data  # 导入适合传感器数据流的 QoS 配置，订阅点云时使用。

        self.cloud_sub = self.create_subscription(  # 创建点云订阅并保存订阅对象。
            # 指定消息类型、话题、收包回调以及传感器 QoS 配置。
            PointCloud2, self.cloud_topic, self.cloud_callback, qos_profile_sensor_data
        )

        if self.auto_publish:  # 只在启用自动发布时创建发布器和定时器。
            self.accumulated_pub = self.create_publisher(  # 创建发布累积点云的发布器。
                PointCloud2, "/accumulated_map", 1  # 输出到 /accumulated_map，队列深度为 1。
            )
            # 每 2 秒尝试发布一次当前累积点云，供可视化使用。
            self.pub_timer = self.create_timer(2.0, self.publish_accumulated_cloud)

        self.start_srv = self.create_service(  # 注册开始录制服务。
            # 使用 Trigger 类型；~/ 表示服务名位于当前节点的私有命名空间。
            Trigger, "~/start_recording", self.start_recording_callback
        )
        self.stop_srv = self.create_service(  # 注册停止录制服务。
            # 收到停止请求时调用回调；只暂停累积，不会自动保存或清空。
            Trigger, "~/stop_recording", self.stop_recording_callback
        )
        # 注册保存地图服务，使用带保存选项的自定义 SaveMap 类型。
        self.save_srv = self.create_service(SaveMap, "~/save_map", self.save_map_callback)
        self.clear_srv = self.create_service(  # 注册清空地图服务。
            Trigger, "~/clear_map", self.clear_map_callback  # 使用 Trigger 类型，收到请求时清除内存中的累积数据。
        )

        lg = self.get_logger()  # 获取节点日志器，下面用简写 lg 输出启动信息。
        lg.info("=" * 60)  # 打印启动日志分隔线。
        lg.info("Point cloud saver node started")  # 提示点云保存节点已启动。
        lg.info(f"Subscribed topic: {self.cloud_topic}")  # 显示实际订阅的点云话题。
        lg.info(f"Target frame: {self.target_frame}")  # 显示累积地图所用的坐标系。
        lg.info(f"Save directory: {self.save_dir}")  # 显示地图文件的保存目录。
        lg.info(  # 记录在线体素降采样配置。
            # 通过字典是否为 None 判断启停，同时显示体素边长。
            f"Online voxel downsampling: {'enabled' if self.voxel_map is not None else 'disabled'} (voxel={self.online_voxel_size}m)"
        )
        lg.info(f"Save RGB: {'yes' if self.save_rgb else 'no'}")  # 显示是否保存 RGB 颜色。
        lg.info(f"Statistical filter point limit: {self.max_stat_points}")  # 显示统计滤波的点数上限。
        lg.info(f"PCD binary format: {'yes' if self.pcd_binary else 'no'}")  # 显示是否以二进制方式写 PCD。
        lg.info("=" * 60)  # 用分隔线把参数和服务列表隔开。
        lg.info("Services:")  # 打印服务列表的标题。
        lg.info("  - ~/start_recording : Start recording point cloud")  # 列出开始录制服务。
        lg.info("  - ~/stop_recording  : Stop recording point cloud")  # 列出停止录制服务。
        lg.info("  - ~/save_map        : Save accumulated map as PCD")  # 列出保存地图服务。
        lg.info("  - ~/clear_map       : Clear accumulated point cloud")  # 列出清空地图服务。
        lg.info("=" * 60)  # 打印服务列表尾部的分隔线。

    def _extract_rgb(self, rgb_value):  # 从 PointCloud2 打包的 rgb 字段中解析三个颜色通道。
        """Unpack PointCloud2 rgb field (float32 or uint32) into (r, g, b)."""
        # 有些点云把 RGB 位模式装在 float32 字段里；先识别浮点输入。
        if isinstance(rgb_value, (float, np.floating)):
            # 按 float32 写成字节，再按无符号整数读回，保留原始位模式，不直接做数值转换。
            rgb_int = struct.unpack("I", struct.pack("f", float(rgb_value)))[0]
        else:  # 非浮点输入直接作为整数处理。
            rgb_int = int(rgb_value)  # 转为 Python 整数，方便后续移位和掩码运算。
        # 右移再与 0xFF 按位与，依次取出第 16–23、8–15、0–7 位作为 R、G、B。
        return (rgb_int >> 16) & 0xFF, (rgb_int >> 8) & 0xFF, rgb_int & 0xFF

    def cloud_callback(self, msg):  # 每收到一帧点云消息，ROS 就调用这里。
        if not self.is_recording:  # 如果尚未开始录制，或已经停止录制，忽略这帧消息。
            return  # 直接返回，不查询 TF，也不改变地图数据。

        try:  # 捕获处理这帧时出现的异常，避免它从回调中抛出。
            if self.voxel_map is not None:  # 在线体素模式下，地图大小用已经占用的体素数表示。
                if self.map_lock is not None:  # 判断体素字典是否配置了锁。
                    with self.map_lock:  # 取锁后读取字典，退出 with 时自动释放锁。
                        current_points = len(self.voxel_map)  # 同一体素即使累积了多个点，也只算一个条目。
                else:  # 无锁分支直接访问字典。
                    current_points = len(self.voxel_map)  # 获取当前体素数。
            else:  # 未启用在线体素时，用逐点数组统计已记录的点。
                current_points = int(self.points_xyz.shape[0])  # XYZ 数组每行一个点，第一维长度就是点数。
            if current_points >= self.max_points:  # 在处理整帧之前检查阈值；一整帧可能让累积数量超过它。
                if self.frame_count % 100 == 0:  # 仅在已处理帧数是 100 的倍数时打印警告；被跳过的帧不增加计数。
                    # 提示已经达到点数或体素数阈值。
                    self.get_logger().warn(f"Reached max point limit {self.max_points}, stopping accumulation")
                return  # 跳过当前帧，不把 is_recording 设为 False。

            try:  # 单独处理 TF 查询失败的情况，避免用错误的坐标变换累积点云。
                transform = self.tf_buffer.lookup_transform(  # 查询从输入点云坐标系到目标地图坐标系的变换。
                    self.target_frame,  # 第一个参数是目标坐标系，例如 map。
                    msg.header.frame_id,  # 第二个参数是源坐标系，取自这帧点云的消息头。
                    Time(),  # 零时间表示取最新可用 TF，而不是按点云的时间戳查询。
                    timeout=Duration(seconds=1.0),  # 最多等待 1 秒让所需变换可用。
                )
            except Exception as e:  # 捕获查不到变换或查询超时等异常。
                if self.frame_count % 50 == 0:  # 只在已处理帧数是 50 的倍数时尝试告警；查询失败不会增加该帧数。
                    self.get_logger().warn(f"TF lookup failed: {e}")  # 把 TF 失败的具体原因写入警告日志。
                return  # 没有可用变换就丢弃这一帧。

            tx = transform.transform.translation.x  # 取平移向量在目标坐标系下的 X 分量。
            ty = transform.transform.translation.y  # 取平移向量的 Y 分量。
            tz = transform.transform.translation.z  # 取平移向量的 Z 分量。
            qx = transform.transform.rotation.x  # 读取旋转四元数的 X 分量。
            qy = transform.transform.rotation.y  # 读取旋转四元数的 Y 分量。
            qz = transform.transform.rotation.z  # 读取旋转四元数的 Z 分量。
            qw = transform.transform.rotation.w  # 读取旋转四元数的 W（实部）分量。

            # 把四元数转成 3×3 旋转矩阵；同一帧的所有点共用它。
            R = self.quaternion_to_rotation_matrix(qx, qy, qz, qw)

            points_np = pc2.read_points(msg, skip_nans=True)  # 把消息读成带命名字段的点数组，请求跳过 NaN。
            # 读取字段名称列表；没有命名字段时用空元组代替。
            field_names = points_np.dtype.names if points_np.dtype.names else ()
            # 只有启用了颜色且消息带 rgb 字段，才从消息里解出颜色。
            has_rgb_field = self.save_rgb and ("rgb" in field_names)
            new_xyz = []  # 暂存本帧地图坐标，供不做在线体素合并的路径使用。
            new_rgb = []  # 暂存本帧颜色，与 new_xyz 的点一一对应。
            for point in points_np:  # 遍历这帧中的点。
                # 按字段名读取 x、y、z 并转换成 Python 浮点数。
                x, y, z = float(point["x"]), float(point["y"]), float(point["z"])

                point_local = np.array([x, y, z])  # 把单点的三个坐标拼成源坐标系下的向量。
                # 先旋转再平移：地图坐标 = R × 源坐标 + [tx, ty, tz]。
                point_map = R @ point_local + np.array([tx, ty, tz])

                if self.save_rgb:  # 只有启用颜色时才计算 r、g、b。
                    if has_rgb_field:  # 检查当前消息是否带可读取的 rgb 字段。
                        r, g, b = self._extract_rgb(point["rgb"])  # 从打包字段中解出三个颜色分量。
                    else:  # 处理消息中没有 rgb 字段的情况。
                        r = g = b = 255  # 没有颜色就用白色代替，仍保持每个点都有对应的 RGB。

                # 启用在线体素时，把变换后的点归入目标坐标系中的三维网格。
                if self.voxel_map is not None and self.online_voxel_size > 0:
                    # X 坐标除以边长并向下取整得到格子编号；负值也向更小整数取整。
                    vx = int(np.floor(point_map[0] / self.online_voxel_size))
                    # 按同样的规则计算 Y 方向的格子编号。
                    vy = int(np.floor(point_map[1] / self.online_voxel_size))
                    vz = int(np.floor(point_map[2] / self.online_voxel_size))  # 计算 Z 方向的格子编号。
                    key = (vx, vy, vz)  # 用三个方向的编号组成唯一的体素字典键。
                    if self.map_lock is not None:  # 优先执行加锁的字典更新路径。
                        with self.map_lock:  # 在锁内查找或更新体素，避免并发时打断这组操作。
                            if key not in self.voxel_map:  # 判断当前点是否首次落入该体素。
                                if self.save_rgb:  # 如果要保留颜色，就初始化包含坐标和颜色的累计记录。
                                    self.voxel_map[key] = [  # 有色布局为 [Σx, Σy, Σz, Σr, Σg, Σb, 点数]。
                                        float(point_map[0]),  # 用第一个点的 X 初始化 X 坐标总和。
                                        float(point_map[1]),  # 用第一个点的 Y 初始化 Y 坐标总和。
                                        float(point_map[2]),  # 用第一个点的 Z 初始化 Z 坐标总和。
                                        float(r),  # 初始化红色通道总和。
                                        float(g),  # 初始化绿色通道总和。
                                        float(b),  # 初始化蓝色通道总和。
                                        1.0,  # 体素初始只包含当前这一个点。
                                    ]
                                else:  # 不保留颜色时，使用更短的累计布局。
                                    self.voxel_map[key] = [  # 无色布局为 [Σx, Σy, Σz, 点数]。
                                        float(point_map[0]),  # 初始化 X 坐标总和。
                                        float(point_map[1]),  # 初始化 Y 坐标总和。
                                        float(point_map[2]),  # 初始化 Z 坐标总和。
                                        1.0,  # 初始化该体素的点数为 1。
                                    ]
                            else:  # 体素已经存在，直接更新累计值，不单独存下当前点。
                                acc = self.voxel_map[key]  # acc 引用字典中的原列表，修改它就会更新体素记录。
                                acc[0] += float(point_map[0])  # 把当前点的 X 加到 X 坐标总和。
                                acc[1] += float(point_map[1])  # 把当前点的 Y 加到 Y 坐标总和。
                                acc[2] += float(point_map[2])  # 把当前点的 Z 加到 Z 坐标总和。
                                if self.save_rgb:  # 只有有色记录才累加颜色通道。
                                    acc[3] += float(r)  # 增加红色通道总和。
                                    acc[4] += float(g)  # 增加绿色通道总和。
                                    acc[5] += float(b)  # 增加蓝色通道总和。
                                    acc[6] += 1.0  # 有色布局最后一项在索引 6，把点数加 1。
                                else:  # 无色布局不累计颜色，只更新点数。
                                    acc[3] += 1.0  # 无色布局最后一项在索引 3，把点数加 1。
                    else:  # 如果没有锁，执行下方相同的体素累加逻辑，但不进入临界区。
                        if key not in self.voxel_map:  # 判断无锁路径下的体素是否首次出现。
                            if self.save_rgb:  # 启用颜色时初始化有色体素记录。
                                self.voxel_map[key] = [  # 创建包含 XYZ、RGB 总和与点数的七项列表。
                                    float(point_map[0]),  # 初始化 X 坐标总和。
                                    float(point_map[1]),  # 初始化 Y 坐标总和。
                                    float(point_map[2]),  # 初始化 Z 坐标总和。
                                    float(r),  # 初始化红色通道总和。
                                    float(g),  # 初始化绿色通道总和。
                                    float(b),  # 初始化蓝色通道总和。
                                    1.0,  # 把已有点数初始化为 1。
                                ]
                            else:  # 未启用颜色时初始化无色体素记录。
                                self.voxel_map[key] = [  # 创建只包含 XYZ 总和与点数的四项列表。
                                    float(point_map[0]),  # 初始化 X 坐标总和。
                                    float(point_map[1]),  # 初始化 Y 坐标总和。
                                    float(point_map[2]),  # 初始化 Z 坐标总和。
                                    1.0,  # 把已有点数初始化为 1。
                                ]
                        else:  # 无锁路径中遇到已有体素时，更新其累计值。
                            acc = self.voxel_map[key]  # 取得累计列表的引用。
                            acc[0] += float(point_map[0])  # 累加当前点的 X 坐标。
                            acc[1] += float(point_map[1])  # 累加当前点的 Y 坐标。
                            acc[2] += float(point_map[2])  # 累加当前点的 Z 坐标。
                            if self.save_rgb:  # 有色布局还需要逐通道累加颜色。
                                acc[3] += float(r)  # 累加红色通道。
                                acc[4] += float(g)  # 累加绿色通道。
                                acc[5] += float(b)  # 累加蓝色通道。
                                acc[6] += 1.0  # 把有色布局中的点数加 1。
                            else:  # 无色布局只剩点数要更新。
                                acc[3] += 1.0  # 把无色布局中的点数加 1。
                else:  # 不做在线体素合并时，暂存变换后的每个点。
                    # 将地图坐标系下的 XYZ 加进本帧坐标列表。
                    new_xyz.append([point_map[0], point_map[1], point_map[2]])
                    if self.save_rgb:  # 判断是否还要存下这个点的颜色。
                        new_rgb.append([r, g, b])  # 把 RGB 追加到与 XYZ 同序的颜色列表。

            if self.voxel_map is None:  # 逐点模式需要在帧处理完后统一合并数组；体素模式已在循环中完成更新。
                if new_xyz:  # 本帧至少有一个点时，才做数组拼接。
                    # 转为 N×3 的 float32 数组，其中 N 是本帧有效点数。
                    new_xyz_np = np.array(new_xyz, dtype=np.float32)
                    self.points_xyz = np.concatenate(  # 将本帧坐标合到之前累积的坐标数组。
                        [self.points_xyz, new_xyz_np], axis=0  # 沿第 0 维（行）拼接，保持每行是一个 XYZ 点。
                    )
                    if self.save_rgb:  # 保存 RGB 时，用同样的行序更新颜色数组。
                        # 转成 N×3 的 uint8 数组，对应 0–255 的通道值。
                        new_rgb_np = np.array(new_rgb, dtype=np.uint8)
                        self.points_rgb = np.concatenate(  # 将本帧颜色合到之前累积的颜色数组。
                            [self.points_rgb, new_rgb_np], axis=0  # 按行拼接，使颜色和坐标的行数一致。
                        )
            self.frame_count += 1  # 这帧走完处理流程后把帧计数加 1，即使它没有有效点。

            if self.frame_count % 10 == 0:  # 每处理 10 帧记录一次当前累积进度。
                if self.voxel_map is not None:  # 在线体素模式报告占用体素数，即可生成的代表点数。
                    self.get_logger().info(  # 输出体素模式的进度记录。
                        # 同时显示体素代表点数和已处理帧数。
                        f"Accumulated {len(self.voxel_map)} voxel centroids from {self.frame_count} frames"
                    )
                else:  # 逐点模式则报告实际保留的点数。
                    self.get_logger().info(  # 输出逐点模式的进度记录。
                        # 直接用 XYZ 数组的行数表示累计点数。
                        f"Accumulated {self.points_xyz.shape[0]} points from {self.frame_count} frames"
                    )

        except Exception as e:  # 捕获上述处理流程中未被单独处理的异常。
            self.get_logger().error(f"Error processing point cloud: {e}")  # 打印本帧处理失败的原因。

    # 按四元数公式计算旋转矩阵，输入顺序是 x、y、z、w，假设四元数已经归一化。
    def quaternion_to_rotation_matrix(self, qx, qy, qz, qw):
        R = np.array(  # 把下面三行系数组装为 NumPy 矩阵。
            [
                [  # 第一行用于从源向量计算旋转后的 X 坐标。
                    1 - 2 * (qy**2 + qz**2),  # R[0, 0]：源 X 对新 X 的系数。
                    2 * (qx * qy - qz * qw),  # R[0, 1]：源 Y 对新 X 的系数。
                    2 * (qx * qz + qy * qw),  # R[0, 2]：源 Z 对新 X 的系数。
                ],
                [  # 第二行用于计算旋转后的 Y 坐标。
                    2 * (qx * qy + qz * qw),  # R[1, 0]：源 X 对新 Y 的系数。
                    1 - 2 * (qx**2 + qz**2),  # R[1, 1]：源 Y 对新 Y 的系数。
                    2 * (qy * qz - qx * qw),  # R[1, 2]：源 Z 对新 Y 的系数。
                ],
                [  # 第三行用于计算旋转后的 Z 坐标。
                    2 * (qx * qz - qy * qw),  # R[2, 0]：源 X 对新 Z 的系数。
                    2 * (qy * qz + qx * qw),  # R[2, 1]：源 Y 对新 Z 的系数。
                    1 - 2 * (qx**2 + qy**2),  # R[2, 2]：源 Z 对新 Z 的系数。
                ],
            ]
        )
        return R  # 返回 3×3 旋转矩阵；平移另外计算。

    def publish_accumulated_cloud(self):  # 定时把当前内存地图发布为只含 XYZ 的点云，供预览。
        if self.voxel_map is not None:  # 在线体素模式下，先从累计值计算每个体素的平均坐标。
            if self.map_lock is not None:  # 检查是否有保护体素字典的锁。
                with self.map_lock:  # 持锁遍历字典，取出当前各体素的记录。
                    # 复制的是外层列表，列表元素仍引用原来的累计记录，并非深拷贝。
                    values_snapshot = list(self.voxel_map.values())
            else:  # 没有锁时直接读取字典中的记录。
                values_snapshot = list(self.voxel_map.values())  # 同样只创建外层列表。
            if len(values_snapshot) == 0:  # 没有占用的体素就无需发布。
                return  # 直接结束本次定时回调。
            centroids = np.zeros((len(values_snapshot), 3), dtype=np.float32)  # 为每个体素预留一行 XYZ 坐标。
            idx = 0  # 从输出数组的第 0 行开始写入。
            for v in values_snapshot:  # 遍历所有体素的累计记录。
                if self.save_rgb:  # 有色和无色记录的点数索引不同，但发布时都只取 XYZ。
                    count = max(1.0, v[6])  # 有色记录的第 7 项是点数；用至少 1 作除数以避免除零。
                    centroids[idx, 0] = v[0] / count  # X 总和除以点数，得到体素内点的平均 X。
                    centroids[idx, 1] = v[1] / count  # 计算平均 Y。
                    centroids[idx, 2] = v[2] / count  # 计算平均 Z。
                else:  # 处理不含颜色的累计记录。
                    count = max(1.0, v[3])  # 无色记录的第 4 项是点数，也对除数做保护。
                    centroids[idx, 0] = v[0] / count  # 计算平均 X。
                    centroids[idx, 1] = v[1] / count  # 计算平均 Y。
                    centroids[idx, 2] = v[2] / count  # 计算平均 Z。
                idx += 1  # 下一个体素写到输出数组的下一行。
            points_to_publish = centroids  # 预览点云用体素内点的质心，不是格子几何中心。
        else:  # 逐点模式直接使用已经累积的坐标数组。
            # 未初始化数组或数组无点时没有内容可发布。
            if self.points_xyz is None or self.points_xyz.shape[0] == 0:
                return  # 直接结束本次回调。
            points_to_publish = self.points_xyz  # 待发布数据引用当前 XYZ 数组，不改动原地图。

        try:  # 捕获预览消息构造或发布失败等异常。
            if points_to_publish.shape[0] > 100000:  # 点数超过 10 万时尝试按固定步长抽样。
                # 用整数除法计算步长，至少为 1；因此不是严格的 10 万点上限。
                step = max(1, points_to_publish.shape[0] // 100000)
                # 每 step 个点取一个，只改变本次预览数据，不影响保存结果。
                points_to_publish = points_to_publish[::step]

            header = Header()  # 创建 ROS 点云消息头。
            header.stamp = self.get_clock().now().to_msg()  # 使用发布时的 ROS 时钟，不沿用某帧输入的时间戳。
            header.frame_id = self.target_frame  # 标记坐标都已变换到目标坐标系。

            points_xyz = [  # 构造点云消息所需的 XYZ 三元组列表。
                # 把每个点的三个坐标转换为 Python 浮点值。
                (float(p[0]), float(p[1]), float(p[2])) for p in points_to_publish
            ]
            # 创建只含 float32 XYZ 字段的 PointCloud2，即使已累积 RGB 也是如此。
            cloud_msg = pc2.create_cloud_xyz32(header, points_xyz)

            self.accumulated_pub.publish(cloud_msg)  # 将点云发到 /accumulated_map。

        except Exception as e:  # 接住预览消息构造或发送阶段抛出的异常。
            self.get_logger().error(f"Error publishing accumulated point cloud: {e}")  # 输出发布失败的具体原因。

    def voxel_filter(self, points, voxel_size):  # 逐点、用字典实现的体素滤波版本；本文件的保存回调实际调用快速版。
        # 记录这次滤波使用的体素边长（米）。
        self.get_logger().info(f"Applying voxel filter, voxel_size: {voxel_size}m")

        if len(points) == 0:  # 输入为空时无法分组，直接返回。
            return points  # 保留原来的空输入。

        voxel_dict = {}  # 建立局部字典，存放每个体素的坐标、可选颜色总和及点数。
        has_rgb = len(points[0]) >= 6  # 以第一个点的列数判断是否包含 XYZ 以外的 RGB。

        for point in points:  # 逐点归到对应体素。
            x = point[0]  # 取当前点的 X 坐标。
            y = point[1]  # 取当前点的 Y 坐标。
            z = point[2]  # 取当前点的 Z 坐标。

            vx = int(x / voxel_size)  # 此版本用 int 向零截断；负坐标的分格规则不同于使用 floor 的快速版。
            vy = int(y / voxel_size)  # 同样计算 Y 方向的体素编号。
            vz = int(z / voxel_size)  # 同样计算 Z 方向的体素编号。
            voxel_key = (vx, vy, vz)  # 合并三个编号得到体素字典键。

            if voxel_key not in voxel_dict:  # 首次遇到某个体素时要建一条累计记录。
                if has_rgb:  # 根据是否有颜色选择记录布局。
                    # 新建 XYZ、RGB 六个和以及一个点数，全部从 0 开始。
                    voxel_dict[voxel_key] = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0]
                else:  # 仅有位置时不用给颜色分配位置。
                    voxel_dict[voxel_key] = [0.0, 0.0, 0.0, 0]  # 新建 XYZ 三个和以及一个点数，全部从 0 开始。
            acc = voxel_dict[voxel_key]  # 获取当前体素的可修改累计列表。
            acc[0] += float(x)  # 累加 X 坐标。
            acc[1] += float(y)  # 累加 Y 坐标。
            acc[2] += float(z)  # 累加 Z 坐标。
            if has_rgb:  # 有颜色时继续累加 RGB 和点数。
                acc[3] += float(point[3])  # 累加点的红色通道。
                acc[4] += float(point[4])  # 累加点的绿色通道。
                acc[5] += float(point[5])  # 累加点的蓝色通道。
                acc[6] += 1  # 有色布局把索引 6 的点数加 1。
            else:  # 无色布局不处理颜色。
                acc[3] += 1  # 无色布局把索引 3 的点数加 1。

        filtered_points = []  # 准备输出列表，每个体素只保留一个代表点。
        if has_rgb:  # 有色体素同时计算平均坐标和平均颜色。
            for acc in voxel_dict.values():  # 遍历每个有色体素的累计记录。
                count = max(1, acc[6])  # 取点数作为均值的除数，并保护除零。
                avg_x = acc[0] / count  # 计算平均 X 坐标。
                avg_y = acc[1] / count  # 计算平均 Y 坐标。
                avg_z = acc[2] / count  # 计算平均 Z 坐标。
                avg_r = int(acc[3] / count)  # 计算平均红色，截去小数部分转为整数。
                avg_g = int(acc[4] / count)  # 计算平均绿色并转成整数。
                avg_b = int(acc[5] / count)  # 计算平均蓝色并转成整数。
                # 将平均坐标与平均颜色作为一个六元组加入输出。
                filtered_points.append((avg_x, avg_y, avg_z, avg_r, avg_g, avg_b))
        else:  # 不含颜色时只计算平均坐标。
            for acc in voxel_dict.values():  # 遍历每个无色体素的累计记录。
                count = max(1, acc[3])  # 取无色布局的点数，并确保除数至少为 1。
                avg_x = acc[0] / count  # 计算平均 X 坐标。
                avg_y = acc[1] / count  # 计算平均 Y 坐标。
                avg_z = acc[2] / count  # 计算平均 Z 坐标。
                filtered_points.append((avg_x, avg_y, avg_z))  # 把三个平均坐标作为一个代表点加入输出。

        # 对比输入点数与降采样后体素代表点数。
        self.get_logger().info(f"Voxel filter: {len(points)} -> {len(filtered_points)} points")
        return filtered_points  # 返回所有体素的代表点列表。

    # NumPy 快速体素滤波：每个体素用一个质心表示，有颜色时也取平均；调用方先保证输入非空。
    def voxel_filter_fast(self, points, voxel_size):
        """Vectorized numpy voxel filter supporting (N, 3) or (N, 6) point arrays."""
        if voxel_size <= 0:  # 边长为零或负数时跳过分组；保存回调不会传入非正边长。
            return np.asarray(  # 不滤波时直接把原始点转成 NumPy 数组。
                # 三列与六列都使用 float32；原代码的两个条件分支取值相同。
                points, dtype=np.float32 if len(points[0]) == 3 else np.float32
            )

        has_rgb = len(points[0]) >= 6  # 通过第一个点是否至少有 6 列判断有没有 RGB。
        if has_rgb:  # 有色数据分成 XYZ 和 RGB 两个三列数组分别计算。
            if isinstance(points, np.ndarray):  # 输入已是数组时可直接按列切片。
                # 取前三列作为 XYZ；本来就是 float32 时尽量不复制。
                xyz = points[:, :3].astype(np.float32, copy=False)
                # 取第 4 至第 6 列作为 RGB，并用 float32 计算平均值。
                rgb = points[:, 3:6].astype(np.float32, copy=False)
            else:  # 输入是列表等序列时，逐点提取后再建数组。
                # 从每个点提取 XYZ，组成 N×3 的 float32 数组。
                xyz = np.array([(p[0], p[1], p[2]) for p in points], dtype=np.float32)
                # 从每个点提取 RGB，行序与 XYZ 一致。
                rgb = np.array([(p[3], p[4], p[5]) for p in points], dtype=np.float32)
        else:  # 对不带颜色的数据只提取 XYZ。
            if isinstance(points, np.ndarray):  # 判断能否直接用 NumPy 列切片。
                xyz = points[:, :3].astype(np.float32, copy=False)  # 取前三列转成 float32，并尽量避免复制。
            else:  # 输入不是数组时按点提取坐标。
                xyz = np.array([(p[0], p[1], p[2]) for p in points], dtype=np.float32)  # 从序列创建 XYZ 数组。
            rgb = None  # 用 None 表示不需要计算平均颜色。

        if xyz.shape[0] == 0:  # 检查转换后的坐标数组是否为空；函数在此前已访问 points[0]。
            return np.empty((0, 6 if has_rgb else 3), dtype=np.float32)  # 返回 0 行数组，列数与是否带 RGB 对应。

        # 对所有 XYZ 同时除以边长、向下取整，得到每个点所在体素的三维编号。
        vox = np.floor(xyz / float(voxel_size)).astype(np.int64)
        # 按体素编号分组：keys 是唯一编号，inv 是每个点的组索引，counts 是每组点数。
        keys, inv, counts = np.unique(
            # 按整行 (vx, vy, vz) 去重，同时返回逆索引和各组大小。
            vox, axis=0, return_inverse=True, return_counts=True
        )

        # 按 inv 对 X 加权求和，再除以各组点数，得到每个体素的平均 X。
        cx = np.bincount(inv, weights=xyz[:, 0]) / counts
        cy = np.bincount(inv, weights=xyz[:, 1]) / counts  # 用同样的办法得到每个体素的平均 Y。
        cz = np.bincount(inv, weights=xyz[:, 2]) / counts  # 得到每个体素的平均 Z。
        # 让每个体素占一行，把三列均值堆叠成 float32 的 XYZ 数组。
        centroids = np.stack([cx, cy, cz], axis=1).astype(np.float32)

        if has_rgb and rgb is not None:  # RGB 存在时，也按相同分组计算平均颜色。
            cr = np.bincount(inv, weights=rgb[:, 0]) / counts  # 求每个体素的平均红色。
            cg = np.bincount(inv, weights=rgb[:, 1]) / counts  # 求每个体素的平均绿色。
            cb = np.bincount(inv, weights=rgb[:, 2]) / counts  # 求每个体素的平均蓝色。
            colors = np.stack([cr, cg, cb], axis=1).astype(np.float32)  # 按列组合三种颜色，与质心的行一一对应。
            out = np.concatenate([centroids, colors], axis=1)  # 将 XYZ 与平均 RGB 按列拼为 N×6 输出，N 是体素数。
        else:  # 没有颜色时无需拼接。
            out = centroids  # 直接返回用作输出的 N×3 质心数组。

        # 输出快速体素滤波前后的点数。
        self.get_logger().info(f"Voxel filter (fast): {xyz.shape[0]} -> {out.shape[0]} points")
        return out  # 返回降采样后的 NumPy 数组；颜色均值仍是浮点数。

    # 统计离群点滤波：用每个点到近邻的平均距离，找出周围过于稀疏的点。
    def statistical_outlier_filter(self, points, k=50, std_ratio=1.0):
        # 打印近邻个数 k（默认 50）和标准差倍数（默认 1.0）。
        self.get_logger().info(f"Applying statistical outlier filter, k={k}, std_ratio={std_ratio}")

        if len(points) < k:  # 点数少于 k 时不做统计。
            return points  # 返回原点云，不删任何点。
        if len(points) > self.max_stat_points:  # 点数超过配置上限时也跳过滤波，控制计算开销。
            self.get_logger().warn(  # 输出跳过滤波的警告。
                # 同时显示当前点数和配置上限。
                f"Point count {len(points)} exceeds max_stat_points {self.max_stat_points}; skipping statistical filter"
            )
            return points  # 继续使用原点云。

        points_xyz = np.array([(p[0], p[1], p[2]) for p in points])  # 只提取 XYZ 建树，颜色不参与离群判断。

        from scipy.spatial import cKDTree  # 延迟导入 SciPy 的 KD 树；不做统计滤波时无需运行这条导入。

        tree = cKDTree(points_xyz)  # 建立空间索引，加快最近邻查询。

        mean_distances = []  # 准备列表，按输入点顺序记录每点的平均近邻距离。
        for i, point in enumerate(points_xyz):  # 逐点查询近邻；此处生成的索引 i 没有被使用。
            # 查 k+1 个近邻，把查询点自身也考虑进去；不使用返回的邻点索引。
            distances, _ = tree.query(point, k=k + 1)
            mean_dist = np.mean(distances[1:])  # 跳过排在首位的自身距离，对其余距离求平均。
            mean_distances.append(mean_dist)  # 保存当前点的平均近邻距离。

        mean_distances = np.array(mean_distances)  # 转成 NumPy 数组，便于计算整幅点云的统计值。

        global_mean = np.mean(mean_distances)  # 对所有点的平均近邻距离求一个全局均值。
        global_std = np.std(mean_distances)  # 计算这组距离的全局标准差。
        threshold = global_mean + std_ratio * global_std  # 平均近邻距离的上限 = 全局均值 + 倍数 × 全局标准差。

        filtered_points = [  # 生成保留点列表，元素仍是原来的点，因此 RGB 不会丢失。
            # 留下平均近邻距离不超过阈值的点，去掉周围太稀疏的点。
            points[i] for i in range(len(points)) if mean_distances[i] <= threshold
        ]

        # 报告统计滤波前后的点数。
        self.get_logger().info(f"Statistical filter: {len(points)} -> {len(filtered_points)} points")
        return filtered_points  # 返回去除离群点后的列表。

    def save_pcd(self, points, filename):  # 将三列 XYZ 或六列 XYZ+RGB 的点写成 PCD 0.7 文件。
        """Write points [(x, y, z[, r, g, b]), ...] to a PCD v0.7 file."""
        self.get_logger().info(f"Saving point cloud to: {filename}")  # 记录输出 PCD 的完整路径。
        # 只有启用了颜色、点非空且数据确实包含 RGB 时才写 rgb 字段。
        has_rgb = self.save_rgb and (len(points) > 0) and (len(points[0]) >= 6)

        if not self.pcd_binary:  # 配置为非二进制时，写每个点一行的 ASCII 文本。
            with open(filename, "w") as f:  # 用文本写入模式打开文件；同名文件会被覆盖，离开 with 时自动关闭。
                f.write("# .PCD v0.7 - Point Cloud Data file format\n")  # 写入 PCD 文件头的说明行。
                f.write("VERSION 0.7\n")  # 声明文件格式版本为 0.7。
                if has_rgb:  # 有色点云在三个坐标字段之外增加打包的 rgb 字段。
                    f.write("FIELDS x y z rgb\n")  # 声明每个点依次包含 x、y、z、rgb。
                    f.write("SIZE 4 4 4 4\n")  # 每个字段都占 4 字节。
                    f.write("TYPE F F F U\n")  # F 表示浮点，U 表示无符号整数。
                    f.write("COUNT 1 1 1 1\n")  # 每个字段只含一个值；RGB 三通道打包到同一个值中。
                else:  # 不带颜色时，文件头只声明 XYZ 字段。
                    f.write("FIELDS x y z\n")  # 声明三个坐标字段。
                    f.write("SIZE 4 4 4\n")  # 每个坐标占 4 字节。
                    f.write("TYPE F F F\n")  # 三个坐标均为浮点格式。
                    f.write("COUNT 1 1 1\n")  # 每个坐标字段只有一个值。
                f.write(f"WIDTH {len(points)}\n")  # 用总点数作为宽度，点云按一行排列。
                f.write("HEIGHT 1\n")  # 高度为 1，表示非组织点云（不是二维点阵）。
                f.write("VIEWPOINT 0 0 0 1 0 0 0\n")  # 写入原点位置与单位四元数，作为文件中的默认视点。
                f.write(f"POINTS {len(points)}\n")  # 声明文件随后包含多少个点。
                f.write("DATA ascii\n")  # 声明文件头后的点数据为 ASCII 文本。
                if has_rgb:  # 根据是否有 RGB 选择每行要写的列数。
                    for point in points:  # 按输入顺序写入有色点。
                        x, y, z, r, g, b = point  # 取出三个坐标和三个颜色通道。
                        # 把 R、G、B 分别放在 16–23、8–15、0–7 位，再按位或合并成整数。
                        rgb_int = (int(r) << 16) | (int(g) << 8) | int(b)
                        f.write(  # 向文件追加当前点的一行文本。
                            # XYZ 保留六位小数，RGB 写打包后的十进制整数。
                            f"{float(x):.6f} {float(y):.6f} {float(z):.6f} {rgb_int}\n"
                        )
                else:  # 不带颜色时每行只写 XYZ。
                    for point in points:  # 遍历每个无色点。
                        x, y, z = point  # 解包三个坐标。
                        # 写入空格分隔的三个坐标，各保留六位小数。
                        f.write(f"{float(x):.6f} {float(y):.6f} {float(z):.6f}\n")
            self.get_logger().info(f"Saved {len(points)} points (ASCII)")  # 文件关闭后报告 ASCII 写入的点数。
            return  # ASCII 已经写完，提前返回，不走下面的二进制分支。

        N = len(points)  # 统计要写入的点数，供二进制文件头使用。
        with open(filename, "wb") as f:  # 以二进制写入模式打开文件，允许直接写字节；同名文件会被覆盖。
            header = "# .PCD v0.7 - Point Cloud Data file format\n"  # 从格式说明行开始拼接文件头文本。
            header += "VERSION 0.7\n"  # 声明 PCD 0.7 版本。
            if has_rgb:  # 有颜色时写四个字段的头信息。
                header += "FIELDS x y z rgb\n"  # 声明 x、y、z、rgb 顺序，必须与后面的二进制布局一致。
                header += "SIZE 4 4 4 4\n"  # 四个字段各占 4 字节。
                header += "TYPE F F F U\n"  # XYZ 是浮点，打包的 RGB 是无符号整数。
                header += "COUNT 1 1 1 1\n"  # 四个字段分别只存一个值。
            else:  # 不带颜色时，用只包含 XYZ 的头信息。
                header += "FIELDS x y z\n"  # 声明三个坐标字段。
                header += "SIZE 4 4 4\n"  # 三个坐标各占 4 字节。
                header += "TYPE F F F\n"  # 三个坐标都是浮点。
                header += "COUNT 1 1 1\n"  # 每个坐标字段只存一个值。
            header += f"WIDTH {N}\n"  # 将总点数写为宽度。
            header += "HEIGHT 1\n"  # 将高度设为 1，表示非组织点云。
            header += "VIEWPOINT 0 0 0 1 0 0 0\n"  # 写入默认视点的位置和姿态，不是某帧雷达的实际姿态。
            header += f"POINTS {N}\n"  # 声明二进制区域里的点数。
            header += "DATA binary\n"  # 标记文件头之后是二进制点数据，不是文本也不是压缩数据。
            f.write(header.encode("ascii"))  # 文件头仍是文本，先编码成 ASCII 字节再写入。

            if has_rgb:  # 有色点由三个坐标浮点数和一个打包颜色整数构成。
                pack_xyz = struct.Struct("<fff").pack  # 准备用小端序打包三个 float32，合计 12 字节。
                pack_rgbu = struct.Struct("<I").pack  # 准备用小端序打包一个 uint32 颜色值，占 4 字节。
                for x, y, z, r, g, b in points:  # 逐点解包坐标和 RGB。
                    f.write(pack_xyz(float(x), float(y), float(z)))  # 先写当前点的 XYZ 字节。
                    rgb_int = (int(r) << 16) | (int(g) << 8) | int(b)  # 把三个 8 位颜色通道组合成 0xRRGGBB 整数。
                    f.write(pack_rgbu(rgb_int))  # 写入打包颜色，有色点共占 16 字节。
            else:  # 无色点只写坐标，不写颜色字段。
                pack_xyz = struct.Struct("<fff").pack  # 准备三个小端序 float32 的打包函数。
                for x, y, z in points:  # 逐点读取无色 XYZ 三元组。
                    f.write(pack_xyz(float(x), float(y), float(z)))  # 写入该点的 12 字节坐标数据。
        self.get_logger().info(f"Saved {len(points)} points (binary)")  # 写完文件并关闭后，记录二进制点数。

    def start_recording_callback(self, request, response):  # 开始录制服务的回调；Trigger 的 request 没有字段可读。
        self.is_recording = True  # 打开录制开关；之前已经累积的数据会保留。
        self.get_logger().info("Started recording point cloud")  # 记录录制已开启。
        response.success = True  # 在服务响应中标记操作成功。
        response.message = "开始记录点云"  # 填入返回给调用方的中文提示。
        return response  # 将响应交给 ROS 2 返回给调用方。

    def stop_recording_callback(self, request, response):  # 停止录制服务的回调，只暂停累积并报告数量。
        self.is_recording = False  # 关闭录制开关，后续点云回调会忽略输入。
        if self.voxel_map is not None:  # 在线体素模式下报告已占用的体素数。
            if self.map_lock is not None:  # 检查体素字典是否有锁保护。
                with self.map_lock:  # 加锁后读取字典大小。
                    count = len(self.voxel_map)  # 一个条目对应一个有点落入的体素。
            else:  # 无锁时直接读取。
                count = len(self.voxel_map)  # 同样取得当前体素数。
            # 在日志里记录停止时的体素数。
            self.get_logger().info(f"Stopped recording point cloud ({count} voxel centroids)")
            response.success = True  # 标记停止操作成功。
            response.message = f"停止记录，累积 {count} 个体素中心"  # 告诉调用方当前地图有多少个体素代表点。
            return response  # 返回体素模式的响应。
        else:  # 逐点模式则报告地图中的点数。
            # 有 XYZ 数组时取其行数，否则用 0。
            count = int(self.points_xyz.shape[0]) if self.points_xyz is not None else 0
            self.get_logger().info(f"Stopped recording point cloud ({count} points)")  # 在日志里报告停止时的点数。
            response.success = True  # 标记停止操作成功。
            response.message = f"停止记录，累积 {count} 个点"  # 把累积的实际点数写入响应说明。
            return response  # 返回逐点模式的响应。

    def clear_map_callback(self, request, response):  # 清空内存地图的服务回调，不改变录制开关，也不删除磁盘文件。
        if self.voxel_map is not None:  # 在线体素模式下清空体素字典。
            if self.map_lock is not None:  # 检查是否需要持锁更新字典。
                with self.map_lock:  # 持锁完成计数和清空，避免两个操作之间插入字典更新。
                    old_count = len(self.voxel_map)  # 先记录清空前的体素数，供日志和响应使用。
                    self.voxel_map.clear()  # 清空原字典；它仍不是 None，因此体素模式保持开启。
            else:  # 未配置锁时直接清空。
                old_count = len(self.voxel_map)  # 先记下旧的体素数。
                self.voxel_map.clear()  # 原地删除所有体素条目。
            self.frame_count = 0  # 将地图的已处理帧数清零。
            # 在日志里报告删掉的体素数。
            self.get_logger().info(f"Cleared accumulated point cloud ({old_count} voxel centroids)")
            response.success = True  # 标记清空操作成功。
            response.message = f"已清空 {old_count} 个体素中心"  # 在响应中报告清掉了多少个体素代表点。
            return response  # 返回体素模式的响应。
        else:  # 逐点模式通过替换数组来清空点云。
            old_count = (  # 先取得清空前的点数，保留给日志和响应。
                # 有数组就取行数，没有则按 0 个点处理。
                int(self.points_xyz.shape[0]) if self.points_xyz is not None else 0
            )
            self.points_xyz = np.empty((0, 3), dtype=np.float32)  # 用 0 行、3 列的 float32 数组替换旧的 XYZ 数据。
            if self.save_rgb:  # 开启颜色时还需要清空与 XYZ 对应的 RGB。
                self.points_rgb = np.empty((0, 3), dtype=np.uint8)  # 用 0 行、3 列的 uint8 数组替换旧颜色数据。
            self.frame_count = 0  # 重置已处理帧数。
            # 在日志里报告清掉了多少点。
            self.get_logger().info(f"Cleared accumulated point cloud ({old_count} points)")
            response.success = True  # 标记清空操作成功。
            response.message = f"已清空 {old_count} 个点"  # 填入返回给调用方的点数说明。
            return response  # 返回逐点模式的响应。

    def save_map_callback(self, request, response):  # 保存地图服务：取出内存地图，滤波后写 PCD，再返回路径和点数。
        try:  # 捕获准备数据、滤波或文件写入阶段的异常并生成失败响应。
            self.get_logger().info("=" * 60)  # 打印保存流程的分隔线。
            self.get_logger().info("Saving map...")  # 提示开始保存地图。

            raw_points = []  # 准备保存前的点列表；在线体素模式中这里存的是体素代表点，而非原始传感器点。
            if self.voxel_map is not None:  # 在线体素模式下，从各体素的累计值还原代表点。
                if self.map_lock is not None:  # 检查是否有锁保护字典访问。
                    with self.map_lock:  # 持锁从字典取出各体素的记录。
                        # 复制为列表，但内部的累计记录仍是原列表引用。
                        values_snapshot = list(self.voxel_map.values())
                else:  # 没有锁时直接取得记录。
                    values_snapshot = list(self.voxel_map.values())  # 同样只复制外层列表。
                if len(values_snapshot) == 0:  # 体素地图为空时不再滤波或生成文件。
                    response.success = False  # 标记本次保存失败。
                    response.message = "没有累积的点云数据"  # 说明失败原因是目前没有地图数据。
                    response.saved_path = ""  # 没有输出文件，返回空路径。
                    response.total_points = 0  # 报告保存前点数为 0。
                    response.filtered_points = 0  # 报告写入点数为 0。
                    return response  # 提前把空地图的失败响应返回给调用方。
                for v in values_snapshot:  # 遍历每个占用体素的累计记录。
                    if self.save_rgb:  # 有色体素用七项记录计算位置及颜色均值。
                        count = max(1.0, v[6])  # 从索引 6 取体素点数，保护除零。
                        raw_points.append(  # 往保存列表添加该体素的代表点。
                            (  # 组成 (x, y, z, r, g, b) 六元组。
                                v[0] / count,  # 用 X 总和除以点数，得到平均 X。
                                v[1] / count,  # 得到平均 Y。
                                v[2] / count,  # 得到平均 Z。
                                int(v[3] / count),  # 计算平均红色并截去小数部分。
                                int(v[4] / count),  # 计算平均绿色并转成整数。
                                int(v[5] / count),  # 计算平均蓝色并转成整数。
                            )
                        )
                    else:  # 无色体素只生成 XYZ 代表点。
                        count = max(1.0, v[3])  # 从索引 3 取无色记录的点数，保护除零。
                        # 把体素内点的平均 XYZ 加入列表。
                        raw_points.append((v[0] / count, v[1] / count, v[2] / count))
            else:  # 逐点模式直接从累积数组提取点。
                # XYZ 数组不存在或没有任何行时，不生成文件。
                if self.points_xyz is None or self.points_xyz.shape[0] == 0:
                    response.success = False  # 标记本次保存失败。
                    response.message = "没有累积的点云数据"  # 在响应中说明没有点云数据。
                    response.saved_path = ""  # 没有生成文件，路径为空。
                    response.total_points = 0  # 报告保存前点数为 0。
                    response.filtered_points = 0  # 报告写入点数为 0。
                    return response  # 提前返回空数组的失败响应。
                if (  # 只有下面三个条件同时满足时，才按 XYZ+RGB 提取数据。
                    self.save_rgb  # 首先确认配置允许保存颜色。
                    and self.points_rgb is not None  # 其次确认颜色数组确实存在。
                    # 最后检查颜色与坐标的行数相同，才能按行匹配。
                    and self.points_rgb.shape[0] == self.points_xyz.shape[0]
                ):
                    for i in range(self.points_xyz.shape[0]):  # 按行号同时访问坐标数组与颜色数组。
                        x, y, z = self.points_xyz[i]  # 读取第 i 个点的 XYZ。
                        r, g, b = self.points_rgb[i]  # 读取同一行的 RGB。
                        raw_points.append(  # 将有色点追加到保存前的列表。
                            # 坐标转为 Python 浮点数，颜色转为整数，组成六元组。
                            (float(x), float(y), float(z), int(r), int(g), int(b))
                        )
                else:  # 无法逐点匹配颜色或未启用颜色时，只取 XYZ。
                    for i in range(self.points_xyz.shape[0]):  # 遍历坐标数组的每一行。
                        x, y, z = self.points_xyz[i]  # 读取第 i 个点的 XYZ。
                        # 将三个坐标转成 Python 浮点值并保存为三元组。
                        raw_points.append((float(x), float(y), float(z)))

            if len(raw_points) == 0:  # 最后确认点列表不为空，因为快速滤波需要读取第一个点。
                response.success = False  # 空列表按保存失败处理。
                response.message = "没有累积的点云数据"  # 告知调用方没有可保存的点云。
                response.saved_path = ""  # 返回空文件路径。
                response.total_points = 0  # 返回保存前点数 0。
                response.filtered_points = 0  # 返回写入点数 0。
                return response  # 结束保存回调，不进入后续滤波。

            total_points = len(raw_points)  # 记录本次保存滤波前的点数；开启在线体素时，这里已经是体素数。
            self.get_logger().info(f"Raw point cloud: {total_points} points")  # 将保存前点数写入日志。

            filtered_points = list(raw_points)  # 浅拷贝输入列表，用作滤波流程的起始数据。

            # 保存时总会走体素滤波：请求边长为正就用请求值，否则用 0.05 米。
            voxel_size = request.voxel_size if request.voxel_size > 0 else 0.05
            # 调用 NumPy 版体素滤波，得到每个保存体素的代表点。
            filtered_np = self.voxel_filter_fast(filtered_points, voxel_size)
            if self.save_rgb and filtered_np.shape[1] >= 6:  # 确认滤波结果仍带有六列，再保留 RGB。
                filtered_points = [  # 把有色 NumPy 行转成普通元组列表。
                    (  # 生成一个有色点的六元组。
                        float(p[0]),  # 将平均 X 转成 Python 浮点数。
                        float(p[1]),  # 将平均 Y 转成 Python 浮点数。
                        float(p[2]),  # 将平均 Z 转成 Python 浮点数。
                        int(p[3]),  # 将平均红色转成整数。
                        int(p[4]),  # 将平均绿色转成整数。
                        int(p[5]),  # 将平均蓝色转成整数。
                    )
                    for p in filtered_np  # 对滤波结果中的每一行都执行同样的转换。
                ]
            else:  # 没有颜色时只保留 XYZ。
                filtered_points = [  # 根据无色结果生成三元组列表。
                    # 遍历每行，将三个坐标转成 Python 浮点数。
                    (float(p[0]), float(p[1]), float(p[2])) for p in filtered_np
                ]

            # 仅在请求启用统计滤波且体素滤波后仍超过 100 点时尝试去离群点。
            if request.apply_statistical_filter and len(filtered_points) > 100:
                try:  # 单独捕获统计滤波异常，确保这一可选步骤失败时仍能保存。
                    # 根据近邻距离去除稀疏点；函数内部还会检查点数上限。
                    filtered_points = self.statistical_outlier_filter(filtered_points)
                except Exception as e:  # 捕获统计滤波阶段的异常，例如没有安装 SciPy。
                    # 记录警告并继续使用体素滤波后的结果。
                    self.get_logger().warn(f"Statistical filter failed: {e}, skipping")

            if request.filename:  # 如果调用方给出了非空文件名，就使用它。
                filename = request.filename  # 取服务请求提供的文件名。
                if not filename.endswith(".pcd"):  # 检查文件名末尾是否已经是 .pcd（区分大小写）。
                    filename += ".pcd"  # 缺少后缀就补上 .pcd。
            else:  # 请求未指定文件名时，用当前时间生成一个。
                timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")  # 按本机时间生成“年月日_时分秒”字符串。
                filename = f"map_{timestamp}.pcd"  # 拼成默认的 map_年月日_时分秒.pcd 文件名。

            # 用 os.path.join 组合保存目录与文件名；绝对文件名会覆盖目录前缀。
            filepath = os.path.join(self.save_dir, filename)
            self.save_pcd(filtered_points, filepath)  # 将滤波结果写到磁盘，格式由 pcd_binary 决定。

            self.get_logger().info("=" * 60)  # 打印保存结果的分隔线。
            self.get_logger().info("Map saved successfully!")  # 在日志中报告写入成功。
            self.get_logger().info(f"File path: {filepath}")  # 显示输出文件路径。
            self.get_logger().info(f"Raw points: {total_points}")  # 显示此次保存流程滤波前的点数。
            self.get_logger().info(f"Filtered points: {len(filtered_points)}")  # 显示最终写入 PCD 的点数。
            # 打印写入点数占滤波前点数的百分比，不是文件字节压缩比。
            self.get_logger().info(f"Compression ratio: {len(filtered_points)/total_points*100:.1f}%")
            self.get_logger().info("=" * 60)  # 打印保存结果结束的分隔线。

            response.success = True  # 在服务响应里标记保存成功。
            response.message = "地图保存成功"  # 填入成功提示。
            response.saved_path = filepath  # 把输出文件路径返回给调用方。
            response.total_points = total_points  # 返回保存阶段滤波前的数量。
            response.filtered_points = len(filtered_points)  # 返回滤波后实际写入的点数。
            return response  # 将成功响应交给 ROS 2 返回。

        except Exception as e:  # 捕获保存流程中未被内部异常处理接住的问题。
            self.get_logger().error(f"Failed to save map: {e}")  # 记录写入失败的错误原因。
            import traceback  # 仅在出错时导入打印调用栈的标准库模块。

            traceback.print_exc()  # 打印异常堆栈，便于定位失败发生在哪一行。
            response.success = False  # 标记本次保存未成功。
            response.message = f"保存失败: {str(e)}"  # 在响应中附上异常文字。
            response.saved_path = ""  # 失败时不返回保存路径；这不是对输出文件的清理操作。
            response.total_points = 0  # 失败响应把保存前点数置为 0。
            response.filtered_points = 0  # 失败响应把写入点数置为 0。
            return response  # 把这次失败的响应返回给调用方。


def main():  # 脚本入口：初始化 ROS 2，创建并运行节点，退出时关闭 ROS 2。
    rclpy.init()  # 初始化 rclpy 的默认上下文。
    try:  # 进入受保护的运行流程，退出时执行 finally 清理。
        saver = PointCloudSaver()  # 构造节点，启动订阅、服务和配置允许的发布定时器。
        rclpy.spin(saver)  # 持续处理点云订阅、服务请求和定时器回调，直到退出。
    except KeyboardInterrupt:  # 允许用 Ctrl+C 正常中断运行。
        pass  # 不继续抛出键盘中断，交给下面的 finally 收尾。
    finally:  # 无论正常退出还是发生异常，都执行收尾检查。
        if rclpy.ok():  # 仅在 ROS 2 上下文仍然有效时才关闭。
            rclpy.shutdown()  # 关闭默认 ROS 2 上下文，结束运行。


if __name__ == "__main__":  # 仅在直接执行脚本时进入；作为模块导入时不启动节点。
    main()  # 调用主函数运行点云保存节点。
