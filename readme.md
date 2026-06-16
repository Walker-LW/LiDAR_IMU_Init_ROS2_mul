这个算法先看成“两阶段系统”：第一阶段纯雷达跑轨迹并采集运动样本，第二阶段用 IMU 和雷达运动序列做外参/时间标定。
docker容器启动
docker start li_init_ros2-v2
docker exec -it li_init_ros2-v2 bash

启动前xhost +local:root
否则打不开rviz2

**调整配置文件**
外置imu：airy_ei.yaml
内置imu：airy.yaml

**修改后重新编译**
cd /home/lenovo/Desktop/LI-Init_ros2_ws
colcon build --packages-select lidar_imu_init
source /opt/ros/humble/setup.bash
source install/setup.bash

**启动节点**
ros2 launch lidar_imu_init rs_airy.launch.py 内置imu启动
ros2 launch lidar_imu_init rs_airy_ei.launch.py 外置imu启动

**播放数据包**
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 bag play /path/to/your_bag [--start-paused或者-p 两者等效]
日志出现：yaw_circular planar yaw is weakly observable 说明水平加速度激励不够，或者运动太接近匀速直线/原地慢转。
ros2 bag info /path/to/your_bag 查看数据包类型

对于imu要确定消息类型、加速度单位、角速度单位
查看点云字段：ros2 topic echo /top/rslidar_points --once
ros2 topic echo /top/rslidar_points --once --field fields  只看字段
**datatype 常见含义：**
7 = FLOAT32
8 = FLOAT64
4 = UINT16

2026-06-15：
当前算法点云字段至少包含：
x
y
z
intensity
ring
timestamp
查看imu字段：ros2 topic echo /imu/data --once

验证timestamp是否合理，当前所需单位为 s 

**用 Python 直接检查一帧点云字段和时间范围**
scripts/check_pointcloud_fields.py：
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

TOPIC = "/top/rslidar_points"

class Checker(Node):
    def __init__(self):
        super().__init__("check_pointcloud_fields")
        self.sub = self.create_subscription(PointCloud2, TOPIC, self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        print("frame_id:", msg.header.frame_id)
        print("stamp:", msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        print("width x height:", msg.width, msg.height)
        print("point_step:", msg.point_step)
        print("fields:")
        for f in msg.fields:
            print(" ", f.name, "offset=", f.offset, "datatype=", f.datatype, "count=", f.count)

        names = [f.name for f in msg.fields]
        need = ["x", "y", "z", "intensity", "ring", "timestamp"]
        missing = [n for n in need if n not in names]
        print("missing:", missing)

        if "timestamp" in names:
            ts = []
            rings = []
            for p in point_cloud2.read_points(msg, field_names=["timestamp", "ring"], skip_nans=True):
                ts.append(float(p[0]))
                rings.append(int(p[1]))
                if len(ts) >= 20000:
                    break

            if ts:
                print("timestamp min:", min(ts))
                print("timestamp max:", max(ts))
                print("timestamp span sec:", max(ts) - min(ts))
                print("ring min/max:", min(rings), max(rings))
                print("first 5 timestamp:", ts[:5])

        rclpy.shutdown()

rclpy.init()
node = Checker()
rclpy.spin(node)
运行：
source install/setup.bash
python3 scripts/check_pointcloud_fields.py


## 所需录制的点云数据包
**yaw_circular模式**
数据包里最重要的是：要有明显的水平圆周/转弯加速度，不要只有直线或原地慢转。
数据格式要求：
**点云**
类型：sensor_msgs/msg/PointCloud2
字段：x, y, z, intensity, ring, timestamp
ring      要对应真实扫描线号，例如 Airy 96 线应大致是 0-95
timestamp 要是每个点的采集时间
**IMU**
类型：sensor_msgs/msg/Imu
angular_velocity 单位：rad/s
linear_acceleration 单位：m/s^2
时间戳连续、频率足够高
时间戳：雷达和 IMU 的 header stamp 必须可靠。
初始静止5～10秒以上
**运动方式要求**
静止 5-10 秒
低速直行几米
左转圆弧或绕圈 1-2 圈
右转圆弧或绕圈 1-2 圈
8 字形 1-3 组
最后再静止几秒

**这些数据对 yaw 标定帮助不大，甚至会让结果不稳定：**
只有匀速直线
只有静止
原地很慢转动但没有明显水平加速度
剧烈急刹/急加速
大幅颠簸、上下坡、过减速带
高速急转
环境太空旷导致 LiDAR-only 轨迹漂移
**场景环境要求**
有墙面、建筑、路沿、立柱、树、车辆等结构
不要大面积空旷平地
不要全是动态物体
不要玻璃/强反射/雨雾严重
**理想录制**
0-10s：车辆完全静止
10-20s：缓慢直行，建立稳定地图
20-45s：左转圆周或连续左弯
45-70s：右转圆周或连续右弯
70-100s：8 字形运动
100-110s：停车静止

## 录制的数据包
lidar_imu数据包情况：
雷达是 10Hz，单帧时间跨度约 0.1s，timestamp 正常
rs-ruby雷达：点云有 128 个连续 ring：0-127
**ruby数据包情况记录**
数据包情况总结：

1. LiDAR
- 话题：/top/rslidar_points
- 消息类型：sensor_msgs/msg/PointCloud2
- frame_id：top_laser
- 频率：约 10 Hz
- 单帧时间跨度：timestamp span ≈ 0.100021 s
- 点数：约 430914 points/frame
- 字段：
  x float32
  y float32
  z float32
  intensity float32
  ring uint16
  timestamp float64
- point_step：26 bytes
- ring 范围：0 ~ 127
- ring 数量：128线，无缺失 ring
- timestamp 类型：绝对时间戳，首点 timestamp 等于 header.stamp，末点约为 header.stamp + 0.1s

2. IMU
- 话题：/imu/data
- 消息类型：sensor_msgs/msg/Imu
- 频率：约 200 Hz
- 平均 dt：0.005000 s
- min dt：0.004257 s
- max dt：0.005745 s
- 时间倒流：0
- 时间重复：0
- dt > 0.01s：0
- 结论：IMU 时间戳单调、无明显丢包/大延迟，满足 LI-Init 对高频 IMU 的要求。

3. 当前 LI-Init 配置匹配关系
- 使用配置文件：config/airy_ei.yaml
- lid_topic: /top/rslidar_points
- imu_topic: /imu/data
- preprocess.lidar_type: 7
- scan_line: 128
- initialization.orig_odom_freq: 10
- cut_frame_num: 3
- rotation_calib_mode: yaw_circular

4. 与代码类型对应
- 当前数据包雷达虽然话题名是 rslidar_points，但在本工程中应走 lidar_type = 7，也就是 AIRY 分支。
- AIRY 分支内部使用 pcl::PointCloud<robosense_ros::Point> 解析 PointCloud2。
- robosense_ros::Point 字段定义正好对应：
  float x, y, z, intensity
  uint16 ring
  double timestamp
- 代码会用：
  point.timestamp - first_point.timestamp
  得到每个点在当前帧内的相对时间，单位转为 ms。
- 因为该数据包 timestamp span ≈ 0.1s，所以逐点时间戳满足去畸变/分帧要求。

5. QoS 注意事项
- 雷达主程序订阅已经使用 rclcpp::SensorDataQoS()，可匹配 Best Effort 雷达数据。
- IMU 主程序目前是 create_subscription(..., 10, imu_cbk)，如果 IMU 发布端是 Best Effort，建议也改成 rclcpp::SensorDataQoS()。

一句话版：这个数据包是 128线、10Hz、带绝对逐点 timestamp 的 PointCloud2 雷达 + 200Hz sensor_msgs/Imu；在当前 LI-Init 中应按 lidar_type: 7 / AIRY 使用，字段和时间戳都符合当前 Airy 分支要求。


## 修改
sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(imu_topic, 1000, imu_cbk); 10改为1000
if (!imu_en && abs(last_timestamp_imu - last_timestamp_lidar) > 1.0 &&
    !timediff_set_flg && !imu_buffer.empty())
新增!imu_en 
timediff_set_flg = true;