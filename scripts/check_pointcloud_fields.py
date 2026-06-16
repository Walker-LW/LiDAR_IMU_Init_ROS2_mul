#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from collections import Counter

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

            if ts:
                ring_counts = Counter(rings)
                sorted_rings = sorted(ring_counts)
                missing_between = [r for r in range(sorted_rings[0], sorted_rings[-1] + 1) if r not in ring_counts]
                print("timestamp min:", min(ts))
                print("timestamp max:", max(ts))
                print("timestamp span sec:", max(ts) - min(ts))
                print("ring min/max:", min(rings), max(rings))
                print("ring unique count:", len(sorted_rings))
                print("ring values:", sorted_rings)
                print("missing ring values between min/max:", missing_between)
                print("top 10 ring counts:", ring_counts.most_common(10))
                print("bottom 10 ring counts:", sorted(ring_counts.items(), key=lambda item: item[1])[:10])
                print("point count checked:", len(ts))
                print("first 5 timestamp:", ts[:5])

        rclpy.shutdown()

rclpy.init()
node = Checker()
rclpy.spin(node)
