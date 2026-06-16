python3 - <<'PY'
import rclpy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

TOPIC = "/top/rslidar_points"

def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9

def cb(msg):
    header_t = stamp_to_sec(msg.header.stamp)
    fields = [f.name for f in msg.fields]
    print("fields:", fields)
    if "timestamp" not in fields:
        print("No timestamp field in PointCloud2")
        rclpy.shutdown()
        return

    vals = []
    for p in point_cloud2.read_points(msg, field_names=["timestamp"], skip_nans=True):
        try:
            vals.append(float(p["timestamp"]))
        except Exception:
            vals.append(float(p[0]))

    print("header =", header_t)
    print("first timestamp =", vals[0])
    print("last  timestamp =", vals[-1])
    print("min timestamp =", min(vals))
    print("max timestamp =", max(vals))
    print("span =", max(vals) - min(vals))
    print("first - header =", vals[0] - header_t)
    print("last  - header =", vals[-1] - header_t)
    rclpy.shutdown()

rclpy.init()
node = rclpy.create_node("check_lidar_timestamp")
node.create_subscription(PointCloud2, TOPIC, cb, 10)
rclpy.spin(node)
PY