#!/usr/bin/env python3
import argparse
import math
import statistics

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu


def norm3(v):
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def rad2deg(v):
    return v * 180.0 / math.pi


def percentile(values, ratio):
    if not values:
        return float("nan")
    ordered = sorted(values)
    idx = min(len(ordered) - 1, max(0, round((len(ordered) - 1) * ratio)))
    return ordered[idx]


class ImuChecker(Node):
    def __init__(self, topic, sample_count):
        super().__init__("check_imu_data")
        self.topic = topic
        self.sample_count = sample_count
        self.stamps = []
        self.acc = []
        self.gyr = []
        self.nonfinite_count = 0
        self.zero_stamp_count = 0
        self.sub = self.create_subscription(Imu, topic, self.cb, qos_profile_sensor_data)
        print(f"listening: {topic}")
        print(f"target samples: {sample_count}")

    def cb(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        acc = (
            float(msg.linear_acceleration.x),
            float(msg.linear_acceleration.y),
            float(msg.linear_acceleration.z),
        )
        gyr = (
            float(msg.angular_velocity.x),
            float(msg.angular_velocity.y),
            float(msg.angular_velocity.z),
        )

        values = (stamp, *acc, *gyr)
        if not all(math.isfinite(v) for v in values):
            self.nonfinite_count += 1
        if stamp == 0.0:
            self.zero_stamp_count += 1

        self.stamps.append(stamp)
        self.acc.append(acc)
        self.gyr.append(gyr)

        if len(self.stamps) >= self.sample_count:
            self.report()
            rclpy.shutdown()

    def report(self):
        count = len(self.stamps)
        dts = [b - a for a, b in zip(self.stamps[:-1], self.stamps[1:])]
        positive_dts = [dt for dt in dts if dt > 0.0]
        nonpositive_dts = [dt for dt in dts if dt <= 0.0]

        acc_norms = [norm3(v) for v in self.acc]
        gyr_norms = [norm3(v) for v in self.gyr]
        gyro_integral_raw = [0.0, 0.0, 0.0]
        gyro_path_raw = 0.0
        for dt, gyr in zip(dts, self.gyr[:-1]):
            if dt <= 0.0:
                continue
            for axis in range(3):
                gyro_integral_raw[axis] += gyr[axis] * dt
            gyro_path_raw += norm3(gyr) * dt
        gyro_integral_raw_norm = norm3(gyro_integral_raw)

        duration = self.stamps[-1] - self.stamps[0] if count > 1 else 0.0
        freq = (len(positive_dts) / sum(positive_dts)) if positive_dts else float("nan")

        print("\n=== IMU check result ===")
        print("message type: sensor_msgs/msg/Imu")
        print("topic:", self.topic)
        print("samples:", count)
        print("stamp first:", self.stamps[0] if count else "n/a")
        print("stamp last:", self.stamps[-1] if count else "n/a")
        print("stamp duration sec:", duration)
        print("non-finite sample count:", self.nonfinite_count)
        print("zero stamp count:", self.zero_stamp_count)
        print("non-positive dt count:", len(nonpositive_dts))

        if dts:
            print("\n--- timestamp / frequency ---")
            print("frequency hz:", freq)
            print("dt min sec:", min(dts))
            print("dt mean sec:", statistics.fmean(dts))
            print("dt max sec:", max(dts))
            print("dt p95 sec:", percentile(dts, 0.95))
            print("dt p99 sec:", percentile(dts, 0.99))

        print("\n--- acceleration, expected unit: m/s^2 ---")
        print("acc mean xyz:", tuple(statistics.fmean(axis) for axis in zip(*self.acc)))
        print("acc norm mean:", statistics.fmean(acc_norms))
        print("acc norm std:", statistics.pstdev(acc_norms) if len(acc_norms) > 1 else 0.0)
        print("acc norm min:", min(acc_norms))
        print("acc norm max:", max(acc_norms))

        print("\n--- angular velocity, expected unit: rad/s ---")
        print("gyro mean xyz:", tuple(statistics.fmean(axis) for axis in zip(*self.gyr)))
        print("gyro norm mean:", statistics.fmean(gyr_norms))
        print("gyro norm std:", statistics.pstdev(gyr_norms) if len(gyr_norms) > 1 else 0.0)
        print("gyro norm min:", min(gyr_norms))
        print("gyro norm max:", max(gyr_norms))

        print("\n--- gyro unit cross-check ---")
        print("raw integral xyz:", tuple(gyro_integral_raw))
        print("if raw is rad/s: net rotation deg:", rad2deg(gyro_integral_raw_norm))
        print("if raw is rad/s: path rotation deg:", rad2deg(gyro_path_raw))
        print("if raw is deg/s: net rotation deg:", gyro_integral_raw_norm)
        print("if raw is deg/s: path rotation deg:", gyro_path_raw)

        print("\n--- quick judgement ---")
        if len(nonpositive_dts) == 0:
            print("OK: timestamps are strictly increasing in this sample.")
        else:
            print("BAD: timestamps have loop-back or repeated values.")

        if math.isfinite(freq) and freq >= 150.0:
            print("OK: IMU frequency is >= 150 Hz.")
        else:
            print("WARN: IMU frequency is below the recommended 150 Hz.")

        acc_mean = statistics.fmean(acc_norms)
        if 8.5 <= acc_mean <= 10.8:
            print("OK: acceleration norm looks like m/s^2 gravity scale.")
        elif 0.8 <= acc_mean <= 1.2:
            print("BAD: acceleration looks like g units. Convert to m/s^2.")
        else:
            print("WARN: acceleration norm is far from 9.8; check units, scale, or motion.")

        gyro_mean = statistics.fmean(gyr_norms)
        gyro_p95 = percentile(gyr_norms, 0.95)
        if gyro_mean > 3.0 or gyro_p95 > 8.0:
            print("WARN: gyro magnitude is very large if interpreted as rad/s.")
            print("      If the platform motion was normal vehicle/hand motion, this often means deg/s was published as rad/s.")
        elif gyro_mean < 0.2 and gyro_p95 < 1.5:
            print("OK: gyro magnitude is plausible for rad/s under gentle motion.")
        else:
            print("NOTE: gyro magnitude is ambiguous; use the integral numbers with known motion angle.")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/imu/data")
    parser.add_argument("--samples", type=int, default=1000)
    args = parser.parse_args(remove_ros_args()[1:])

    rclpy.init()
    node = ImuChecker(args.topic, args.samples)
    rclpy.spin(node)


if __name__ == "__main__":
    main()
