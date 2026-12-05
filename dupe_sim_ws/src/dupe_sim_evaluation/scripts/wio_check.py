#!/usr/bin/env python3
"""Diagnose the elevation mapper's height drift: compare the IMU's attitude with the truth.

Prints, every 2 s of sim time, the IMU's roll / pitch / yaw next to the ground truth's, and
the robot's height change integrated four ways from the wheel speed:
  imu      dz = -sin(pitch_imu) * v dt          (what elevation_mapper.py does)
  imu_inv  same with the IMU quaternion inverted (if Gazebo reports world->body)
  -imu     same with the pitch sign flipped
  gt       same with the true pitch            (isolates wheel-speed errors)
next to the true height change. The column that follows `true` is the right convention.

  terminal 1:  ros2 launch dupe_sim_gazebo sim.launch.py scenario:=terrain_dry headless:=true
  terminal 2:  ros2 run dupe_sim_evaluation wio_check.py
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def rpy(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


class WioCheck(Node):
    def __init__(self):
        super().__init__("wio_check", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.imu = None
        self.gt = None
        self.z = {"imu": 0.0, "imu_inv": 0.0, "-imu": 0.0, "gt": 0.0}
        self.z0 = None
        self.t_last = None
        self.next_print = 0.0
        self.create_subscription(Imu, "/ugv_01/imu", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/dupe_sim/ground_truth/ugv_01/odom", self.on_gt, 50)
        self.create_subscription(Odometry, "/ugv_01/odom", self.on_odom, 50)
        print("    t |  IMU roll pitch   yaw |  GT roll pitch   yaw |   v  | height change cm: "
              "true    imu imu_inv   -imu     gt")

    def on_imu(self, m):
        q = m.orientation
        self.imu = (q.x, q.y, q.z, q.w)

    def on_gt(self, m):
        q = m.pose.pose.orientation
        self.gt = (m.pose.pose.position.z, (q.x, q.y, q.z, q.w))

    def on_odom(self, m):
        if self.imu is None or self.gt is None:
            return
        t = stamp(m)
        if t < 1.0:
            return
        if self.z0 is None:
            self.z0, self.t_last = self.gt[0], t
            return
        dt = min(max(t - self.t_last, 0.0), 0.1)
        self.t_last = t
        v = m.twist.twist.linear.x
        x, y, z, w = self.imu
        p_imu = rpy(x, y, z, w)[1]
        p_inv = rpy(-x, -y, -z, w)[1]
        p_gt = rpy(*self.gt[1])[1]
        for k, p in (("imu", p_imu), ("imu_inv", p_inv), ("-imu", -p_imu), ("gt", p_gt)):
            self.z[k] += -math.sin(p) * v * dt
        if t >= self.next_print:
            self.next_print = t + 2.0
            ir, ip, iy = (math.degrees(a) for a in rpy(x, y, z, w))
            gr, gp, gy = (math.degrees(a) for a in rpy(*self.gt[1]))
            true = (self.gt[0] - self.z0) * 100
            print(f"{t:5.1f} | {ir:6.1f} {ip:6.1f} {iy:6.1f} | {gr:6.1f} {gp:6.1f} {gy:6.1f} | "
                  f"{v:4.2f} |              {true:+6.1f} {self.z['imu'] * 100:+6.1f} "
                  f"{self.z['imu_inv'] * 100:+6.1f} {self.z['-imu'] * 100:+6.1f} "
                  f"{self.z['gt'] * 100:+6.1f}")


def main():
    rclpy.init()
    node = WioCheck()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
