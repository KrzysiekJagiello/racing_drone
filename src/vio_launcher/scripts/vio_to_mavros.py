#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped

class VioToMavros(Node):
    def __init__(self):
        super().__init__("vio_to_mavros")
        # at the IMU rate (~1 kHz) ArduPilot dates vision messages by the queued link bytes and takes them as ~100 ms old;
        # new visual information only comes with camera frames (30 Hz), and the EKF takes at most 50 Hz
        self.declare_parameter("rate_hz", 50.0)
        self.min_dt = 1.0 / self.get_parameter("rate_hz").value
        self.last = None
        self.pub = self.create_publisher(PoseStamped, "/mavros/vision_pose/pose", 10)
        self.create_subscription(Odometry, "/ov_msckf/odomimu", self.cb, qos_profile_sensor_data)

    def cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last is not None and 0 <= t - self.last < self.min_dt:
            return
        self.last = t
        o = PoseStamped()
        o.header.stamp = m.header.stamp
        o.header.frame_id = "map"
        o.pose.position = m.pose.pose.position
        q = m.pose.pose.orientation
        o.pose.orientation.x = q.w
        o.pose.orientation.y = q.z
        o.pose.orientation.z = -q.y
        o.pose.orientation.w = -q.x
        self.pub.publish(o)

def main():
    rclpy.init()
    rclpy.spin(VioToMavros())

if __name__ == "__main__":
    main()
