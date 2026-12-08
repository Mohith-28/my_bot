#!/usr/bin/env python3
"""Republish Gazebo's wheel odometry with a realistic covariance.

Gazebo's DiffDrive publishes /odom with an all-zero covariance, which an EKF reads as
"perfectly certain". Real diff-drive controllers (for example ros2_control's
diff_drive_controller) publish configured covariances instead; this node does the same.

  in   /odom          nav_msgs/Odometry (zero covariance)
  out  /wheel/odom    nav_msgs/Odometry (covariance from parameters)
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


def diag6(values):
    """6x6 row-major covariance matrix with the given diagonal."""
    m = [0.0] * 36
    for i, v in enumerate(values):
        m[i * 7] = float(v)
    return m


class WheelOdomCovariance(Node):
    def __init__(self):
        super().__init__('wheel_odom_covariance')
        # Variances (stddev squared), order x, y, z, roll, pitch, yaw.
        # Pose drifts without bound, so it gets large values (the EKF fuses only twist).
        pose = self.declare_parameter(
            'pose_covariance_diagonal', [0.01, 0.01, 1e6, 1e6, 1e6, 0.1]).value
        # vx is good (about 1 cm/s), vy is ~0 because a diff-drive robot can't slide sideways,
        # vyaw is the least trusted, because wheel slip shows up there first.
        twist = self.declare_parameter(
            'twist_covariance_diagonal', [1e-4, 1e-6, 1e6, 1e6, 1e6, 2.5e-3]).value
        self.pose_cov = diag6(pose)
        self.twist_cov = diag6(twist)
        self.pub = self.create_publisher(Odometry, 'wheel/odom', 10)
        self.create_subscription(Odometry, 'odom', self.callback, 10)

    def callback(self, msg):
        msg.pose.covariance = self.pose_cov
        msg.twist.covariance = self.twist_cov
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = WheelOdomCovariance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
