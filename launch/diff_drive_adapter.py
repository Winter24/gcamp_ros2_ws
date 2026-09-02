#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformBroadcaster


WHEEL_SEPARATION = 0.297
WHEEL_RADIUS = 0.033


def wheel_angular_velocities(
        linear, angular, wheel_separation=WHEEL_SEPARATION,
        wheel_radius=WHEEL_RADIUS):
    half_turn = angular * wheel_separation / 2.0
    return (
        (linear - half_turn) / wheel_radius,
        (linear + half_turn) / wheel_radius,
    )


def integrate_pose(
        x, y, yaw, left_delta, right_delta,
        wheel_separation=WHEEL_SEPARATION, wheel_radius=WHEEL_RADIUS):
    left_distance = left_delta * wheel_radius
    right_distance = right_delta * wheel_radius
    distance = (left_distance + right_distance) / 2.0
    yaw_delta = (right_distance - left_distance) / wheel_separation
    heading = yaw + yaw_delta / 2.0
    x += distance * math.cos(heading)
    y += distance * math.sin(heading)
    yaw = math.atan2(math.sin(yaw + yaw_delta), math.cos(yaw + yaw_delta))
    return x, y, yaw


class DiffDriveAdapter(Node):
    def __init__(self):
        super().__init__('diff_drive_adapter')
        self.command_publisher = self.create_publisher(
            Float64MultiArray,
            '/wheel_velocity_controller/commands',
            10,
        )
        self.odom_publisher = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self.command_callback, 10)
        self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10)
        self.create_timer(0.1, self.stop_on_timeout)

        self.last_command_time = None
        self.stopped = True
        self.previous_positions = None
        self.previous_stamp = None
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

    def publish_wheel_command(self, left, right):
        message = Float64MultiArray()
        message.data = [left, right]
        self.command_publisher.publish(message)

    def command_callback(self, message):
        left, right = wheel_angular_velocities(
            message.linear.x, message.angular.z)
        self.publish_wheel_command(left, right)
        self.last_command_time = self.get_clock().now()
        self.stopped = False

    def stop_on_timeout(self):
        if self.last_command_time is None or self.stopped:
            return
        age = (self.get_clock().now() - self.last_command_time).nanoseconds
        if age > 500_000_000:
            self.publish_wheel_command(0.0, 0.0)
            self.stopped = True

    def joint_state_callback(self, message):
        try:
            left_index = message.name.index('left_wheel_joint')
            right_index = message.name.index('right_wheel_joint')
            positions = (message.position[left_index], message.position[right_index])
        except (ValueError, IndexError):
            return

        stamp = rclpy.time.Time.from_msg(message.header.stamp)
        if self.previous_positions is None:
            self.previous_positions = positions
            self.previous_stamp = stamp
            return

        left_delta = positions[0] - self.previous_positions[0]
        right_delta = positions[1] - self.previous_positions[1]
        duration = (stamp - self.previous_stamp).nanoseconds / 1e9
        self.previous_positions = positions
        self.previous_stamp = stamp
        self.x, self.y, self.yaw = integrate_pose(
            self.x, self.y, self.yaw, left_delta, right_delta)
        self.publish_odometry(message.header.stamp, duration, left_delta, right_delta)

    def publish_odometry(self, stamp, duration, left_delta, right_delta):
        quaternion_z = math.sin(self.yaw / 2.0)
        quaternion_w = math.cos(self.yaw / 2.0)
        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.header.frame_id = 'odom'
        odometry.child_frame_id = 'base_link'
        odometry.pose.pose.position.x = self.x
        odometry.pose.pose.position.y = self.y
        odometry.pose.pose.orientation.z = quaternion_z
        odometry.pose.pose.orientation.w = quaternion_w
        if duration > 0.0:
            left_distance = left_delta * WHEEL_RADIUS
            right_distance = right_delta * WHEEL_RADIUS
            odometry.twist.twist.linear.x = (
                left_distance + right_distance) / (2.0 * duration)
            odometry.twist.twist.angular.z = (
                right_distance - left_distance) / (WHEEL_SEPARATION * duration)
        self.odom_publisher.publish(odometry)

        transform = TransformStamped()
        transform.header = odometry.header
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation.z = quaternion_z
        transform.transform.rotation.w = quaternion_w
        self.tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = DiffDriveAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
