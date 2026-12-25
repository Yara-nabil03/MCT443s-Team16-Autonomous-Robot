#!/usr/bin/env python3
"""Slow camera-based lane-following test for the lane_task1 Gazebo world."""

from math import isfinite
from vision import observe
from time import monotonic, sleep

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image


class LaneFollowTest(Node):
    def __init__(self):
        super().__init__('lane_follow_test')
        self.drive = self.create_publisher(Twist, '/cmd_vel', 10)
        self.camera = self.create_subscription(
            Image, '/lane_camera/image', self.on_image, qos_profile_sensor_data
        )
        self.last_frame = float('-inf')
        self.error = None
        self.next_status = 0.0
        self.timer = self.create_timer(0.1, self.send_command)
        self.get_logger().info('Controller started. Press Ctrl+C to stop the robot.')

    def on_image(self, image):
        error, self.image_valid = observe(image)
        self.error = error if isfinite(error) else None
        self.last_frame = monotonic()

    def send_command(self):
        command = Twist()
        now = monotonic()
        if self.drive.get_subscription_count() == 0:
            status = 'Waiting for the /cmd_vel drive bridge'
        elif now - self.last_frame >= 3.0:
            status = 'Waiting for camera frames on /lane_camera/image'
        elif self.error is None:
            status = 'Waiting for both tape boundaries'
        else:
            command.linear.x = 0.02 if abs(self.error) > 6.0 else (0.40 if abs(self.error) <= 2.0 else 0.12)
            if abs(self.error) > 1.0:
                command.angular.z = max(-0.25, min(0.25, -0.006 * self.error))
            if abs(self.error) > 6.0:
                command.angular.z = -0.35 if self.error > 0 else 0.35
            status = (
                f'Driving | Lane error: {self.error:+.1f} px | '
                f'Turn: {command.angular.z:+.3f} rad/s'
            )

        self.drive.publish(command)
        if now >= self.next_status:
            self.get_logger().info(status)
            self.next_status = now + 1.0

    def stop(self):
        for _ in range(3):
            self.drive.publish(Twist())
            sleep(0.1)
        self.get_logger().info('Stop command sent.')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = LaneFollowTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
