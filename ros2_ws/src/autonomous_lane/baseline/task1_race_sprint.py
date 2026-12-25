from math import atan2, cos, sin, isfinite
from os import environ

TOP_SPEED = float(environ.get("RACE_SPEED", "0.80"))
ACCEL = float(environ.get("RACE_ACCEL", "0.5"))
LAUNCH_ACCEL = float(environ.get("LAUNCH_ACCEL", "0.5"))
if not all(isfinite(v) and v > 0 for v in (TOP_SPEED, ACCEL, LAUNCH_ACCEL)):
    raise SystemExit("RACE_SPEED and RACE_ACCEL must be positive numbers.")
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu

from lane_follow_fast import LaneFollowTest


class BalancedRun(LaneFollowTest):
    def __init__(self):
        super().__init__()
        self.odom_start = None
        self.x_est = 0.28
        self.sim_time = None
        self.frame_time = None
        self.imu_time = None
        self.last_odom_wall = float("-inf")
        self.heading = None
        self.start_heading = None
        self.previous_tick = None
        self.speed = 0.0
        self.finish_stretch = False
        self.image_valid = False
        self.finish_speed = None
        self.crossing_time = None
        self.braking = False
        self.done = False
        self.start_sim = None
        self.start_wall = None
        self.create_subscription(
            Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(
            Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)

    @staticmethod
    def timestamp(msg):
        stamp = msg.header.stamp
        return stamp.sec + stamp.nanosec * 1e-9

    def on_image(self, image):
        super().on_image(image)
        self.frame_time = self.timestamp(image)

    def on_odom(self, msg):
        x = msg.pose.pose.position.x
        if self.odom_start is None:
            self.odom_start = x
        self.x_est = 0.28 + x - self.odom_start
        self.sim_time = self.timestamp(msg)
        self.last_odom_wall = monotonic()

    def on_imu(self, msg):
        q = msg.orientation
        self.heading = atan2(2 * (q.w*q.z + q.x*q.y),
                             1 - 2 * (q.y*q.y + q.z*q.z))
        if self.start_heading is None:
            self.start_heading = self.heading
        self.imu_time = self.timestamp(msg)

    def send_command(self):
        now = monotonic()
        dt = 0.0
        if self.sim_time is not None and self.previous_tick is not None:
            dt = max(0.0, min(0.2, self.sim_time - self.previous_tick))
        self.previous_tick = self.sim_time
        target = 0.0
        cmd = Twist()

        if self.sim_time is None or now - self.last_odom_wall > 5:
            status = "Waiting for odometry"
        elif self.x_est >= 10.15 or self.braking:
            self.braking = True
            target = max(0.0, self.speed - 3.8 * dt)
            self.done = target == 0.0
            status = "Stopped beyond finish" if self.done else "Braking beyond finish"
        elif self.imu_time is None or self.sim_time - self.imu_time > 0.5:
            status = "Waiting for IMU"
        elif not self.finish_stretch and (
                self.frame_time is None or self.sim_time - self.frame_time > 0.35):
            status = "Waiting for camera"
        elif not self.finish_stretch and not self.image_valid:
            status = "Waiting for a valid camera image"
        elif self.finish_stretch or (self.x_est >= 8.9 and self.error is None):
            self.finish_stretch = True
            angle = self.start_heading - self.heading
            cmd.angular.z = max(-0.25, min(0.25, 1.5 * atan2(sin(angle), cos(angle))))
            if self.finish_speed is None:
                self.finish_speed = min(TOP_SPEED, max(self.speed, 0.65))
            target = self.finish_speed
            status = "IMU finish stretch"
        elif self.error is None:
            status = "Waiting for both tape boundaries"
        else:
            error = abs(self.error)
            target = max(0.20, 1.50 - 0.20 * max(0.0, error - 2.0))
            # Apply the extra speed only when the camera sees a centered car.
            boost = min(1.0, max(0.0, (3.0 - error) / 2.0))
            target = min(TOP_SPEED, target + max(0.0, TOP_SPEED - 1.50) * boost)
            if error > 6:
                target = 0.08
                cmd.angular.z = -0.35 if self.error > 0 else 0.35
            elif error > 1:
                cmd.angular.z = -0.006 * self.error
            status = f"Camera driving | error {self.error:+.1f} px"

        if target == 0:
            self.speed = 0.0
        elif target > self.speed:
            acceleration = min(LAUNCH_ACCEL, ACCEL) if self.speed < 0.3 else ACCEL
            self.speed = min(target, self.speed + acceleration * dt)
        else:
            deceleration = 3.8 if self.braking else 1.0
            self.speed = max(target, self.speed - deceleration * dt)

        if self.x_est >= 10.0 and self.crossing_time is None and self.start_sim is not None:
            self.crossing_time = self.sim_time - self.start_sim
            self.get_logger().info(
                f"FINISH LINE | estimated crossing time {self.crossing_time:.2f} simulated seconds")
        cmd.linear.x = self.speed
        self.drive.publish(cmd)
        if self.speed > 0 and self.start_sim is None:
            self.start_sim = self.sim_time
            self.start_wall = now
        if now >= self.next_status or self.done:
            self.get_logger().info(
                f"{status} | estimated x {self.x_est:.2f} m | "
                f"speed command {self.speed:.2f} m/s")
            self.next_status = now + 2.0


rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
node = BalancedRun()
try:
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.2)
except KeyboardInterrupt:
    pass
finally:
    node.stop()
    if node.start_sim is not None:
        print(f"Run duration: {node.sim_time - node.start_sim:.1f} simulated seconds"
              f" | {monotonic() - node.start_wall:.1f} real seconds")
    node.destroy_node()
    rclpy.shutdown()
