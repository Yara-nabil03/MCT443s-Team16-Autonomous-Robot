"""ROS 2 Jazzy USB-serial hardware bridge for the MCT443s ESP32 low-level controller.

Replaces Gazebo + ros_gz_bridge on the real Raspberry Pi 4:
  Subscribes:
    /cmd_vel             (geometry_msgs/msg/Twist) -> sends V,v,w*CS to ESP32
  Publishes:
    /odom                (nav_msgs/msg/Odometry)   <- fused ESP32 encoder + IMU pose
    /imu/data            (sensor_msgs/msg/Imu)     <- ESP32 MPU-6050 yaw & gyro Z
    /front_center/scan   (sensor_msgs/msg/LaserScan) <- ESP32 front ultrasonic
  Services:
    /reset_esp32_odom    (std_srvs/srv/Trigger)    -> sends R*CS to zero ESP32 pose
"""

from math import cos, inf, isfinite, sin
from os import environ
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32
from std_srvs.srv import Trigger

try:
    import serial
except ImportError as exc:
    raise SystemExit(
        "pyserial is not installed. Run: sudo apt install python3-serial"
    ) from exc


def xor_checksum(payload: str) -> int:
    cs = 0
    for ch in payload.encode("ascii"):
        cs ^= ch
    return cs


def make_frame(payload: str) -> bytes:
    return f"{payload}*{xor_checksum(payload):02X}\n".encode("ascii")


class Esp32Bridge(Node):
    def __init__(self):
        super().__init__("esp32_hardware_bridge")

        self.port = self.declare_parameter(
            "serial_port", environ.get("ESP32_PORT", "/dev/ttyUSB0")
        ).value
        self.baud = int(
            self.declare_parameter(
                "baud_rate", int(environ.get("ESP32_BAUD", "115200"))
            ).value
        )
        self.cmd_timeout_s = float(
            self.declare_parameter("cmd_timeout_s", 0.35).value
        )

        self.odom_pub = self.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
        self.imu_pub = self.create_publisher(Imu, "/imu/data", qos_profile_sensor_data)
        self.scan_pub = self.create_publisher(
            LaserScan, "/front_center/scan", qos_profile_sensor_data
        )
        self.bat_pub = self.create_publisher(Float32, "/esp32/battery_v", 10)

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.create_service(Trigger, "/reset_esp32_odom", self.on_reset_odom)

        self.ser = None
        self.rx_buf = bytearray()
        self.last_connect_attempt = 0.0
        self.last_ros_rx = 0.0
        self.last_ros_on_sent = 0.0
        self.last_cmd_time = 0.0
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_fault_log = 0.0

        self.try_connect()
        self.create_timer(0.02, self.poll_serial)   # 50 Hz RX drain
        self.create_timer(0.05, self.send_cmd_tick) # 20 Hz TX command refresh

    def try_connect(self):
        now = monotonic()
        if now - self.last_connect_attempt < 1.5:
            return
        self.last_connect_attempt = now
        try:
            ser = serial.Serial()
            ser.port = self.port
            ser.baudrate = self.baud
            ser.dtr = False
            ser.rts = False
            ser.timeout = 0.0
            ser.write_timeout = 0.05
            ser.open()
            self.ser = ser
            self.ser.reset_input_buffer()
            self.ser.write(b"ROS_ON\n")
            self.ser.write(make_frame("R"))
            self.get_logger().info(
                f"Connected to ESP32 on {self.port} @ {self.baud} baud (ROS stream enabled)"
            )
        except Exception as exc:
            self.ser = None
            self.get_logger().warn(f"Waiting for ESP32 on {self.port}: {exc}")

    def write_bytes(self, data: bytes):
        if self.ser is None:
            return
        try:
            self.ser.write(data)
        except Exception as exc:
            self.get_logger().error(f"Serial write error: {exc}")
            self.close_serial()

    def close_serial(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def on_cmd_vel(self, msg: Twist):
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        if not (isfinite(v) and isfinite(w)):
            return
        self.cmd_v = max(-0.64, min(0.64, v))
        self.cmd_w = max(-2.50, min(2.50, w))
        self.last_cmd_time = monotonic()

    def on_reset_odom(self, _req, res):
        if self.ser is None:
            res.success = False
            res.message = "ESP32 not connected"
            return res
        self.write_bytes(make_frame("R"))
        self.write_bytes(b"ROS_ON\n")
        res.success = True
        res.message = "ESP32 odometry reset"
        return res

    def send_cmd_tick(self):
        if self.ser is None:
            self.try_connect()
            return
        now = monotonic()
        # Re-request ROS stream every 1 s until ESP32 finishes boot + 3 s IMU cal
        if now - self.last_ros_rx > 1.0 and now - self.last_ros_on_sent > 1.0:
            self.last_ros_on_sent = now
            self.write_bytes(b"ROS_ON\n")
        if (now - self.last_cmd_time) > self.cmd_timeout_s:
            v, w = 0.0, 0.0
        else:
            v, w = self.cmd_v, self.cmd_w
        self.write_bytes(make_frame(f"V,{v:.3f},{w:.3f}"))

    def poll_serial(self):
        if self.ser is None:
            return
        try:
            avail = self.ser.in_waiting
            if avail > 0:
                self.rx_buf.extend(self.ser.read(avail))
        except Exception as exc:
            self.get_logger().error(f"Serial read error: {exc}")
            self.close_serial()
            return

        while b"\n" in self.rx_buf:
            idx = self.rx_buf.index(b"\n")
            raw = bytes(self.rx_buf[:idx]).decode("ascii", errors="ignore").strip()
            del self.rx_buf[: idx + 1]
            if raw.startswith("ROS,"):
                self.handle_ros_frame(raw)
            elif raw.startswith(("[INIT]", "[CAL]", "[FAULT]", "[STATE]")):
                self.get_logger().info(f"ESP32: {raw}")

    def handle_ros_frame(self, line: str):
        if "*" not in line:
            return
        payload, cs_hex = line.rsplit("*", 1)
        try:
            expected = int(cs_hex, 16)
        except ValueError:
            return
        if xor_checksum(payload) != expected:
            return

        parts = payload.split(",")
        if len(parts) != 11:
            return
        try:
            x = float(parts[1])
            y = float(parts[2])
            theta = float(parts[3])
            v_meas = float(parts[4])
            w_meas = float(parts[5])
            gz = float(parts[6])
            us_m = float(parts[7])
            bat_v = float(parts[8])
            i2c_fault = int(parts[9])
            trk_fault = int(parts[10])
        except ValueError:
            return

        now_msg = self.get_clock().now().to_msg()
        self.last_ros_rx = monotonic()
        qz = sin(0.5 * theta)
        qw = cos(0.5 * theta)

        # 1. Publish /odom
        odom = Odometry()
        odom.header.stamp = now_msg
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v_meas
        odom.twist.twist.angular.z = w_meas
        self.odom_pub.publish(odom)

        # 2. Publish /imu/data
        imu = Imu()
        imu.header.stamp = now_msg
        imu.header.frame_id = "imu_link"
        imu.orientation.z = qz
        imu.orientation.w = qw
        imu.angular_velocity.z = gz
        self.imu_pub.publish(imu)

        # 3. Publish /front_center/scan (9-ray narrow cone matching perception.py)
        scan = LaserScan()
        scan.header.stamp = now_msg
        scan.header.frame_id = "ultramiddle_Link"
        scan.angle_min = -0.13
        scan.angle_max = 0.13
        scan.angle_increment = (0.13 - (-0.13)) / 8.0
        scan.range_min = 0.05
        scan.range_max = 3.0
        val = inf if us_m >= 3.0 else us_m
        scan.ranges = [val] * 9
        self.scan_pub.publish(scan)

        bat_msg = Float32()
        bat_msg.data = bat_v
        self.bat_pub.publish(bat_msg)

        if (i2c_fault or trk_fault) and (monotonic() - self.last_fault_log > 2.0):
            self.last_fault_log = monotonic()
            self.get_logger().warn(
                f"ESP32 fault flags: i2c={i2c_fault} tracking={trk_fault} bat={bat_v:.2f}V"
            )

    def stop_robot(self):
        self.write_bytes(make_frame("S"))
        self.close_serial()


def main():
    rclpy.init()
    node = Esp32Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
