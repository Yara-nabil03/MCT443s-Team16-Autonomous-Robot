#!/usr/bin/env python3
"""Direct V4L2 Unicam camera node for Raspberry Pi 4 + OV5647 (5MP Rev 1.3).

Bypasses broken libcamera IPA on Ubuntu 24.04 + ROS 2 Jazzy by streaming the
OV5647 native 10-bit packed Bayer format (pGAA / SGBRG10_1X10) straight from
/dev/video0 via v4l2-ctl, unpacking to 8-bit BGR in NumPy/OpenCV, applying
gentle auto-brightness + white balance, and publishing:
  - /lane_camera/image            (sensor_msgs/msg/Image, encoding=bgr8)
  - /lane_camera/image/compressed (sensor_msgs/msg/CompressedImage, jpeg)
"""

import os
import subprocess
import threading

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


def read_exact(stream, n: int):
    buf = bytearray()
    while len(buf) < n:
        chunk = stream.read(n - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return buf


class PiCameraNode(Node):
    def __init__(self):
        super().__init__("pi_camera_node")

        self.device = self.declare_parameter(
            "device", os.environ.get("CAM_DEVICE", "/dev/video0")
        ).value
        self.src_w = int(self.declare_parameter("src_width", 640).value)
        self.src_h = int(self.declare_parameter("src_height", 480).value)
        self.out_w = int(self.declare_parameter("width", 320).value)
        self.out_h = int(self.declare_parameter("height", 240).value)
        self.auto_gain = (
            os.environ.get("CAM_AUTO_GAIN", "1").lower() in ("1", "true", "yes")
        )
        self.jpeg_quality = int(self.declare_parameter("jpeg_quality", 70).value)
        self.publish_every = max(
            1, int(self.declare_parameter("publish_every", 2).value)
        )  # 30 fps / 2 = ~15 Hz

        self.row_bytes = (self.src_w * 5) // 4  # 800 bytes/row for 640 px pGAA
        self.frame_bytes = self.row_bytes * self.src_h  # 384,000 bytes/frame

        self.raw_pub = self.create_publisher(
            Image, "/lane_camera/image", qos_profile_sensor_data
        )
        self.comp_pub = self.create_publisher(
            CompressedImage, "/lane_camera/image/compressed", qos_profile_sensor_data
        )

        # Raise OV5647 hardware exposure/analogue gain gently if subdev exists
        self._try_configure_sensor_exposure()

        cmd = [
            "v4l2-ctl",
            "-d",
            self.device,
            f"--set-fmt-video=width={self.src_w},height={self.src_h},pixelformat=pGAA",
            "--stream-mmap",
            "--stream-to=-",
        ]
        self.proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            bufsize=self.frame_bytes * 2,
        )
        self.running = True
        self.smooth_gain = 1.0
        self.thread = threading.Thread(target=self._capture_loop, daemon=True)
        self.thread.start()
        self.get_logger().info(
            f"Streaming OV5647 pGAA {self.src_w}x{self.src_h} from {self.device} -> "
            f"{self.out_w}x{self.out_h} bgr8 on /lane_camera/image (+ /compressed)"
        )

    def _try_configure_sensor_exposure(self):
        for subdev in ("/dev/v4l-subdev0", "/dev/v4l-subdev1"):
            if os.path.exists(subdev):
                subprocess.run(
                    [
                        "v4l2-ctl",
                        "-d",
                        subdev,
                        "--set-ctrl=exposure=900,analogue_gain=128",
                    ],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )

    def _capture_loop(self):
        frame_idx = 0
        try:
            while self.running and rclpy.ok():
                raw = read_exact(self.proc.stdout, self.frame_bytes)
                if raw is None:
                    self.get_logger().error("v4l2-ctl camera stream ended unexpectedly")
                    break

                frame_idx += 1
                if (frame_idx % self.publish_every) != 0:
                    continue

                # Unpack CSI-2 RAW10 packed (pGAA / SGBRG10): keep top 8 MSBs of each 4 px / 5 bytes
                bayer8 = (
                    np.frombuffer(raw, dtype=np.uint8)
                    .reshape(self.src_h, self.src_w // 4, 5)[:, :, :4]
                    .reshape(self.src_h, self.src_w)
                )
                bgr = cv2.cvtColor(bayer8, cv2.COLOR_BAYER_GB2BGR)

                if self.auto_gain:
                    # Smooth software auto-exposure targeting 75th-percentile floor brightness ~175
                    sample = bgr[::8, ::8]
                    p75 = float(np.percentile(sample, 75))
                    if p75 > 3.0:
                        target_gain = max(1.0, min(10.0, 175.0 / p75))
                        self.smooth_gain = 0.85 * self.smooth_gain + 0.15 * target_gain
                        bgr = np.clip(
                            bgr.astype(np.float32) * self.smooth_gain, 0, 255
                        ).astype(np.uint8)

                if bgr.shape[1] != self.out_w or bgr.shape[0] != self.out_h:
                    bgr = cv2.resize(
                        bgr, (self.out_w, self.out_h), interpolation=cv2.INTER_AREA
                    )

                stamp = self.get_clock().now().to_msg()

                img_msg = Image()
                img_msg.header.stamp = stamp
                img_msg.header.frame_id = "camera_link"
                img_msg.height = self.out_h
                img_msg.width = self.out_w
                img_msg.encoding = "bgr8"
                img_msg.is_bigendian = 0
                img_msg.step = self.out_w * 3
                img_msg.data = bgr.tobytes()
                self.raw_pub.publish(img_msg)

                ok, jpg = cv2.imencode(
                    ".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality]
                )
                if ok:
                    cmsg = CompressedImage()
                    cmsg.header.stamp = stamp
                    cmsg.header.frame_id = "camera_link"
                    cmsg.format = "jpeg"
                    cmsg.data = jpg.tobytes()
                    self.comp_pub.publish(cmsg)
        except Exception as exc:
            self.get_logger().error(f"Camera loop error: {exc}")

    def close(self):
        self.running = False
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.proc.kill()


def main():
    rclpy.init()
    node = PiCameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
