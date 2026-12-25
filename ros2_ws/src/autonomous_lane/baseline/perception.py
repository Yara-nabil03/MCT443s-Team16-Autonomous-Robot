from math import isfinite, inf, nan
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import Image,LaserScan
from geometry_msgs.msg import PointStamped
from vision import observe

class Perception(Node):
    def __init__(self):
        super().__init__('road_perception')
        self.lane=self.create_publisher(PointStamped,'/road/lane',10)
        self.front=self.create_publisher(PointStamped,'/road/front',10)
        self.create_subscription(Image,'/lane_camera/image',self.camera,qos)
        self.create_subscription(LaserScan,'/front_center/scan',self.scan,qos)

    def camera(self,img):
        msg=PointStamped()
        msg.header=img.header
        error,valid=observe(img)
        msg.point.x=error
        msg.point.y=float(valid)
        self.lane.publish(msg)

    def scan(self,scan):
        values=[v for i,v in enumerate(scan.ranges)
                if abs(scan.angle_min+i*scan.angle_increment)<=0.07]
        valid=[v for v in values if scan.range_min<=v<=scan.range_max]
        msg=PointStamped()
        msg.header=scan.header
        msg.point.x=min(valid) if valid else (inf if any(v==inf for v in values) else nan)
        self.front.publish(msg)

if __name__=='__main__':
    rclpy.init()
    node=Perception()
    try: rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException): pass
    finally: node.destroy_node()
