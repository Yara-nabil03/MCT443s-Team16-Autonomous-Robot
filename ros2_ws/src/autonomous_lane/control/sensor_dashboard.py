#!/usr/bin/env python3
"""Live read-only camera/IMU/range/odometry/command display. No ground truth."""
import json
import sys
from math import atan2, cos, sin, degrees, isfinite
from time import monotonic
from types import SimpleNamespace
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import CompressedImage, Image, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PointStamped, Twist
from std_msgs.msg import String
from vision import CAMERA_FLIP, observe_details


def yaw(q):
    return atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def fmt(value, suffix='', precision=2):
    if value is None: return '--'
    if not isfinite(value): return 'No return' if value>0 else 'Invalid'
    return f'{value:+.{precision}f}{suffix}'


class Dashboard(Node):
    def __init__(self, task, use_compressed=False):
        super().__init__('sensor_dashboard')
        self.task=task
        self.data={}
        self.received={}
        self.origin=None
        self.heading0=None
        self.frame=None
        self.details=None
        self.closed=False
        if use_compressed:
            self.create_subscription(CompressedImage,'/lane_camera/image/compressed',self.compressed_image,qos)
        else:
            self.create_subscription(Image,'/lane_camera/image',self.image,qos)
        self.create_subscription(Imu,'/imu/data',self.imu,qos)
        self.create_subscription(Odometry,'/odom',self.odom,qos)
        self.create_subscription(Twist,'/cmd_vel',lambda m:self.set('cmd',(m.linear.x,m.angular.z)),qos)
        self.create_subscription(String,'/demo/controller_status',self.status,qos)
        if task==2:
            self.create_subscription(PointStamped,'/road/front',lambda m:self.set('range',m.point.x),qos)
            self.create_subscription(PointStamped,'/road/lane',lambda m:self.set('lane',(m.point.x,m.point.y)),qos)
        self.window=f'Task {task} | Live ROS 2 sensors (Q to close)'
        cv2.namedWindow(self.window,cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.window,960,570)
        self.create_timer(.15,self.draw)

    def set(self,key,val):
        self.data[key]=val
        self.received[key]=monotonic()

    def fresh(self,key):
        return monotonic()-self.received.get(key,-float('inf'))<2.5

    def get(self,key,default=None):
        return self.data.get(key,default) if self.fresh(key) else default

    def status(self,msg):
        try: self.set('status',json.loads(msg.data))
        except (ValueError,TypeError): pass

    def imu(self,msg):
        angle=yaw(msg.orientation)
        if self.heading0 is None: self.heading0=angle
        self.set('imu',(angle,atan2(sin(angle-self.heading0),cos(angle-self.heading0))))

    def odom(self,msg):
        p=msg.pose.pose
        a=yaw(p.orientation)
        if self.origin is None: self.origin=(p.position.x,p.position.y,a)
        ox,oy,oa=self.origin
        dx,dy=p.position.x-ox,p.position.y-oy
        self.set('odom',(.28+cos(oa)*dx+sin(oa)*dy,-sin(oa)*dx+cos(oa)*dy,atan2(sin(a-oa),cos(a-oa))))
        self.set('speed',msg.twist.twist.linear.x)

    def image(self,msg):
        h,w=msg.height,msg.width
        enc=msg.encoding
        if enc in ('rgb8','bgr8') and msg.step>=3*w and len(msg.data)>=msg.step*h:
            frame=np.frombuffer(bytes(msg.data),dtype=np.uint8,count=msg.step*h).reshape(h,msg.step)[:,:w*3].reshape(h,w,3).copy()
            if enc=='rgb8': frame=cv2.cvtColor(frame,cv2.COLOR_RGB2BGR)
        elif enc in ('rgba8','bgra8') and msg.step>=4*w and len(msg.data)>=msg.step*h:
            frame=np.frombuffer(bytes(msg.data),dtype=np.uint8,count=msg.step*h).reshape(h,msg.step)[:,:w*4].reshape(h,w,4).copy()
            frame=cv2.cvtColor(frame,cv2.COLOR_RGBA2BGR if enc=='rgba8' else cv2.COLOR_BGRA2BGR)
        elif enc=='mono8' and msg.step>=w and len(msg.data)>=msg.step*h:
            gray=np.frombuffer(bytes(msg.data),dtype=np.uint8,count=msg.step*h).reshape(h,msg.step)[:,:w].copy()
            frame=cv2.cvtColor(gray,cv2.COLOR_GRAY2BGR)
        elif enc in ('yuv422_yuy2','yuyv') and msg.step>=2*w and len(msg.data)>=msg.step*h:
            yuyv=np.frombuffer(bytes(msg.data),dtype=np.uint8,count=msg.step*h).reshape(h,msg.step)[:,:w*2].reshape(h,w,2).copy()
            frame=cv2.cvtColor(yuyv,cv2.COLOR_YUV2BGR_YUY2)
        else:
            self.frame=None
            self.details=None
            return
        if CAMERA_FLIP:
            frame=cv2.rotate(frame,cv2.ROTATE_180)
        self.frame=frame
        self.details=observe_details(msg)
        self.set('camera',True)

    def compressed_image(self,msg):
        arr=np.frombuffer(bytes(msg.data),dtype=np.uint8)
        frame=cv2.imdecode(arr,cv2.IMREAD_COLOR)
        if frame is None:
            return
        raw_msg=SimpleNamespace(
            height=frame.shape[0],
            width=frame.shape[1],
            encoding='bgr8',
            step=frame.shape[1]*3,
            data=frame.tobytes(),
        )
        if CAMERA_FLIP:
            frame=cv2.rotate(frame,cv2.ROTATE_180)
        self.frame=frame
        self.details=observe_details(raw_msg)
        self.set('camera',True)

    def draw(self):
        canvas=np.full((570,960,3),(25,29,35),np.uint8)
        white=(235,235,235); gray=(170,180,190); green=(100,220,125); amber=(80,185,255)
        def text(x,y,s,color=white,size=.56):
            cv2.putText(canvas,str(s),(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,color,1,cv2.LINE_AA)
        text(18,30,f'TASK {self.task}  |  LIVE SENSOR DASHBOARD',white,.78)
        text(18,54,'Actual ROS 2 messages  /  no Gazebo ground-truth pose',gray,.48)
        status=self.get('status',{})
        text(18,82,status.get('state','Waiting for controller status'),green,.68)
        text(18,110,'CAMERA /lane_camera/image',white,.57)
        if self.frame is not None and self.fresh('camera'):
            f=self.frame.copy(); d=self.details; h,w=f.shape[:2]; row=d['row']; mid=round((w-1)/2)
            cv2.line(f,(mid,0),(mid,h-1),(255,160,50),1)
            cv2.line(f,(0,row),(w-1,row),(0,220,255),1)
            for x in d['centers']: cv2.circle(f,(round(x),row),2,(0,160,255),-1)
            if d['pair']:
                a,b=d['pair']
                for x in (a,b): cv2.circle(f,(round(x),row),4,(0,255,0),-1)
                cv2.circle(f,(round((a+b)/2),row),4,(0,0,255),-1)
            canvas[122:482,18:498]=cv2.resize(f,(480,360),interpolation=cv2.INTER_NEAREST)
            text(18,506,('LANE DETECTED' if d['pair'] else 'NO VALID TAPE PAIR'),green if d['pair'] else amber)
            text(18,529,'Lane error: '+fmt(d['error'],' px (320-normalized)',1),white,.51)
            text(18,551,'Green: tape pair | red: lane center | blue: image center',gray,.42)
        else:
            text(35,240,'Waiting for a fresh camera frame',amber)
        x=520
        imu=self.get('imu'); od=self.get('odom'); cmd=self.get('cmd'); measured=self.get('speed')
        text(x,110,'IMU /imu/data',green,.62)
        text(x,138,'Yaw from home: '+fmt(degrees(imu[1]) if imu else None,' deg'))
        text(x,162,'Heading error: '+fmt(degrees(status['heading_error']) if status.get('heading_error') is not None else None,' deg'))
        text(x,186,'Target yaw: '+fmt(degrees(status['desired_yaw']) if status.get('desired_yaw') is not None else None,' deg'))
        text(x,215,'CONTROLLER STEERING TERMS',green,.62)
        text(x,241,'Camera term: '+fmt(status.get('camera_turn'),' rad/s',3))
        text(x,265,'IMU / path term: '+fmt(status.get('imu_turn'),' rad/s',3))
        text(x,289,'Final angular cmd: '+fmt(cmd[1] if cmd else None,' rad/s',3))
        text(x,319,'FRONT RANGE /road/front',green,.62)
        if self.task==1: text(x,345,'Not used in Task 1',gray)
        else:
            distance=self.get('range')
            text(x,345,'Distance: '+fmt(distance,' m'),amber if distance is not None and isfinite(distance) and distance<=1.75 else white)
            text(x,368,'1.75 m trigger | 0.24 m emergency stop',gray,.48)
        text(x,398,'WHEEL ODOMETRY /odom',green,.62)
        text(x,424,'X: '+fmt(od[0] if od else None,' m')+'   Y: '+fmt(od[1] if od else None,' m'))
        text(x,448,'Odom yaw: '+fmt(degrees(od[2]) if od else None,' deg'))
        text(x,472,'Speed cmd: '+fmt(cmd[0] if cmd else None,' m/s')+'  Odom: '+fmt(measured,' m/s'),white,.51)
        text(x,502,'Sim: '+fmt(status.get('sim_elapsed'),' s',1)+'  Real: '+fmt(status.get('wall_elapsed'),' s',1))
        text(x,529,'Estimated pose only; wheel slip may cause drift.',gray,.46)
        text(x,551,'Task 2 range = narrow GPU-ray ultrasonic proxy.',gray,.44)
        cv2.imshow(self.window,canvas)
        key=cv2.waitKey(1)&0xff
        if key in (ord('q'),27) or cv2.getWindowProperty(self.window,cv2.WND_PROP_VISIBLE)<1:
            self.closed=True


def main():
    args=[a for a in sys.argv[1:] if not a.startswith('-')]
    use_compressed='--compressed' in sys.argv[1:]
    task=int(args[0]) if args else 1
    rclpy.init(args=[])
    node=Dashboard(task,use_compressed=use_compressed)
    try:
        while rclpy.ok() and not node.closed: rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt: pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()
