from math import atan2, sin, cos, isfinite, isnan, inf
from os import environ
from time import monotonic
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data as qos
from geometry_msgs.msg import Twist, PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from demo_status import DemoStatus

CRUISE_SPEED = float(environ.get('TASK2_CRUISE_SPEED', '0.80'))
SWITCH_SPEED = float(environ.get('TASK2_SWITCH_SPEED', '0.45'))
FINISH_SPEED = float(environ.get('TASK2_FINISH_SPEED', '0.75'))
WHEEL_LIMIT = float(environ.get('TASK2_WHEEL_LIMIT', '0.89'))
TRIGGER_MAX = float(environ.get('TASK2_TRIGGER_MAX', '1.75'))
EMERGENCY_DIST = float(environ.get('TASK2_EMERGENCY_DIST', '0.24'))
ACCEL_LIM = float(environ.get('TASK2_ACCEL', '0.50'))
DECEL_LIM = float(environ.get('TASK2_DECEL', '1.00'))

def stamp(msg):
    return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

def yaw(q):
    return atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

def clip(x,limit):
    return min(limit,max(-limit,x))

class Avoid(Node):
    def __init__(self):
        super().__init__('lane_switch_controller')
        self.drive=self.create_publisher(Twist,'/cmd_vel',10)
        self.create_subscription(PointStamped,'/road/front',self.scan,qos)
        self.create_subscription(PointStamped,'/road/lane',self.lane,qos)
        self.create_subscription(Imu,'/imu/data',self.imu,qos)
        self.create_subscription(Odometry,'/odom',self.odom,qos)
        self.times={}
        self.origin=None
        self.last=None
        self.odom_wall=monotonic()
        self.watchdog=self.create_timer(.25,self.watch)
        self.speed=0.
        self.switches=0
        self.changing=False
        self.rearm=-inf
        self.hits=0
        self.distance=inf
        self.done=False
        self.start=None
        self.crossed=False
        self.report=0.
        self.demo=DemoStatus(self,self.ready)

    def ready(self):
        return (self.last is not None and monotonic()-self.odom_wall<2
                and all(abs(self.last-self.times.get(k,-inf))<.5 for k in ('lane','imu','scan'))
                and self.image_ok and isfinite(self.error) and not isnan(self.distance)
                and self.drive.get_subscription_count()>0)

    def watch(self):
        if monotonic()-self.odom_wall>2:
            if self.speed > 0:
                self.get_logger().warn(
                    'Odometry watchdog: speed reset'
                )
            self.drive.publish(Twist())
            self.speed=0.

    def imu(self,msg):
        self.theta=yaw(msg.orientation)
        self.times['imu']=stamp(msg)

    def lane(self,msg):
        self.error=msg.point.x
        self.image_ok=bool(msg.point.y)
        self.times['lane']=stamp(msg)

    def scan(self,msg):
        self.distance=msg.point.x
        self.hits=self.hits+1 if .05<=self.distance<=TRIGGER_MAX else 0
        self.times['scan']=stamp(msg)

    def odom(self,msg):
        self.odom_wall=monotonic()
        t=stamp(msg)
        p=msg.pose.pose
        if self.origin is None:
            self.origin=(p.position.x,p.position.y,yaw(p.orientation))
        ox,oy,a=self.origin
        dx,dy=p.position.x-ox,p.position.y-oy
        x=.28+cos(a)*dx+sin(a)*dy
        y=-sin(a)*dx+cos(a)*dy
        dt=0 if self.last is None else max(0,min(.2,t-self.last))
        self.last=t
        cmd=Twist()
        state='Waiting for fresh sensors'
        self.camera_turn=None
        self.imu_turn=None
        self.desired_yaw=None
        self.heading_error=None
        if self.done:
            self.drive.publish(cmd)
            self.demo.send('Finished',sim_elapsed=self.final_sim,wall_elapsed=self.final_wall)
            return
        if not self.demo.armed:
            self.drive.publish(cmd)
            self.demo.send('Ready - call /start_run' if self.ready() else 'Waiting for sensors')
            return
        if all(abs(t-self.times.get(k,-inf))<.5 for k in ('lane','imu','scan')) and self.image_ok and not isnan(self.distance):
            target,turn,state=self.plan(x,y,t)
            if target>0 or state=='Braking':
                self.speed+=clip(target-self.speed,(ACCEL_LIM if target>self.speed else DECEL_LIM)*dt)
            else:
                self.speed=0.
            cmd.linear.x=self.speed
            wheel_limit = WHEEL_LIMIT
            half_track = .203 / 2
            turn_limit = max(0., (wheel_limit-abs(self.speed))/half_track)
            cmd.angular.z=clip(turn,turn_limit) if self.speed>.015 else 0.
            if self.start is None and self.speed>0:
                self.start=t
                self.start_wall = monotonic()
            if state=='Braking' and self.speed<.001: self.done=True
        else:
            if self.speed > 0:
                self.get_logger().warn(
                    'Invalid or stale sensors: speed reset'
                )
            self.speed=0.
        self.drive.publish(cmd)
        if self.done:
            self.final_sim=t-self.start
            self.final_wall=monotonic()-self.start_wall
            print(f'Run duration: {self.final_sim:.1f} simulated seconds | {self.final_wall:.1f} real seconds',flush=True)
        self.demo.send(state,camera_turn=self.camera_turn,imu_turn=self.imu_turn,
                       desired_yaw=self.desired_yaw,heading_error=self.heading_error,
                       sim_elapsed=t-self.start if self.start is not None else 0.,
                       wall_elapsed=monotonic()-self.start_wall if self.start is not None else 0.)
        if monotonic()>=self.report or self.done:
            self.get_logger().info(f'{state} | odom x={x:.2f} y={y:.2f} | front={self.distance:.2f} m | v={self.speed:.2f}')
            self.report=monotonic()+2

    def plan(self,x,y,t):
        if self.distance<EMERGENCY_DIST:
            return 0.,0.,'Obstacle too close'
        if self.switches<2 and not self.changing and x>self.rearm and self.hits>=2:
            self.switches+=1
            self.changing=True
            self.x0,self.y0=x,y
            self.goal=.4 if self.switches==1 else 0.
            self.rearm=x+self.distance+.42
            self.get_logger().info(f'Front detection {self.distance:.2f} m: changing to '+('left' if self.switches==1 else 'right'))
        if self.changing:
            # Cubic path with zero endpoint slope. Heading comes from the IMU.
            length=1.15
            u=min(1.,max(0.,(x-self.x0)/length))
            span=self.goal-self.y0
            ref=self.y0+span*u*u*(3-2*u)
            slope=span*6*u*(1-u)/length
            desired=atan2(slope,1.)+clip(2.8*(ref-y),.40)
            self.desired_yaw=desired
            self.heading_error=atan2(sin(desired-self.theta),cos(desired-self.theta))
            turn=clip(3.*self.heading_error,1.15)
            self.imu_turn=turn
            if u==1 and abs(y-self.goal)<.08 and abs(self.theta)<.17 and isfinite(self.error):
                self.changing=False
                self.hits=0
            return SWITCH_SPEED,turn,'Changing lane'
        if x>=10 and self.switches==2:
            if not self.crossed and self.start is not None:
                self.get_logger().info(f'Estimated crossing {t-self.start:.2f} simulated seconds')
                self.crossed=True
            return 0.,0.,'Braking'
        if x>=9.0 and self.switches==2 and not isfinite(self.error):
            self.desired_yaw=0.
            self.heading_error=-self.theta
            self.imu_turn=clip(-2*self.theta,.45)
            return FINISH_SPEED,self.imu_turn,'IMU finish stretch'
        if not isfinite(self.error): return 0.,0.,'Waiting for lane tapes'
        self.desired_yaw=0.
        self.heading_error=-self.theta
        self.camera_turn=-.014*self.error
        self.imu_turn=-.65*self.theta
        return CRUISE_SPEED,clip(self.camera_turn+self.imu_turn,.65),'Camera lane following'

if __name__=='__main__':
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=Avoid()
    try:
        while rclpy.ok(): rclpy.spin_once(node,timeout_sec=.2)
    except KeyboardInterrupt: pass
    finally:
        node.drive.publish(Twist())
        if node.start is not None and not node.done:
            label = "Run duration" if node.done else "Interrupted run duration"
            print(
                f"{label}: {node.last-node.start:.1f} simulated seconds"
                f" | {monotonic()-node.start_wall:.1f} real seconds"
            )
        node.destroy_node()
        rclpy.shutdown()
