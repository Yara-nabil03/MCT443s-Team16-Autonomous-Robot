"""Shared launch setup; each public launch selects exactly one world/controller."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, TimerAction, RegisterEventHandler, EmitEvent
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration


def make_launch(task):
    root=Path(get_package_share_directory('autonomous_lane'))
    control=root/'control'
    world=root/'worlds'/('task1_corrected.sdf' if task==1 else 'task2_steering_test.sdf')
    def process(cmd, **kwargs):
        return ExecuteProcess(cmd=cmd,output='screen',**kwargs)
    def script(name,*args,**kwargs):
        return process(['python3','-u',str(control/name),*args],**kwargs)
    topics=['/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/lane_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry']
    if task==2: topics.append('/front_center/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan')
    server=process(['gz','sim','-s','-r',str(world)])
    actions=[DeclareLaunchArgument('gui',default_value='true'),
             DeclareLaunchArgument('dashboard',default_value='true'),
             DeclareLaunchArgument('graph',default_value='false'),
             DeclareLaunchArgument('software_rendering',default_value='1',description='1 for VirtualBox; 0 for native graphics'),
             DeclareLaunchArgument('task1_imu_gain',default_value='0.65',description='0 restores original camera-only normal steering'),
             SetEnvironmentVariable('ROS_DOMAIN_ID','43'),
             SetEnvironmentVariable('GZ_PARTITION','lane_demo_'+os.environ.get('USER','user')),
             SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',str(root/'assets')+(':'+os.environ['GZ_SIM_RESOURCE_PATH'] if os.environ.get('GZ_SIM_RESOURCE_PATH') else '')),
             SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE',LaunchConfiguration('software_rendering')),
             SetEnvironmentVariable('RACE_SPEED','0.80'),SetEnvironmentVariable('RACE_ACCEL','0.50'),SetEnvironmentVariable('LAUNCH_ACCEL','0.50'),
             SetEnvironmentVariable('TASK1_IMU_GAIN',LaunchConfiguration('task1_imu_gain')),
             RegisterEventHandler(OnProcessExit(target_action=server,on_exit=[EmitEvent(event=Shutdown(reason='Gazebo server stopped'))])),
             server,
             process(['ros2','run','ros_gz_bridge','parameter_bridge',*topics])]
    if task==2: actions.append(script('perception.py'))
    actions.extend([script('task1_race_sprint.py' if task==1 else 'task2_race.py'),
                    script('sensor_dashboard.py',str(task),condition=IfCondition(LaunchConfiguration('dashboard'))),
                    TimerAction(period=3.,actions=[process(['gz','sim','-g'],condition=IfCondition(LaunchConfiguration('gui')))]),
                    process(['ros2','run','rqt_graph','rqt_graph'],condition=IfCondition(LaunchConfiguration('graph')))])
    return LaunchDescription(actions)
