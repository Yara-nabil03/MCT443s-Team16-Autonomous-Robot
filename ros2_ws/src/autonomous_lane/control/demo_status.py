"""Manual start gate and read-only controller telemetry; no Gazebo pose access."""
import json
from math import isfinite
from std_msgs.msg import String
from std_srvs.srv import Trigger

class DemoStatus:
    def __init__(self, node, ready):
        self.node=node
        self.ready=ready
        self.armed=False
        self.pub=node.create_publisher(String,'/demo/controller_status',10)
        self.service=node.create_service(Trigger,'/start_run',self.start)

    def start(self, request, response):
        if self.armed:
            response.success=False
            response.message='Already started. Stop and relaunch for a fresh run.'
        elif not self.ready():
            response.success=False
            response.message='Waiting for camera, IMU, odometry and drive bridge (and front range in Task 2). Retry.'
        else:
            self.armed=True
            response.success=True
            response.message='Run enabled.'
        return response

    def send(self, state, **fields):
        fields={k: (None if isinstance(v,float) and not isfinite(v) else v) for k,v in fields.items()}
        msg=String()
        msg.data=json.dumps(dict(state=state,**fields),allow_nan=False)
        self.pub.publish(msg)
