"""Test doubles only: these tests do NOT run ROS, DDS, Nav2 plugins or Isaac."""
from concurrent.futures import Future
from copy import deepcopy
import sys
from types import ModuleType, SimpleNamespace as NS
import importlib.util

from test_runtime import Client


class Value:
    def __init__(self, data=None, **kwargs):
        self.data = data
        self.__dict__.update(kwargs)


def vector():
    return NS(x=0.0,y=0.0,z=0.0)


def header():
    return NS(frame_id="",stamp=NS(sec=0,nanosec=0))


class PoseStamped:
    def __init__(self):
        self.header = header()
        self.pose = NS(position=vector(),orientation=NS(x=0.0,y=0.0,z=0.0,w=1.0))


class Path:
    def __init__(self):
        self.header = header()
        self.poses = []


class OccupancyGrid:
    def __init__(self):
        self.header = header()
        self.info = NS(width=0,height=0,resolution=.05,origin=PoseStamped().pose,map_load_time=NS(sec=0,nanosec=0))
        self.data = []


class Twist:
    def __init__(self):
        self.linear,self.angular = vector(),vector()


class Publisher:
    def __init__(self, topic):
        self.topic_name=topic
        self.messages=[]
    def publish(self, msg):
        self.messages.append(deepcopy(msg))


class Stamp:
    def __init__(self, ns):
        self.nanoseconds=int(ns)
    def to_msg(self):
        return NS(sec=self.nanoseconds//10**9,nanosec=self.nanoseconds%10**9)


class Node:
    def __init__(self, name):
        self.name=name
        self.now_ns=10*10**9
        self.publishers={}
        self.subscriptions={}
        self.parameters={}
    def declare_parameter(self,k,v):
        return NS(value=self.parameters.setdefault(k,v))
    def create_publisher(self,_type,topic,_qos):
        pub=Publisher(topic)
        self.publishers[topic]=pub
        return pub
    def create_subscription(self,_type,topic,callback,_qos,**_):
        self.subscriptions[topic]=callback
        return callback
    def create_timer(self,*args,**kwargs):
        return NS()
    def get_clock(self):
        return NS(now=lambda:Stamp(self.now_ns))
    def get_logger(self):
        return NS(info=lambda *a,**k:None,warning=lambda *a,**k:None,
                  warn=lambda *a,**k:None,error=lambda *a,**k:None)


class ActionClient(Client):
    def __init__(self,node,action_type,name,**kwargs):
        super().__init__()
        self.action_type=action_type
        self.name=name


class FollowGoal:
    __slots__ = ('path','controller_id','goal_checker_id','progress_checker_id')


class ComputeGoal:
    __slots__ = ('goal','start','planner_id','use_start')


class SmoothGoal:
    __slots__ = ('path','smoother_id','max_smoothing_duration','check_for_collisions')


class BackupGoal:
    __slots__ = ('target','speed','time_allowance')
    def __init__(self):
        self.target=vector()


class SpinGoal:
    __slots__ = ('target_yaw','time_allowance')


class WaitGoal:
    __slots__ = ('time',)


class NavigateGoal:
    def __init__(self):
        self.pose=PoseStamped()


class Duration:
    def __init__(self,seconds=0):
        self.seconds=seconds
    def to_msg(self):
        return Stamp(self.seconds*10**9).to_msg()


class Time:
    @classmethod
    def from_msg(cls,msg):
        return Stamp(msg.sec*10**9+msg.nanosec)


def action(goal):
    return NS(Goal=goal,Result=lambda:NS(error_code=0))


def install(monkeypatch):
    names = {
        "rclpy":{"ok":lambda:True},
        "rclpy.node":{"Node":Node},
        "rclpy.action":{"ActionClient":ActionClient,"ActionServer":lambda *a,**k:None,
                        "CancelResponse":NS(ACCEPT=1)},
        "rclpy.duration":{"Duration":Duration},
        "rclpy.time":{"Time":Time},
        "rclpy.callback_groups":{"ReentrantCallbackGroup":lambda:None},
        "rclpy.executors":{"ExternalShutdownException":type('ExternalShutdownException',(Exception,),{})},
        "rclpy.qos":{"QoSProfile":lambda **kw:NS(**kw),"DurabilityPolicy":NS(TRANSIENT_LOCAL=1),
                     "qos_profile_sensor_data":NS()},
        "std_msgs.msg":{"String":Value,"Bool":Value},
        "geometry_msgs.msg":{"PoseStamped":PoseStamped,"Twist":Twist},
        "nav_msgs.msg":{"Path":Path,"OccupancyGrid":OccupancyGrid},
        "nav2_msgs.action":{"FollowPath":action(FollowGoal),"ComputePathToPose":action(ComputeGoal),
                            "SmoothPath":action(SmoothGoal),"BackUp":action(BackupGoal),
                            "Spin":action(SpinGoal),"Wait":action(WaitGoal),"NavigateToPose":action(NavigateGoal)},
        "nav2_msgs.msg":{"CostmapFilterInfo":lambda:NS(),"SpeedLimit":lambda:NS()},
        "sensor_msgs.msg":{"CameraInfo":Value,"Image":Value,"LaserScan":Value,
                            "PointCloud2":lambda:NS(),"PointField":type('PointField',(),{'FLOAT32':7,'__init__':lambda self,**kw:self.__dict__.update(kw)})},
        "tf2_ros":{"Buffer":lambda **k:NS(),"TransformListener":lambda *a:None,
                    "TransformException":type('TransformException',(Exception,),{})},
    }
    for name, attrs in names.items():
        # Make every parent importable without replacing production modules globally.
        parts=name.split('.')
        for n in range(1,len(parts)):
            parent='.'.join(parts[:n])
            if parent not in sys.modules:
                module=ModuleType(parent);module.__path__=[]
                monkeypatch.setitem(sys.modules,parent,module)
        module=ModuleType(name)
        for key,value in attrs.items():
            setattr(module,key,value)
        monkeypatch.setitem(sys.modules,name,module)
    return names


def load_module(path,name):
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def path_message(stamp,x=2.0,y=1.0):
    msg=Path()
    msg.header.frame_id="map"
    msg.header.stamp=Stamp(stamp).to_msg()
    for a,b in [(0,0),(x,y)]:
        pose=PoseStamped();pose.header=deepcopy(msg.header)
        pose.pose.position.x,pose.pose.position.y=float(a),float(b)
        msg.poses.append(pose)
    return msg
