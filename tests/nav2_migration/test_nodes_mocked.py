import ast
import json
import math
from pathlib import Path as FsPath
import threading
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest
from nav2_runtime import ActionPool, Gate, worker_status
from ros_doubles import (install, load_module, Node, Value, OccupancyGrid, Twist,
                         PoseStamped, Path, ActionClient, Stamp, path_message)

ROOT=FsPath(__file__).resolve().parents[2]


@pytest.fixture
def follower(monkeypatch):
    install(monkeypatch)
    module=load_module(ROOT/'integration/nav2_path_follower.py','follower_test')
    node=module.Nav2PathFollower()
    node.inputs=(True,time.monotonic())
    node.on_gate(Value(data=Gate('s',1,True).encode()))
    return node


def active(node,stamp=11*10**9,x=2,y=1):
    node.now_ns=stamp
    node.inputs=(True,time.monotonic())
    node.on_path(path_message(stamp,x,y))
    node.on_state(Value(data=json.dumps({'session':'s','epoch':1,'state':'ACTIVE','path_stamp':stamp})))
    node.tick()


def test_real_follower_sends_nav2_follow_path(follower):
    active(follower)
    goal=follower.follow.requests[-1][0]
    assert goal.controller_id=='FollowPath' and goal.progress_checker_id=='progress_checker'
    assert goal.path.poses[-1].pose.position.x==2
    assert not any('cmd_vel' in x for x in follower.publishers)


def test_replans_preempt_without_canceling_progress_checker(follower):
    active(follower)
    old=follower.follow.accept()
    active(follower,12*10**9)
    assert len(follower.follow.requests)==2 and old.cancels==[]
    follower.follow.accept()
    old.finish(6)
    follower.tick()
    assert follower.recovery is None and not follower.backup.requests


def test_epoch_switch_waits_for_late_motion_acceptance(follower):
    active(follower)
    follower.on_gate(Value(data=Gate('s',2,False).encode()))
    follower.tick()
    status=json.loads(follower.report.messages[-1].data)
    assert status['epoch']==2 and not status['idle']
    handle=follower.follow.accept()
    assert len(handle.cancels)==1
    handle.finish(5)
    follower.tick()
    assert json.loads(follower.report.messages[-1].data)['idle']


def test_stale_state_and_stale_path_are_ignored(follower):
    follower.on_path(path_message(9*10**9))
    follower.on_state(Value(data=json.dumps({'session':'old','epoch':1,'state':'ACTIVE','path_stamp':11*10**9})))
    follower.tick()
    assert not follower.follow.requests and follower.path is None


def test_cross_topic_order_requires_matching_path_stamp(follower):
    follower.on_state(Value(data=json.dumps({'session':'s','epoch':1,'state':'ACTIVE','path_stamp':12*10**9})))
    follower.on_path(path_message(11*10**9))
    follower.tick()
    assert not follower.follow.requests
    follower.on_path(path_message(12*10**9))
    follower.tick()
    assert len(follower.follow.requests)==1


def test_failed_follow_uses_backup_wait_then_replan(follower):
    active(follower)
    h=follower.follow.accept();h.finish(6,105)
    follower.tick()
    goal=follower.backup.requests[-1][0]
    assert goal.target.x==.3 and goal.speed==.15
    follower.backup.accept().finish(4)
    follower.tick()
    assert follower.wait.requests
    follower.wait.accept().finish(4)
    follower.tick()
    assert follower.replan.messages[-1].data=='replan'
    assert not follower.current


def test_failed_backup_blacklists_without_forced_twist(follower):
    active(follower);follower.follow.accept().finish(6,106);follower.tick()
    follower.backup.accept().finish(6,701);follower.tick()
    assert follower.replan.messages[-1].data=='blacklist'
    assert not any('cmd_vel' in topic for topic in follower.publishers)


def test_sensors_lost_cancel_instead_of_blind_recovery(follower):
    active(follower);h=follower.follow.accept()
    follower.inputs=(False,time.monotonic());follower.tick()
    assert h.cancels and not follower.backup.requests
    assert not json.loads(follower.report.messages[-1].data)['healthy']
    h.finish(5)
    follower.tick()
    assert follower.recovery is None


def test_scanning_waits_for_old_follow_terminal(follower):
    active(follower);h=follower.follow.accept()
    follower.on_state(Value(data=json.dumps({'session':'s','epoch':1,'state':'DEAD_END_LEFT','path_stamp':11*10**9})))
    follower.tick()
    assert h.cancels and not follower.spin_client.requests
    h.finish(5);follower.tick()
    assert follower.spin_client.requests[-1][0].target_yaw>.0
    h2=follower.spin_client.accept()
    follower.on_state(Value(data=json.dumps({'session':'s','epoch':1,'state':'DEAD_END_RIGHT','path_stamp':11*10**9})))
    follower.tick();assert h2.cancels
    h2.finish(5);follower.tick()
    assert follower.spin_client.requests[-1][0].target_yaw<0


@pytest.fixture
def planner(monkeypatch):
    install(monkeypatch)
    module=load_module(ROOT/'integration/nav2_planning.py','planner_test')
    class Base(Node):
        def _now_sec(self):return self.now_ns/1e9
        def _publish_state(self,state):pass
    class Planner(module.Nav2Planning,Base):
        pass
    node=Planner('go2_global_planner')
    node.enabled=True
    node._path_pub=node.create_publisher(Path,'/explorer_path',None)
    node._costmap_pub=node.create_publisher(OccupancyGrid,'/costmap',None)
    node.setup_nav2()
    node._nav_gate=Gate('s',1,True)
    node._nav_tick_epoch=('s',1)
    node._nav_inputs=(True,time.monotonic())
    node._test_module=module
    return node


def test_planning_requests_nav2_and_keeps_pose_orientation(planner):
    computed=path_message(11*10**9)
    smoothed=path_message(11*10**9,x=1.9)
    smoothed.poses[0].pose.orientation.z=.4
    seen=[]
    def request(client,goal):
        seen.append((client.name,goal))
        return NS(status=4,result=NS(error_code=0,was_completed=True,
                  path=computed if len(seen)==1 else smoothed))
    planner._request=request
    coords=planner._plan_to(None,None,0,0,.05,0,0,2,1)
    assert [s[0] for s in seen]==['/robot1/compute_path_to_pose','/robot1/smooth_path']
    assert seen[1][1].check_for_collisions is True
    planner._path_world=coords;planner._publish_path()
    assert planner._path_pub.messages[-1].poses[0].pose.orientation.z==.4
    assert coords[-1]==(1.9,1.0)


@pytest.mark.parametrize('code',[204,206,208])
def test_unreachable_goal_returns_none(planner,code):
    planner._request=lambda *a:NS(status=6,result=NS(error_code=code))
    assert planner._plan_to(None,None,0,0,.05,0,0,2,1) is None


@pytest.mark.parametrize('code',[200,201,202,203,205,207])
def test_tf_start_or_server_failure_does_not_blacklist(planner,code):
    planner._request=lambda *a:NS(status=6,result=NS(error_code=code))
    with pytest.raises(planner._test_module.NavigationPending):
        planner._plan_to(None,None,0,0,.05,0,0,2,1)


def test_failed_smoother_only_falls_back_to_nav2_path(planner):
    original=path_message(11*10**9)
    calls=[]
    def request(*args):
        calls.append(args)
        return NS(status=4,result=NS(error_code=0,path=original)) if len(calls)==1 else NS(status=6,result=NS(error_code=503))
    planner._request=request
    assert planner._plan_to(None,None,0,0,.05,0,0,2,1)[-1]==(2,1)


def test_old_epoch_path_never_published(planner):
    planner._path_world=[(0,0),(1,1)];planner._last_nav_path=path_message(11*10**9)
    planner._nav_gate=Gate('s',2,True)
    planner._publish_path()
    assert not planner._path_pub.messages


def test_planner_cancels_on_pause_and_ack_waits(planner):
    ticket=planner._nav_pool.send(planner._nav_compute,object())
    planner._receive_gate(Value(data=Gate('s',2,False).encode()))
    assert not planner.enabled and ticket.cancel_requested
    planner._report_nav_status()
    assert not json.loads(planner._nav_status.messages[-1].data)['idle']
    h=planner._nav_compute.accept();h.finish(5)
    planner._report_nav_status()
    assert json.loads(planner._nav_status.messages[-1].data)['idle']


def test_keepout_must_be_visible_in_nav2_costmap(planner):
    from nav2_geometry import keepout_mask
    m=OccupancyGrid();m.header.frame_id='map';m.info.width=80;m.info.height=60
    m.info.resolution=.5;m.info.origin.position.x=-20;m.info.origin.position.y=-10
    m.data=[0]*(80*60)
    planner._receive_costmap(m)
    assert not planner._nav_bounds_ready
    m.data=keepout_mask(80,60,.5,(-20,-10,0),[-11.5,9,-2.2,9.5],.45).ravel().tolist()
    planner._receive_costmap(m)
    assert planner._nav_bounds_ready


def test_depth_node_uses_separate_clearing_and_marking_clouds(monkeypatch):
    install(monkeypatch)
    module=load_module(ROOT/'integration/nav2_inputs.py','inputs_test')
    node=module.Nav2Inputs()
    points=np.array([[1,2,3]],dtype=np.float32)
    header=NS(frame_id='robot1/FrontCamera',stamp=NS(sec=4,nanosec=5))
    cloud=node.cloud(points,header)
    assert cloud.header.frame_id==header.frame_id and cloud.header.stamp.sec==4
    assert cloud.point_step==12 and cloud.row_step==12 and len(cloud.data)==12
    assert '/robot1/depth/obstacles' in node.publishers
    assert '/robot1/depth/clearing' in node.publishers


@pytest.mark.parametrize('tilt,published',[(20,True),(60,False)])
def test_tilted_body_keeps_inputs_alive_but_not_fallen(monkeypatch,tilt,published):
    """14~45도 기울면 빈 점 + 느리게 (입력은 살아 있음), 45도 넘게 넘어지면 원래대로 아무것도 안 낸다"""
    install(monkeypatch)
    module=load_module(ROOT/'integration/nav2_inputs.py','inputs_tilt_test')
    node=module.Nav2Inputs()
    node.intrinsics,node.info_frame=(100.,100.,4.,4.),'cam'
    a=math.radians(tilt)/2
    tf=NS(transform=NS(translation=NS(x=0.,y=0.,z=.3),rotation=NS(x=math.sin(a),y=0.,z=0.,w=math.cos(a))))
    node.tf=NS(lookup_transform=lambda *x:tf)
    monkeypatch.setattr(module,'decode_depth',lambda *x:np.ones((8,8),np.float32))
    monkeypatch.setattr(module,'Time',NS(from_msg=lambda s:s),raising=False)
    msg=NS(header=NS(frame_id='cam',stamp=NS(sec=1,nanosec=0)),data=b'',height=8,width=8,step=32,encoding='32FC1',is_bigendian=0)
    node.on_depth(msg)
    speed=node.publishers['/robot1/speed_limit'].messages
    clouds=node.publishers['/robot1/depth/obstacles'].messages
    assert bool(speed)==published and bool(clouds)==published
    if published:
        assert clouds[-1].width==0 and speed[-1].speed_limit==node.settings['rough_speed_limit']
        assert node.last_depth>0
