import ast
from collections import deque
import json
from pathlib import Path
import threading
import time
from types import SimpleNamespace as NS
import uuid

import cv2
import math
import numpy as np
import pytest

from nav2_runtime import ActionPool, Gate, status_matches, worker_status
from ros_doubles import install, Node, Value, OccupancyGrid, Twist, Path as NavPath, ActionClient, action, NavigateGoal

ROOT=Path(__file__).resolve().parents[2]


@pytest.fixture
def bridge(monkeypatch):
    install(monkeypatch)
    tree=ast.parse((ROOT/'int4/mission_bridge.py').read_text())
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Bridge')
    ns={'Node':Node,'ActionPool':ActionPool,'Gate':Gate,'status_matches':status_matches,
        'String':Value,'Bool':Value,'threading':threading,'uuid':uuid,'time':time,'math':math,
        'np':np,'cv2':cv2,'array':__import__('array'),'json':json,'deque':deque,'Twist':Twist,'Path':NavPath,
        'OccupancyGrid':OccupancyGrid,'NavigateToPose':action(NavigateGoal),
        'ActionClient':ActionClient,'ActionServer':lambda *a,**k:None,'ReentrantCallbackGroup':lambda:None,
        'VictimCandidate':Value,'Odometry':Value,'Image':Value,'Q':None,'LATCH':None,
        'A':NS(stuck=None,map_hz=1,home=[3.4,1.25],slam_on=False),'TFMessage':Value,'rclpy':NS(ok=lambda:True),
        'CancelResponse':NS(ACCEPT=1),'GoalStatus':NS(STATUS_SUCCEEDED=4),'clean':lambda m:m}
    exec(compile(ast.Module(body=[cls],type_ignores=[]),'bridge_class_only','exec'),ns)
    node=ns['Bridge']()
    node.inputs_report=(True,time.monotonic())
    return node


def acknowledge(node,gate=None,idle=False,healthy=True):
    gate=gate or node.gate
    text=worker_status(gate,idle=idle,healthy=healthy)
    node.worker_reports={name:(text,time.monotonic()) for name in ('planner','follower')}


def test_initial_state_is_closed(bridge):
    assert bridge.mode=='stop' and not bridge.gate.enabled
    cmd=Twist();cmd.linear.x=.5
    count=len(bridge.cmd.messages)
    bridge.relay_velocity(cmd)
    assert len(bridge.cmd.messages)==count


def test_only_current_healthy_epoch_can_forward_exploration(bridge):
    bridge.set_mode('explore');acknowledge(bridge)
    cmd=Twist();cmd.linear.x=.5
    bridge.relay_velocity(cmd)
    assert bridge.cmd.messages[-1].linear.x==.5
    acknowledge(bridge,Gate('old-session',bridge.gate.epoch,True))
    count=len(bridge.cmd.messages);bridge.relay_velocity(cmd)
    assert len(bridge.cmd.messages)==count
    bridge.tick();assert bridge.cmd.messages[-1].linear.x==0


def test_worker_heartbeat_loss_closes_output(bridge):
    bridge.set_mode('explore');acknowledge(bridge)
    text,_=bridge.worker_reports['follower']
    bridge.worker_reports['follower']=(text,time.monotonic()-5)
    cmd=Twist();cmd.linear.x=.4
    count=len(bridge.cmd.messages);bridge.relay_velocity(cmd)
    assert len(bridge.cmd.messages)==count
    bridge.tick();assert bridge.cmd.messages[-1].linear.x==0


def test_old_disabled_ack_does_not_authorize_handoff(bridge):
    old=bridge.gate
    bridge.set_mode('explore');bridge.set_mode('stop')
    acknowledge(bridge,old,idle=True)
    assert not bridge.workers_ready(idle=True)
    acknowledge(bridge,idle=False)
    assert not bridge.workers_ready(idle=True)
    acknowledge(bridge,idle=True)
    assert bridge.workers_ready(idle=True)


def test_sensor_loss_closes_normal_nav_output(bridge):
    ticket=bridge.nav1_pool.send(bridge.nav,object())
    bridge.nav.accept();bridge.nav1_ticket=ticket;bridge.set_mode('nav')
    cmd=Twist();cmd.linear.x=.5
    bridge.relay_velocity(cmd);assert bridge.cmd.messages[-1].linear.x==.5
    bridge.inputs_report=(False,time.monotonic())
    count=len(bridge.cmd.messages);bridge.relay_velocity(cmd)
    assert len(bridge.cmd.messages)==count
    bridge.tick();assert bridge.cmd.messages[-1].linear.x==0


def test_canceling_old_handle_does_not_stop_new_owner(bridge):
    bridge.current_robot1_handle=object();bridge.set_mode('explore')
    bridge.cancel_robot1(object())
    assert bridge.mode=='explore'
    bridge.cancel_robot1(bridge.current_robot1_handle)
    assert bridge.mode=='stop' and not bridge.gate.enabled


def test_forward_cancels_a_late_accepted_goal(bridge):
    flag=[True];outputs=[];accepts=[]
    handle=NS(request=NavigateGoal())
    thread=threading.Thread(target=lambda:outputs.append(bridge.forward(bridge.nav,handle,lambda:flag[0],lambda:accepts.append(True))),daemon=True)
    thread.start()
    deadline=time.monotonic()+1
    while not bridge.nav.requests and time.monotonic()<deadline:time.sleep(.001)
    assert bridge.nav.requests
    flag[0]=False
    time.sleep(.03)
    goal=bridge.nav.accept()
    assert goal.cancels
    goal.finish(5)
    thread.join(1)
    assert not thread.is_alive() and outputs==[False] and not accepts
    assert bridge.nav1_pool.idle


def test_sentinel_handoff_preserves_first_goal_exploration(bridge,monkeypatch):
    class Handle:
        def __init__(self,x):
            self.request=NavigateGoal();self.request.pose.pose.position.x=x
            self.request.pose.pose.position.y=x
            self.is_cancel_requested=False;self.status=None
        def succeed(self):self.status='success'
        def canceled(self):self.status='canceled'
        def abort(self):self.status='abort'
    bridge.xy=(0,0)
    bridge.wait_for_handoff=lambda alive:True
    # Only replace the class method's time object, not the shared time module.
    namespace=bridge.execute.__func__.__globals__
    namespace['time']=NS(monotonic=time.monotonic,sleep=lambda seconds:setattr(bridge,'xy',(1.1,0)))
    first=Handle(-50)
    bridge.execute(first)
    assert first.status=='success' and bridge.mode=='explore'
    epoch=bridge.gate.epoch
    bridge.explored=True
    second=Handle(-51)
    bridge.execute(second)
    assert second.status=='success' and bridge.mode=='stop'
    assert bridge.gate.epoch==epoch+1


def test_far_west_real_goal_is_not_exploration_sentinel(bridge):
    """병원 전체에서는 x < -40 인 진짜 목표 (예: -45, 10) 가 있다. y 도 -40 아래일 때만 탐색 표시로 본다"""
    h=NS(request=NavigateGoal(),is_cancel_requested=False,status=None)
    h.request.pose.pose.position.x,h.request.pose.pose.position.y=-45.0,10.0
    h.succeed=lambda:setattr(h,'status','success');h.abort=lambda:setattr(h,'status','abort');h.canceled=lambda:None
    bridge.wait_for_handoff=lambda alive:True
    sent=[];bridge.forward=lambda client,handle,alive,on_accept=None:(sent.append(client),True)[1]
    bridge.execute(h)
    assert sent==[bridge.nav] and h.status=='success' and not bridge.gate.enabled


@pytest.mark.parametrize('w,h,small',[(400,300,False),(1640,960,True)])
def test_web_map_is_halved_only_when_large_and_nav2_map_is_full(bridge,w,h,small):
    m=OccupancyGrid();m.info.width,m.info.height=w,h
    a=np.full((h,w),-1,np.int8);a[1,1]=100;a[0,2]=0;m.data=a.ravel().tolist()
    bridge.map=m;bridge.relay_map()
    web=bridge.mapp.messages[-1];ui=bridge.uip.messages[-1]
    assert web.info.width==w and web.info.resolution==.05
    if small:
        assert (ui.info.width,ui.info.height,ui.info.resolution)==(w//2,h//2,.1)
        b=np.array(ui.data,np.int8).reshape(h//2,w//2)
        assert b[0,0]==100 and b[0,1]==0 and b[1,1]==-1
    else:
        assert (ui.info.width,ui.info.resolution)==(w,.05)


def test_slam_correction_moves_odom_pose_into_map(bridge):
    """--slam-on: SLAM 이 낸 map → robot1/odom 으로 odom 위치를 지도 좌표로 고친다"""
    tf=NS(child_frame_id='robot1/odom',header=NS(frame_id='map'),
          transform=NS(translation=NS(x=1.0,y=2.0),rotation=NS(z=math.sin(math.pi/4),w=math.cos(math.pi/4))))
    bridge.on_tf(NS(transforms=[tf]))
    odom=NS(header=NS(stamp=NS(sec=1,nanosec=0)),pose=NS(pose=NS(position=NS(x=1.0,y=0.0),orientation=NS(x=0.,y=0.,z=0.,w=1.))))
    bridge.on_odom1(odom)
    assert bridge.xy==pytest.approx((1.0,3.0)) and bridge.yaw==pytest.approx(math.pi/2)
