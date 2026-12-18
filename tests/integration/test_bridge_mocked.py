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
from ros_doubles import (install, Node, Value, OccupancyGrid, Twist, Path as NavPath, ActionClient, action, NavigateGoal,
                         BackupGoal, SpinGoal, WaitGoal, Duration)

ROOT=Path(__file__).resolve().parents[2]


def make_bridge(monkeypatch,drive='nav2'):
    install(monkeypatch)
    tree=ast.parse((ROOT/'integration/mission_bridge.py').read_text())
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Bridge')
    ns={'Node':Node,'ActionPool':ActionPool,'Gate':Gate,'status_matches':status_matches,
        'String':Value,'Bool':Value,'threading':threading,'uuid':uuid,'time':time,'math':math,
        'np':np,'cv2':cv2,'array':__import__('array'),'json':json,'deque':deque,'Twist':Twist,'Path':NavPath,
        'OccupancyGrid':OccupancyGrid,'NavigateToPose':action(NavigateGoal),
        'ActionClient':ActionClient,'ActionServer':lambda *a,**k:None,'ReentrantCallbackGroup':lambda:None,
        'VictimCandidate':Value,'Odometry':Value,'Image':Value,'Q':None,'LATCH':None,
        'A':NS(stuck=None,explore_drive=drive,peer='',peer_timeout=1.5,map_hz=1,home=[3.4,1.25],home2=[8.0,-1.6],slam_on=False),'os':__import__('os'),
        'BackUp':action(BackupGoal),'Spin':action(SpinGoal),'Wait':action(WaitGoal),'Duration':Duration,'TFMessage':Value,'rclpy':NS(ok=lambda:True),
        'CancelResponse':NS(ACCEPT=1),'GoalStatus':NS(STATUS_SUCCEEDED=4),'clean':lambda m:m}
    exec(compile(ast.Module(body=[cls],type_ignores=[]),'bridge_class_only','exec'),ns)
    node=ns['Bridge']()
    node.inputs_report=(True,time.monotonic())
    return node


@pytest.fixture
def bridge(monkeypatch):
    return make_bridge(monkeypatch)


@pytest.fixture
def dwa_bridge(monkeypatch):
    return make_bridge(monkeypatch,'dwa')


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


class FakeNav2:
    """가짜 Nav2 서버 (스레드): 각 액션 요청에 decide(이름, 목표) 로 답한다. 반환 (받음, 상태, 오류 코드)"""
    def __init__(self,bridge,decide,during=lambda name:None):
        self.bridge,self.decide,self.during,self.log,self.done=bridge,decide,during,[],threading.Event()
        self.clients={'nav1':bridge.nav,'nav2':bridge.nav2,**{f'{k}{r}':c for r,b in bridge.behaviors.items() for k,c in b.items()}}
        self.seen={k:0 for k in self.clients}
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
    def run(self):
        while not self.done.is_set():
            for name,client in self.clients.items():
                while self.seen[name]<len(client.requests):
                    goal=client.requests[self.seen[name]][0];self.seen[name]+=1
                    accepted,status,error=self.decide(name,goal)
                    self.log.append(name)
                    handle=client.accept(index=self.seen[name]-1,accepted=accepted)
                    if accepted:
                        time.sleep(.005);self.during(name);handle.finish(status,error)
            time.sleep(.002)
    def stop(self):
        self.done.set();self.thread.join(1)


def retry_rows(tmp_path):
    lines=(tmp_path/'home_retry.csv').read_text().splitlines()
    head=lines[0].split(',')
    return [dict(zip(head,l.split(','))) for l in lines[1:]]


def test_robot1_pinned_to_wall_escalates_backup_spin_other_direction_then_retrace(bridge,monkeypatch,tmp_path):
    """벽에 붙어 끼임: 뒤도 막혀 BackUp 이 거부 · 실패한다. Spin 으로 돌린 뒤에만 BackUp 이 된다.
    복귀 3번 실패 뒤 4번째에 성공. 단계가 세지고 (BackUp 거리 · Spin 방향), 3번째에 되짚기, 시도마다 기록되는지 본다"""
    monkeypatch.setenv('INTEGRATION_OUT',str(tmp_path))
    bridge.xy=(1.0,1.0);bridge.way[1].extend([(3.0,1.0),(2.4,1.0),(1.8,1.0),(1.2,1.0)])
    state=dict(spun=False,home=0,relayed=[])
    def decide(name,goal):
        if name=='nav1':
            p=goal.pose.pose.position
            if math.dist((p.x,p.y),(3.4,1.25))<.4:
                state['home']+=1
                return True,(4 if state['home']==4 else 6),0
            bridge.xy=(p.x,p.y);return True,4,0           # 되짚기
        if name=='backup1':
            if not state['spun']:
                return (False,0,0) if state['home']==2 else (True,6,703)       # 2번째는 아예 거부, 나머지는 충돌로 실패
            state['spun']=False;bridge.xy=(bridge.xy[0]+goal.target.x,bridge.xy[1])
            return True,4,0
        if name=='spin1':
            state['spun']=True;return True,4,0
        return True,4,0                                  # wait
    def during(name):            # behavior 서버가 움직이는 동안 낸 속도가 관문을 지나는지
        if name!='backup1':return
        end=time.monotonic()+1
        while bridge.mode!='nav' and time.monotonic()<end:time.sleep(.005)          # 브리지가 받음을 보고 관문을 여는 데 20 ms 쯤
        if bridge.nav1_ticket.accepted:
            bridge.inputs_report=(True,time.monotonic())
            cmd=Twist();cmd.linear.x=-.15;count=len(bridge.cmd.messages);bridge.relay_velocity(cmd)
            state['relayed'].append(bridge.cmd.messages[-1].linear.x if len(bridge.cmd.messages)>count else None)
    fake=FakeNav2(bridge,decide,during)
    h=NS(request=NavigateGoal());h.request.pose.pose.position.x,h.request.pose.pose.position.y=3.4,1.25
    try:
        assert bridge.go_home(1,h,lambda:True)
    finally:
        fake.stop()
    rows=retry_rows(tmp_path)
    stages=[(r['n'],r['stage'],r['result'].split(' ')[0]) for r in rows]
    assert stages==[('1','home','실패'),('1','backup','실패'),('1','spin','성공'),('1','backup','성공'),('1','wait','성공'),
                    ('2','home','실패'),('2','backup','거부'),('2','spin','성공'),('2','backup','성공'),('2','wait','성공'),
                    ('3','home','실패'),('3','backup','실패'),('3','spin','성공'),('3','backup','성공'),('3','retrace','성공'),('3','wait','성공'),
                    ('3','home','성공')]
    backups=[float(r['value']) for r in rows if r['stage']=='backup']
    assert backups==[.3,.3,.45,.45,.6,.6]                                   # 실패할수록 더 멀리
    spins=[float(r['value']) for r in rows if r['stage']=='spin']
    assert spins==pytest.approx([math.pi/2,-math.pi/2,math.pi/2],abs=.01)           # 방향을 번갈아
    assert '703' in rows[1]['result'] and state['relayed']==[-.15]*5 and bridge.mode=='nav'       # 뒤로 물러날 때 명령은 관문을 지나 나간다
    assert all(r['robot']=='1' for r in rows) and float(rows[3]['moved_m'])==pytest.approx(.3)


def test_robot2_has_no_spin_so_it_retraces_its_own_path(bridge,monkeypatch,tmp_path):
    monkeypatch.setenv('INTEGRATION_OUT',str(tmp_path))
    bridge.trail2.append((time.time(),0.0,0.0));bridge.way[2].extend([(2.0,0.0),(1.0,0.0),(0.3,0.0)])
    calls=dict(home=0)
    def decide(name,goal):
        if name=='nav2':
            p=goal.pose.pose.position
            if math.dist((p.x,p.y),(8.0,-1.6))<.4:
                calls['home']+=1;return True,(4 if calls['home']==2 else 6),0
            bridge.trail2.append((time.time(),p.x,p.y));return True,4,0
        if name=='backup2':return True,6,703
        return True,4,0
    fake=FakeNav2(bridge,decide)
    h=NS(request=NavigateGoal());h.request.pose.pose.position.x,h.request.pose.pose.position.y=8.0,-1.6
    try:
        assert bridge.go_home(2,h,lambda:True)
    finally:
        fake.stop()
    assert 'spin2' not in fake.log
    rows=retry_rows(tmp_path)
    assert [(r['stage'],r['result'].split(' ')[0]) for r in rows]==[('home','실패'),('backup','실패'),('retrace','성공'),('wait','성공'),('home','성공')]
    assert rows[2]['x']=='1.00'                                             # 1 m 넘게 떨어진 가장 최근 자리로 되짚음


def test_home_retry_stops_only_when_canceled(bridge,monkeypatch,tmp_path):
    monkeypatch.setenv('INTEGRATION_OUT',str(tmp_path))
    bridge.xy=(1.0,1.0);n=dict(home=0)
    def decide(name,goal):
        if name=='nav1':n['home']+=1
        return True,6,0
    fake=FakeNav2(bridge,decide)
    h=NS(request=NavigateGoal());h.request.pose.pose.position.x,h.request.pose.pose.position.y=3.4,1.25
    try:
        assert not bridge.go_home(1,h,lambda:n['home']<6)                   # 취소 전까지 6번 넘게 다시 묻는다
    finally:
        fake.stop()
    assert n['home']==6


def test_unknown_nav2_state_stops_return_and_says_why(bridge):
    """복귀 중 Nav2 액션 상태를 모르게 되면 (pool.fault) 멈추고, 그 이유를 결과 error_msg 에 싣는다 → 웹 이벤트 기록"""
    h=NS(request=NavigateGoal(),is_cancel_requested=False,status=None)
    h.request.pose.pose.position.x,h.request.pose.pose.position.y=3.4,1.25
    h.succeed=lambda:setattr(h,'status','success');h.abort=lambda:setattr(h,'status','abort');h.canceled=lambda:None
    bridge.wait_for_handoff=lambda alive:True
    bridge.nav1_pool.fault='mission action did not cancel; ownership unknown'
    result=bridge.execute(h)
    assert h.status=='abort' and result.error_code==9000
    assert 'robot1 정지' in result.error_msg and 'ownership unknown' in result.error_msg and bridge.mode=='stop'


def test_dwa_relays_old_controller_only_while_exploring(dwa_bridge):
    """--explore-drive dwa: 탐색 중에는 예전 컨트롤러 (/robot1/cmd_vel_explore) 를 통과시키고, Nav2 cmd_vel_nav 는 탐색에 쓰지 않는다"""
    b=dwa_bridge
    cmd=Twist();cmd.linear.x=.6
    count=len(b.cmd.messages);b.relay_explore(cmd)
    assert len(b.cmd.messages)==count          # 멈춤 상태
    b.set_mode('explore')
    b.inputs_report=(False,0.0)               # Nav2 입력 점검이 꺼져 있어도 예전 컨트롤러는 걷는다
    b.relay_explore(cmd);assert b.cmd.messages[-1].linear.x==.6
    b.tick();assert b.cmd.messages[-1].linear.x==.6          # 방금 받은 명령은 끊지 않는다
    nav=Twist();nav.linear.x=.3
    count=len(b.cmd.messages);b.relay_velocity(nav)
    assert len(b.cmd.messages)==count
    b.set_mode('stop');b.relay_explore(cmd)
    assert b.cmd.messages[-1].linear.x==0


def test_dwa_handoff_needs_no_worker_reports(dwa_bridge):
    assert dwa_bridge.worker_reports=={} and dwa_bridge.workers_ready(idle=True)
    assert dwa_bridge.wait_for_handoff(lambda:True)


def test_dwa_unstick_backs_out_after_stuck_seconds(dwa_bridge):
    """Nav2 적용 전 main 의 몸 빼기: 10초 동안 0.25 m 안 · 0.6 rad 안이면 2.5초 동안 뒤로"""
    b=dwa_bridge;b.set_mode('explore');b.xy=(1.0,2.0);b.yaw=0.0
    b.now_ns=0;b.tick()
    b.now_ns=int(9.0e9);b.tick();assert not b.esc
    b.now_ns=int(10.5e9);b.tick();assert b.esc==pytest.approx(13.0)
    b.now_ns=int(11.0e9);b.tick()
    assert b.cmd.messages[-1].linear.x==-0.8
    cmd=Twist();cmd.linear.x=.6;b.relay_explore(cmd)
    assert b.cmd.messages[-1].linear.x==-0.8   # 몸 빼는 동안 컨트롤러 명령은 막는다
    b.now_ns=int(13.5e9);b.tick();assert not b.esc and b.moves==1


def test_dwa_turning_in_place_is_not_stuck(dwa_bridge):
    b=dwa_bridge;b.set_mode('explore');b.xy=(0.0,0.0);b.yaw=0.0
    b.now_ns=0;b.tick()
    for k in range(1,25):
        b.yaw=0.7*k;b.now_ns=int(k*1e9);b.tick()
    assert not b.esc


def test_nav2_bridge_ignores_cmd_vel_explore(bridge):
    assert not bridge.dwa and '/robot1/cmd_vel_explore' not in bridge.subscriptions


def test_dwa_bridge_listens_to_cmd_vel_explore(dwa_bridge):
    assert dwa_bridge.subscriptions['/robot1/cmd_vel_explore']==dwa_bridge.relay_explore
