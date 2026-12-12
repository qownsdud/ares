"""Isaac Sim Go2 N 대 <-> ROS 2 bridge (기본 2 대 scout · support): cmd_vel → RL 정책 → odom / TF / scan.

run_go2_ros_bridge.py (한 대, 수정하지 않음) 를 바탕으로 만든 새 스크립트. 바뀐 점
  - 로봇 이름 --names "scout,support" (팀 아키텍처). prim /World/Go2_<이름>, ROS namespace /<이름>
  - spawn 은 --spawns "x,y,yaw;x,y,yaw" (이름 순서), 출발 pose 를 ~/ares_logs/spawn_poses.yaml 에 기록
  - 정책은 한 번 로드, N 대 관측을 (N, 235) 로 묶어 한 번에 추론. last_action · 관절 순서 매핑은 로봇별
  - 높이 스캔 (187 레이) 과 라이다는 로봇별. 레이가 자기 몸만 무시하고 다른 로봇은 장애물로 본다
    (go2_multi_core.is_own_body: '/World/Go2_scout' 자신과 그 아래만. "/World/Go2" 접두사 비교는 쓰지 않음)
  - 넘어짐 감지 · reset 은 로봇별 (그 로봇만 자기 spawn 으로, 나머지는 계속 걷는다)
  - 시간은 모두 시뮬레이션 시간 (use_sim_time): /clock 발행, odom · TF · scan stamp, cmd_vel 0.5 s 타임아웃
  - 성능 로그: --perf-period 초마다 RTF 와 구간별 시간 (ms) 을 출력하고 CSV 로 저장
  - --follow-cams: 로봇마다 3인칭 추적 카메라 + 뷰포트 창

ROS 2 (Isaac 내부 Jazzy rclpy, 노드 하나 /go2_multi_bridge). <ns> = scout, support
  발행 /clock (rosgraph_msgs/Clock)  시뮬레이션 시간, 정책 스텝 50 Hz
       /<ns>/odom (nav_msgs/Odometry, 50 Hz)  frame <ns>/odom → <ns>/base_link
       /<ns>/front_camera/(image, depth, camera_info, scan)  --front-cam 일 때만: 앞쪽 카메라 (front_cam.py)
       /<ns>/scan_obstacles  --lidar-layers 일 때만: 여러 높이에서 가장 가까운 거리 (장애물용)
       /<ns>/scan (sensor_msgs/LaserScan, 10 Hz)  frame <ns>/lidar_link, 360°, 1°, 0.1~12 m, PhysX 레이캐스트
       /tf  <ns>/odom → <ns>/base_link,  /tf_static  <ns>/base_link → <ns>/lidar_link
       pose = Isaac world 좌표 그대로 (world = map = <ns>/odom: launch 의 localization:=static 항등 TF),
       twist = 몸체 좌표계 속도
  구독 /<ns>/cmd_vel (geometry_msgs/Twist)  로봇별 ±1.0 clamp, 시뮬레이션 시간 0.5 s 없으면 0
       /<ns>/reset_pose (std_msgs/Empty)    그 로봇만 시작 위치 · 기본 자세로 되돌린다 (시험용)
  frame 이름은 --odom-frame / --base-frame / --lidar-frame 템플릿 ({ns} 가 이름으로 바뀜)

가상 2D 라이다
  높이 --lidar-height (바닥 --floor-z 기준, 기본 0.30 m) 에서 수평으로 360 레이 (몸 기울기는 무시, 항상 수평).
  레이는 몸통 사각형 (±0.36, ±0.16 m) 바깥에서 시작해 자기 몸 안에서 출발하지 않게 하고, 그래도 자기 몸
  (흔들린 다리) 에 맞으면 그 너머로 다시 쏜다. 다른 로봇은 장애물. 로봇마다 다른 프레임에 쏴서 부하를 나눈다.
  base_link → lidar_link 정적 TF 높이 = lidar_height - 0.32 (서 있을 때 몸통 높이 평균).

실행 (환경 변수는 run_multi_bridge.sh 가 설정, ROS_DOMAIN_ID 는 환경변수 그대로):
  isaacpjt/scripts/run_multi_bridge.sh --no-fire --headless
  isaacpjt/scripts/run_multi_bridge.sh --spawns "-6.0,10.0,3.1416;-4.8,4.0,3.1416" --follow-cams
  isaacpjt/scripts/run_multi_bridge.sh --robots 1        # 같은 계측으로 scout 한 대 기준선

성능 CSV (~/ares_logs/multi_perf_<시각>.csv), 열 = <구간>_mean_ms / _max_ms / _n
  step     world.step 한 번 (= 시뮬레이션 0.02 s: 물리 4 스텝 + 렌더 + Kit)
  physx    그 안의 PhysX 시뮬레이션 시간 (프레임당 4 스텝 합, 우리 콜백 시간은 뺌)
  cb       우리 물리 콜백 전체 (아래 state ~ pub 의 합 + 기타)
  other    step - physx - cb  (렌더 · Kit 업데이트 · 확장)
  state    N 대 자세 · 속도 · 관절 읽기
  scan_<ns> 로봇별 높이 스캔 (187 레이),  scan  N 대 합
  lidar_<ns> 로봇별 라이다 한 장 (360 레이, 10 Hz 라 _n 이 다른 구간의 1/5),  lidar  그 정책 스텝의 라이다 합
  policy   (N, 235) 한 번 추론
  apply    N 대 관절 목표 쓰기
  act      (--actuator dcmotor) 물리 스텝마다 N 대 토크 계산 · 쓰기
  pub      /clock · odom · TF · scan 발행 + trace 기록
  spin     rclpy spin_once x --spin-per-frame (cmd_vel 수신)
  cams     (--follow-cams) 추적 카메라 pose 갱신
  loop     루프 한 바퀴 (실시간 맞추기 sleep 제외)
"""

import argparse
import math
import json
import os
import signal
import sys
import time
from collections import deque
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))
sys.path.insert(0, str(SCRIPT_DIR.parent / "isaaclab_check"))
from gait_metrics import TOTAL_S as CHECK_TOTAL_S, GaitRecorder, phase_at, write_summary  # noqa: E402
from gait_log import FEET, JOINTS, SMOOTH, CmdShaper, GaitLog, fall_reasons, rpy_deg, tilt_deg  # noqa: E402
from go2_bridge_core import CMD_LIMIT, CMD_TIMEOUT_S, CmdVelHolder, TraceWriter  # noqa: E402
from go2_multi_core import (  # noqa: E402
    BASE_NOMINAL_HEIGHT, DEFAULT_BASE_FRAME, DEFAULT_NAMES, DEFAULT_ODOM_FRAME, DEFAULT_SPAWNS,
    LIDAR_DEFAULT_HEIGHT, LIDAR_RANGE_MAX, LIDAR_RANGE_MIN, LIDAR_RATE_HZ, FollowCamSmoother, LidarSchedule,
    PerfLog, StandStillGate, control_loop_due, default_perf_path, default_trace_dir, finish_range, format_perf, frame_name,
    is_own_body, lidar_angles, min_spawn_gap, parse_names, parse_res, parse_spawns, resolve_friction, robot_prim, sim_stamp,
    spawn_poses_yaml, ORIGINAL_EFFORT, TRAIN_DAMPING, TRAIN_EFFORT_LIMIT, TRAIN_SATURATION_EFFORT,
    TRAIN_STIFFNESS, TRAIN_VELOCITY_LIMIT, DEFAULT_FOOT_FRICTION, dc_motor_effort, per_joint,
    INPLACE_TRAIL_LEN, INPLACE_TRAIL_STEP, pick_stand_pose)


def parse_args():
    ap = argparse.ArgumentParser(description="Isaac Sim Go2 x N ROS 2 bridge (cmd_vel -> RL policy -> odom/TF)")
    ap.add_argument("--names", default=DEFAULT_NAMES,
                    help=f'로봇 이름 = ROS namespace, 쉼표로 (기본 "{DEFAULT_NAMES}"). prim /World/Go2_<이름>')
    ap.add_argument("--robots", type=int, default=0, help="로봇 대수 (0 = --names 개수, 기본). 1 이면 첫 이름만")
    ap.add_argument("--spawns", default=DEFAULT_SPAWNS,
                    help=f'시작 위치 "x,y,yaw;x,y,yaw" [m, m, rad], --names 순서 (기본 "{DEFAULT_SPAWNS}")')
    ap.add_argument("--mode", choices=("ros", "patrol"), default="ros",
                    help="ros: /<ns>/cmd_vel 로 걷기 (기본). patrol: 원래 WAYPOINTS 순찰 (로봇별)")
    ap.add_argument("--no-fire", action="store_true", help="NVIDIA Flow (불 · 연기) 를 끄고 가볍게 실행")
    ap.add_argument("--headless", action="store_true", help="화면 없이 실행")
    ap.add_argument("--odom-frame", default=DEFAULT_ODOM_FRAME, help="odom frame 템플릿 (기본 '{ns}/odom')")
    ap.add_argument("--base-frame", default=DEFAULT_BASE_FRAME, help="base frame 템플릿 (기본 '{ns}/base_link')")
    ap.add_argument("--lidar-frame", default="{ns}/lidar_link", help="라이다 frame 템플릿 (기본 '{ns}/lidar_link')")
    ap.add_argument("--cmd-timeout", type=float, default=CMD_TIMEOUT_S,
                    help="cmd_vel 이 시뮬레이션 시간으로 이 시간 [s] 넘게 없으면 정지 (기본 0.5)")
    ap.add_argument("--lidar-height", type=float, default=LIDAR_DEFAULT_HEIGHT,
                    help=f"가상 2D 라이다 높이 [m], 바닥 기준 (기본 {LIDAR_DEFAULT_HEIGHT})")
    ap.add_argument("--floor-z", type=float, default=0.0, help="바닥 높이 (Isaac world z, 병원 씬 0.0)")
    ap.add_argument("--lidar-rate", type=float, default=LIDAR_RATE_HZ, help="라이다 주기 [Hz] (기본 10)")
    ap.add_argument("--lidar-robots", default="all",
                    help='라이다를 켤 로봇 이름 쉼표 목록, "all" (기본, support 포함) 또는 "none"')
    ap.add_argument("--lidar-layers", default="",
                    help="장애물용 라이다 높이 여러 개 [바닥 위 m], 예 0.10,0.30,0.50 → /<ns>/scan_obstacles (방위마다 가장 가까운 거리). "
                         "/<ns>/scan 은 그대로 --lidar-height 한 줄 (SLAM 용). 기본 끔")
    ap.add_argument("--front-cam", action="store_true", help="로봇마다 앞쪽 카메라 (컬러 · 깊이, front_cam.py). 기본 끔")
    ap.add_argument("--front-cam-rate", type=float, default=2.5, help="앞쪽 카메라 주기 [Hz] (기본 2.5)")
    ap.add_argument("--front-cam-res", default="640x480", help="앞쪽 카메라 해상도 (기본 640x480, 가로 화각 90도)")
    ap.add_argument("--front-cam-band", type=float, nargs=2, default=(0.10, 0.50), metavar=("MIN", "MAX"),
                    help="앞쪽 카메라가 장애물로 보는 높이 [바닥 위 m] (기본 0.10 0.50, 로봇 등 높이 약 0.45)")
    ap.add_argument("--person-cam", action="store_true",
                    help="로봇마다 사람 탐지용 앞 카메라 (컬러, person_cam.py) → /<ns>/camera/image_raw + camera_info. 기본 끔")
    ap.add_argument("--person-cam-rate", type=float, default=5.0, help="탐지용 카메라 주기 [Hz] (기본 5, 최대 6.2)")
    ap.add_argument("--person-cam-robots", default="", help="탐지용 카메라를 달 로봇 (쉼표). 비우면 모두")
    ap.add_argument("--person-cam-res", default="640x480", help="탐지용 카메라 해상도 (기본 640x480, 가로 화각 90도)")
    ap.add_argument("--victims", default="", help="생존자 배치 설정 (예 isaacpjt/config/victims.yaml). 비우면 놓지 않음")
    ap.add_argument("--victims-truth", default="~/ares_logs/victims_truth.yaml",
                    help="--victims 로 놓은 정답 위치 (map 좌표) 를 저장할 파일")
    ap.add_argument("--only-follow-cams", action="store_true",
                    help="--follow-cams 와 함께: 큰 화면을 첫 로봇 추적 창으로 쓰고 나머지 로봇 창을 옆에 붙인다 (화면 수 = 로봇 수)")
    ap.add_argument("--lidar-dump", default="",
                    help="시험용: 라이다 한 장을 JSON 으로 (거리 + 맞은 prim) 이 디렉터리에 --lidar-dump-period 마다 저장")
    ap.add_argument("--lidar-dump-period", type=float, default=5.0, help="--lidar-dump 주기 [시뮬레이션 s]")
    ap.add_argument("--policy", default="",
                    help="정책 TorchScript 경로 (기본 isaacpjt/policies/go2/rough_2026/policy.pt)."
                         " 예: ~/policies/hf_go2_rough/exported/policy.pt (HF 에서 새로 받은 것)")
    ap.add_argument("--hold-default", action="store_true",
                    help="(점검용) 정책 출력을 0 으로: 관절 목표 = 기본자세 고정")
    ap.add_argument("--snap", default="",
                    help="(점검용) 이 경로 접두사로 --snap-at 초에 로봇 스크린샷 (앞 · 앞 낮게 · 옆) + 자세 JSON 을 남기고 끝낸다")
    ap.add_argument("--snap-at", type=float, default=10.0)
    ap.add_argument("--obs-dump", default="",
                    help="점검: 첫 로봇의 관측 235 · 행동 · 몸 높이 · 관절각을 --obs-dump-at 시각에 JSON 으로 저장하고, "
                         "--obs-dump-until 까지 높이 · 관절 시계열을 모은 뒤 종료")
    ap.add_argument("--obs-dump-at", type=float, default=2.0, help="--obs-dump 저장 시각 [시뮬레이션 s]")
    ap.add_argument("--obs-dump-until", type=float, default=10.0, help="--obs-dump 시계열 끝 · 종료 시각 [s]")
    ap.add_argument("--obs-override", default="",
                    help="점검: 'item[,item..]=A.json' — 관측의 그 구간을 A.json 의 obs 값으로 고정 "
                         "(lin_vel ang_vel gravity command joint_pos joint_vel last_action height_scan)")
    ap.add_argument("--solver-iters", default="",
                    help="점검: 'P,V' 관절 솔버 위치 · 속도 반복 횟수 (Isaac Lab Go2 학습 = 4,0). 비우면 그대로 (출력만)")
    ap.add_argument("--policy-check", default="",
                    help="정책 확인 모드: ROS 명령 대신 고정 순서 (정지 10 s → 직진 0.5 m/s 20 s → 정지 5 s → 회전 0.5 rad/s"
                         " 10 s → 명령 0 60 s) 를 돌리고 지표 (isaacpjt/isaaclab_check/gait_metrics.py) 를 이 디렉터리에 저장한 뒤 끝낸다")
    ap.add_argument("--check-label", default="", help="--policy-check 결과 이름 (기본: actuator · 마찰 조합)")
    ap.add_argument("--match-train-friction", action="store_true",
                    help="발 충돌체에 정지 0.8 / 운동 0.6, friction combine max 인 physics material 을"
                         " purpose physics 로 묶는다 (학습 때 로봇 마찰). 바닥은 건드리지 않는다 →"
                         " 발-바닥 마찰 = max(로봇, 바닥) ≥ 0.8/0.6. --friction 과 함께 쓸 수 없다")
    ap.add_argument("--friction", type=float, default=None,
                    help=f"발 충돌체에 적용할 정지 = 운동 마찰 계수 (combine max). 두 마찰 옵션이 모두 없으면"
                         f" {DEFAULT_FOOT_FRICTION}, 0 이하이면 적용 안 함 (USD 원래 값)")
    ap.add_argument("--stand-gate", action="store_true",
                    help="이전 동작: 정지 명령 (cmd=0) 이면 정책 출력을 0 으로 줄여 기본 관절각에 고정 (StandStillGate)."
                         " 기본은 끔 = 학습과 같이 정지 중에도 정책이 그대로 걷기 출력을 낸다")
    ap.add_argument("--no-stand-still", action="store_true", help=argparse.SUPPRESS)   # 옛 옵션: 이제 기본이라 무시
    ap.add_argument("--clear-debris", choices=("spawn", "low", "all", "bare"), default="spawn",
                    help="spawn (기본): spawn 주변 1.55 m 잔해만 치운다. low: 거기에 더해 윗면이 라이다 높이 (--lidar-height) + 5 cm 보다 낮아 라이다에 안 보이는"
                         " 잔해만 치운다 (Nav2 시험용, 큰 잔해는 남는다). all: 무너진 잔해 · 넘어진 소품 · 콘크리트 덩어리를 모두 치운다"
                         " (경로 추종만 시험할 때. 지도에 없는 I빔 · 슬래브에 막히지 않게)."
                         " bare: all + 바닥을 덮은 잔해 메시 (Rubble, 약 6.5 cm 울퉁불퉁) · 불씨 (Embers) 까지 치워 병원 원래 바닥만")
    ap.add_argument("--spawn-poses-out", default="~/ares_logs/spawn_poses.yaml",
                    help='출발 pose 기록 파일 (기본 ~/ares_logs/spawn_poses.yaml, "" 이면 쓰지 않음)')
    ap.add_argument("--reset-hold", type=float, default=1.0, help="넘어져서 reset 된 뒤 cmd 를 0 으로 두는 시간 [s]")
    ap.add_argument("--fall-reset", choices=("start", "inplace"), default="start",
                    help="넘어지면 다시 세울 곳. start (기본) = 시작 위치, inplace = 넘어진 자리에서 넘어지기 전 방향 그대로 (그 자리가 잔해 · "
                         "벽 · 다른 로봇으로 막혔으면 최근 지나온 빈 자리, 모두 막혔으면 시작 위치). /<ns>/reset_pose 는 항상 시작 위치")
    ap.add_argument("--no-realtime", action="store_true",
                    help="실시간 맞추기를 끈다 (최대 속도로 돌려 여유를 잰다. RTF 가 1 을 넘을 수 있음)")
    ap.add_argument("--no-follow-cam", action="store_true", help="메인 카메라가 로봇을 따라가지 않게")
    ap.add_argument("--cam-robot", default="1", help="메인 카메라가 따라갈 로봇 (번호 1.. 또는 이름, 기본 1 = scout)")
    ap.add_argument("--follow-cams", action="store_true",
                    help="로봇마다 3인칭 추적 카메라 (몸 뒤 1.5 m, 위 0.8 m) + 뷰포트 창. 메인 뷰포트는 그대로")
    ap.add_argument("--cam-res", default="640x360",
                    help="두 번째부터의 추적 창 해상도 (기본 640x360). 첫 창은 --cam-res-first")
    ap.add_argument("--cam-res-first", default="960x540", help="첫 추적 창 (scout) 해상도 (기본 960x540)")
    ap.add_argument("--trace", default="", help="로봇별 지나간 길 CSV 디렉터리 (기본 ~/ares_logs/multi_trace_<시각>/)")
    ap.add_argument("--perf-period", type=float, default=10.0, help="성능 로그 주기 [s] (벽시계)")
    ap.add_argument("--perf-csv", default="", help="성능 CSV 경로 (기본 ~/ares_logs/multi_perf_<시각>.csv)")
    ap.add_argument("--spin-per-frame", type=int, default=0,
                    help="프레임당 rclpy spin_once 횟수 (0 = 자동 max(2, N): cmd_vel 20 Hz x N 대를 50 Hz 프레임에서 다 받는 최소)."
                         " 한 대 브리지는 5 를 쓴다. spin_once 한 번에 약 0.3 ms")
    ap.add_argument("--effort-limits", choices=("original", "train"), default="original",
                    help="original: 모든 관절 35 N·m (원래 스크립트 값, 기본). train: 학습 설정 hip·thigh 23.7, calf 45.43")
    ap.add_argument("--actuator", choices=("pd", "dcmotor"), default="pd",
                    help="pd (기본): PhysX 관절 드라이브 (kp 25, kd 0.5, 원래 스크립트 방식). dcmotor: Isaac Lab DCMotor 처럼"
                         " 물리 스텝마다 토크를 직접 계산해 넣는다 (직진 추종은 좋지만 작은 회전 명령에 둔하고,"
                         " 고르지 않은 바닥에서 서 있을 때 yaw 가 크게 돈다)")
    ap.add_argument("--control-loop", choices=("pre", "post"), default="pre",
                    help="pre (기본, 이전 동작): 물리 스텝 직전 콜백에서 4 스텝마다 관측 · 정책."
                         " post: 물리 200 Hz 업데이트가 끝난 직후 이벤트에서 4 스텝마다 그 상태로 관측 · 정책 (Isaac Lab step() 순서)")
    ap.add_argument("--ground-plane", action="store_true",
                    help="점검: 병원 · 재난 장면을 이 실행에서만 끄고 z = --floor-z 에 평평한 무한 평면 바닥을 놓는다 (학습 평지와 비슷하게)")
    ap.add_argument("--no-ros", action="store_true",
                    help="측정용: ROS 노드를 만들지 않는다 (발행 · 구독 없음, cmd 는 항상 0). 같은 네트워크의 다른 로봇과 섞일 일이 없다")
    ap.add_argument("--match-train", default="",
                    help="(e) 물리 설정을 학습 env.yaml 값으로: all 또는 쉼표 목록 ccd, ext_forces, bounce, cylinder, damping,"
                         " depenetration, max_velocity, solver, asset (비교용 max_velocity_rad) (physx_match.py). 실행 중인 stage 에만 적용")
    ap.add_argument("--physx-report", default="",
                    help="점검: 장면 · 링크 · 관절에 실제로 적용된 물리 값을 이 JSON 에 저장")
    ap.add_argument("--asset", choices=("urdf", "isaaclab", "train"), default="urdf",
                    help="urdf: isaacpjt/assets/go2/go2_from_urdf.usd (기본). isaaclab: Isaac Sim 5.1 에셋 "
                         "Isaac/Robots/Unitree/Go2/go2.usd. train: 학습 env.yaml 의 usd_path (Isaac 6.1 IsaacLab/Robots/…/go2.usd)")
    ap.add_argument("--gait-log", default="",
                    help="이 디렉터리에 로봇별 50 Hz 기록 (<ns>_50hz.csv: 명령 · 자세 · 속도 · 발 접촉 · 토크 · 정책 출력 · 발밑 간격 · RTF)"
                         " 과 넘어짐 직전 3 초 (falls/<ns>_fall<N>.csv · .json) 를 저장 (기본 끔)")
    g = ap.add_argument_group("cmd_vel 다듬기 (데모용 임시 완화책, 모두 기본 끔)")
    g.add_argument("--cmd-smooth", nargs="?", const="full", default="", choices=("", *SMOOTH),
                   help=f"한꺼번에 켜기 (이름 없이 쓰면 full): {SMOOTH}. 아래 --cmd-* 를 같이 주면 그 값이 우선")
    g.add_argument("--cmd-deadband", type=float, default=None, help="|명령| 이 이하이면 0 [m/s, rad/s] (예 0.05)")
    g.add_argument("--cmd-max-vx", type=float, default=None, help="최대 전진 속도 [m/s] (예 0.5)")
    g.add_argument("--cmd-max-wz", type=float, default=None, help="최대 회전 속도 [rad/s] (예 0.6)")
    g.add_argument("--cmd-acc-vx", type=float, default=None, help="선속도 변화율 제한 [m/s²] (예 0.5)")
    g.add_argument("--cmd-acc-wz", type=float, default=None, help="회전 속도 변화율 제한 [rad/s²] (예 1.0)")
    g.add_argument("--cmd-min-vx", type=float, default=None,
                   help="0 < |vx| < 이 값인 명령을 내지 않는다: 0 또는 이 값으로 (예 0.3: nvidia 정책이 넘어지는 0.15~0.25 를 건너뜀)")
    g.add_argument("--cmd-turn-stop", type=float, default=None, help="|wz| 가 이보다 크면 vx = 0, 제자리 회전 [rad/s] (예 0.4)")
    g.add_argument("--cmd-arc-vx", type=float, default=None,
                   help="돌아야 할 때 제자리 회전 대신 이 속도 이상으로 걸으며 돈다 [m/s] (예 0.43, 옆 공간 약 1.6 m 필요)")
    ap.add_argument("--torch-threads", type=int, default=2,
                    help="torch CPU 스레드 수 (기본 2, 0 = torch 기본값 = 코어 수). 입력이 (N, 235) 로 작아서 스레드가 많으면"
                         " Kit · Flow 와 CPU 를 다퉈 오히려 느려진다 (불 + 창: 24 스레드 10.9 ms → 2 스레드 0.3 ms)")
    return ap.parse_args()


def _join_negative_values(argv, opts=("--spawns",)):
    """'--spawns -3.0,10,0;...' 처럼 값이 '-' 로 시작하면 argparse 가 옵션으로 읽으므로 '--spawns=값' 으로 붙인다."""
    out, i = [], 0
    while i < len(argv):
        if argv[i] in opts and i + 1 < len(argv):
            out.append(f"{argv[i]}={argv[i + 1]}")
            i += 2
        else:
            out.append(argv[i])
            i += 1
    return out


sys.argv[1:] = _join_negative_values(sys.argv[1:])
ARGS = parse_args()
try:
    FRICTION = resolve_friction(ARGS.friction, ARGS.match_train_friction)
    NAMES = parse_names(ARGS.names, ARGS.robots or None)
    if not NAMES:
        raise ValueError("--names 가 비었습니다")
    ARGS.robots = len(NAMES)
    SPAWNS = parse_spawns(ARGS.spawns, ARGS.robots)
    SHAPE = dict(SMOOTH.get(ARGS.cmd_smooth, {}))
    SHAPE.update({k: v for k in CmdShaper.KEYS
                  if (v := getattr(ARGS, f"cmd_{k}")) is not None})
    SHAPERS = [CmdShaper(**SHAPE) for _ in NAMES]
    CAM_RES = [parse_res(ARGS.cam_res_first)] + [parse_res(ARGS.cam_res)] * (ARGS.robots - 1)
except ValueError as e:
    raise SystemExit(f"[Multi] 인자 오류: {e}")
if ARGS.lidar_robots.strip().lower() == "all":
    LIDAR_NAMES = list(NAMES)
elif ARGS.lidar_robots.strip().lower() in ("", "none"):
    LIDAR_NAMES = []
else:
    LIDAR_NAMES = [n for n in parse_names(ARGS.lidar_robots) if n in NAMES]
LIDAR_LAYERS = [float(v) for v in ARGS.lidar_layers.split(",") if v.strip()]
sys.argv = sys.argv[:1]          # Kit 이 우리 인자를 해석하지 않게

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": ARGS.headless})

import carb.settings  # noqa: E402
import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.rotations import quat_to_rot_matrix  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

import front_cam  # noqa: E402
import person_cam  # noqa: E402
import victims  # noqa: E402
import friction_utils  # noqa: E402  (pxr 가 필요해서 SimulationApp 뒤)
import physx_match  # noqa: E402

try:
    MATCH = physx_match.parse_items(ARGS.match_train)
except ValueError as e:
    print(f"[Multi] 인자 오류: {e}", flush=True)
    simulation_app.close()
    raise SystemExit(2)
if "asset" in MATCH:
    ARGS.asset = "train"

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import rclpy  # noqa: E402
from geometry_msgs.msg import TransformStamped, Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import Empty  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster  # noqa: E402

ISAACPJT_DIR = Path(__file__).resolve().parent.parent
HOSPITAL_USD = str(ISAACPJT_DIR / "scenes" / "hospital_fire_disaster.usd")
GO2_TRAIN_USD = ("https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.1/Isaac/IsaacLab/"
                 "Robots/Unitree/Go2/go2.usd")          # 학습 env.yaml scene.robot.spawn.usd_path
GO2_URDF_USD = str(ISAACPJT_DIR / "assets" / "go2" / "go2_from_urdf.usd")
POLICY_PATH = ISAACPJT_DIR / "policies" / "go2" / "rough_2026" / "policy.pt"

# 아래 상수 · 함수 본문은 run_go2_ros_bridge.py 와 같다 (자기 몸 판정만 로봇별로 바뀜)
POLICY_JOINT_ORDER = [
    "FL_hip_joint", "FR_hip_joint", "RL_hip_joint", "RR_hip_joint",
    "FL_thigh_joint", "FR_thigh_joint", "RL_thigh_joint", "RR_thigh_joint",
    "FL_calf_joint", "FR_calf_joint", "RL_calf_joint", "RR_calf_joint",
]
DEFAULT_POS_BY_NAME = {
    "FL_hip_joint": 0.1, "RL_hip_joint": 0.1, "FR_hip_joint": -0.1, "RR_hip_joint": -0.1,
    "FL_thigh_joint": 0.8, "FR_thigh_joint": 0.8, "RL_thigh_joint": 1.0, "RR_thigh_joint": 1.0,
    "FL_calf_joint": -1.5, "FR_calf_joint": -1.5, "RL_calf_joint": -1.5, "RR_calf_joint": -1.5,
}
ACTION_SCALE = 0.25
SPAWN_Z = 0.44
OBS_DIM = 235
WAYPOINTS = [np.array(p, dtype=np.float32) for p in
             ([1.2, 2.8], [-2.8, 4.6], [-8.5, 5.0], [-15.0, 5.0], [-22.0, 5.1], [-15.0, 5.0], [-5.0, 4.8], [2.5, 2.2])]
GX = np.linspace(-0.8, 0.8, 17, dtype=np.float32)
GY = np.linspace(-0.5, 0.5, 11, dtype=np.float32)

LIDAR_ANG, LIDAR_AMIN, LIDAR_AMAX, LIDAR_INC = lidar_angles()
# 라이다 레이 시작 거리: 몸통 사각형 (Go2 길이 0.70, 폭 0.31 → 반 0.36 x 0.16) 을 나가는 지점
BODY_HALF_X, BODY_HALF_Y = 0.36, 0.16
LIDAR_START = [min(BODY_HALF_X / max(abs(math.cos(a)), 1e-6), BODY_HALF_Y / max(abs(math.sin(a)), 1e-6))
               for a in LIDAR_ANG]


def apply_rtx_disaster_settings():
    settings = carb.settings.get_settings()
    settings.set("/rtx/flow/enabled", True)
    settings.set("/rtx/flow/pathTracingEnabled", True)
    settings.set("/rtx/flow/rayTracedReflectionsEnabled", True)
    settings.set("/rtx/flow/rayTracedTranslucencyEnabled", True)
    settings.set("/rtx/flow/rayTracedShadowsEnabled", True)
    settings.set("/rtx/flow/maxBlocks", 8192)
    settings.set("/rtx/fog/enabled", True)
    settings.set("/rtx/fog/fogZup/enabled", True)
    settings.set_float_array("/rtx/fog/fogColor", [0.070, 0.045, 0.032])
    settings.set("/rtx/fog/fogColorIntensity", 1.25)
    settings.set("/rtx/fog/fogStartDist", 1.8)
    settings.set("/rtx/fog/fogEndDist", 16.5)
    settings.set("/rtx/fog/fogDistanceDensity", 0.78)
    settings.set("/rtx/fog/fogStartHeight", 3.4)
    settings.set("/rtx/fog/fogHeightDensity", 0.35)
    settings.set("/rtx/fog/fogHeightFalloff", 0.40)


def raycast_height_scan(scene_query, pos, yaw, own_prim):
    """17x11 (187-ray) 아래 방향 높이 스캔 (원본과 같음). own_prim 의 collision 만 뚫고 지나간다."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    scan = np.empty(11 * 17, dtype=np.float32)
    idx = 0
    ray_dir = (0.0, 0.0, -1.0)
    start_z = float(pos[2]) + 0.24
    for dy in GY:
        for dx in GX:
            wx = float(pos[0]) + cy * float(dx) - sy * float(dy)
            wy = float(pos[1]) + sy * float(dx) + cy * float(dy)
            z_cur = start_z
            hit_z = 0.0
            for _ in range(3):
                hit = scene_query.raycast_closest((wx, wy, z_cur), ray_dir, 2.5)
                if not hit["hit"]:
                    hit_z = 0.0
                    break
                if is_own_body(hit.get("collision", ""), own_prim):
                    z_cur = float(hit["position"][2]) - 0.02
                    continue
                hit_z = float(hit["position"][2])
                break
            scan[idx] = float(np.clip(float(pos[2]) - hit_z - 0.5, -1.0, 1.0))
            idx += 1
    return scan


def lidar_scan(scene_query, pos, yaw, own_prim, z, want_paths=False):
    """수평 360 레이 (몸체 yaw 기준 -π ~ π). → (ranges list, 맞은 collision 경로 list 또는 None)."""
    ox, oy = float(pos[0]), float(pos[1])
    ranges = [math.inf] * len(LIDAR_ANG)
    paths = [""] * len(LIDAR_ANG) if want_paths else None
    for i, a in enumerate(LIDAR_ANG):
        ang = yaw + a
        dx, dy = math.cos(ang), math.sin(ang)
        travelled = LIDAR_START[i]
        for _ in range(4):
            remain = LIDAR_RANGE_MAX + 0.01 - travelled
            if remain <= 0.0:
                break
            hit = scene_query.raycast_closest((ox + dx * travelled, oy + dy * travelled, z), (dx, dy, 0.0), remain)
            if not hit["hit"]:
                break
            d = travelled + float(hit["distance"])
            path = hit.get("collision", "")
            if is_own_body(path, own_prim):      # 흔들린 자기 다리: 그 너머로 다시
                travelled = d + 0.02
                continue
            ranges[i] = finish_range(d)
            if paths is not None:
                paths[i] = path
            break
    return ranges, paths


def compute_obstacle_avoid_command(scene_query, pos, yaw, goal_xy, height_scan, proj_gravity, prev_vx, own_prim):
    """원본 순찰 명령 (웨이포인트 + 앞쪽 5 레이 회피). 다른 로봇도 장애물."""
    to_goal = goal_xy - pos[:2]
    if float(np.linalg.norm(to_goal)) < 1e-3:
        return np.zeros(3, dtype=np.float32)
    target_yaw = math.atan2(float(to_goal[1]), float(to_goal[0]))
    yaw_err = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))
    ray_origin = (float(pos[0]), float(pos[1]), float(pos[2]) + 0.04)
    dists = []
    for a in (-0.65, -0.30, 0.0, 0.30, 0.65):
        ang = yaw + a
        hit = scene_query.raycast_closest(ray_origin, (math.cos(ang), math.sin(ang), 0.0), 2.2)
        if hit["hit"] and not is_own_body(hit.get("collision", ""), own_prim):
            dists.append(float(hit["distance"]))
        else:
            dists.append(2.2)
    left_clear = 0.5 * (dists[3] + dists[4])
    right_clear = 0.5 * (dists[0] + dists[1])
    center_clear = dists[2]
    avoid_wz = 0.0
    if center_clear < 1.25 or min(dists[1], dists[3]) < 0.95:
        avoid_wz = 1.05 if left_clear >= right_clear else -1.05
    wz = float(np.clip(1.15 * yaw_err + avoid_wz, -0.95, 0.95))
    front_grid = height_scan.reshape(11, 17)[:, 9:]
    difficulty = float(np.clip(float(np.std(front_grid)) * 5.0 + float(np.linalg.norm(proj_gravity[:2])) * 1.1, 0.0, 1.0))
    target_vx = (0.95 - 0.45 * difficulty) - 0.20 * abs(yaw_err)
    if center_clear < 0.65:
        target_vx = 0.25
    target_vx = float(np.clip(target_vx, 0.25, 1.05))
    return np.array([0.85 * prev_vx + 0.15 * target_vx, 0.0, wz], dtype=np.float32)


def stand_probe(scene_query, own_prim, z_ref):
    """pick_stand_pose 의 probe: 발밑 (±0.3, ±0.2 m) 바닥 높이와, 몸통 자리에 다른 물체가 있는지. 자기 몸은 무시."""
    foot = np.array([abs(float(dx)) <= 0.31 and abs(float(dy)) <= 0.21 for dy in GY for dx in GX])

    def probe(x, y, yaw):
        pos = (x, y, z_ref)
        ground = z_ref - 0.5 - raycast_height_scan(scene_query, pos, yaw, own_prim)[foot]
        lo, hi = float(ground.min()), float(ground.max())
        hits = []

        def report(hit):
            if not is_own_body(hit.collision, own_prim):
                hits.append(hit.collision)
                return False
            return True

        # 몸통 + 다리 자리: 길이 0.76, 폭 0.40, 바닥 위 0.14~0.54 m
        scene_query.overlap_box((0.38, 0.20, 0.20), (x, y, hi + 0.34),
                                (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)), report, False)
        return lo, hi, bool(hits)

    return probe


class Go2Unit:
    """로봇 한 대의 상태 (Isaac 핸들 · 관절 매핑 · 마지막 행동 · 명령 · 넘어짐 · trace)."""

    def __init__(self, idx, name, spawn, mode, cmd_timeout):
        self.idx = idx
        self.ns = name
        self.prim = robot_prim(name)
        self.odom_frame = frame_name(ARGS.odom_frame, self.ns)
        self.base_frame = frame_name(ARGS.base_frame, self.ns)
        self.lidar_frame = frame_name(ARGS.lidar_frame, self.ns)
        self.lidar = name in LIDAR_NAMES
        self.cam_pose = None                     # (시각, 위치, 자세): 앞쪽 카메라용
        self.next_dump = 0.0
        x, y, yaw = spawn
        self.spawn_pos = np.array([x, y, SPAWN_Z], dtype=np.float32)
        self.spawn_yaw = float(yaw)
        self.spawn_quat = np.array([math.cos(yaw * 0.5), 0.0, 0.0, math.sin(yaw * 0.5)], dtype=np.float32)
        self.holder = CmdVelHolder(limit=CMD_LIMIT, timeout=cmd_timeout)
        self.stand_gate = StandStillGate() if ARGS.stand_gate else None
        self.initial_cmd = np.array([0.65, 0.0, 0.0] if mode == "patrol" else [0.0, 0.0, 0.0], dtype=np.float32)
        self.base_command = self.initial_cmd.copy()
        self.last_action = np.zeros(12, dtype=np.float32)
        self.goal_idx = 0
        self.falls = 0
        self.crouch_s = 0.0
        self.gains_checked = False
        self.reset_requested = False
        self.shaper = SHAPERS[idx - 1]
        self.raw_cmd = (0.0, 0.0, 0.0)       # 마지막으로 받은 cmd_vel 그대로 (기록용)
        self.gait = self.gait_contacts = None
        self.tau_sub = []                    # 직전 정책 스텝의 물리 스텝별 (토크, 한계에 잘린 관절) (기록용)
        self.contact_sub = []
        self.upright_yaw = float(yaw)                     # 마지막으로 똑바로 서 있을 때의 방향 (넘어지면 몸이 돌아가므로)
        self.trail = deque(maxlen=INPLACE_TRAIL_LEN)      # 최근 똑바로 서 있던 (x, y, yaw), --fall-reset inplace 용
        self.robot = None
        self.trace = None
        self.pos = self.spawn_pos.copy()
        self.yaw = self.spawn_yaw

    def bind(self, robot):
        self.robot = robot
        dof_names = list(robot.dof_names)
        self.sim_to_pol = np.array([dof_names.index(n) for n in POLICY_JOINT_ORDER], dtype=np.int64)
        self.pol_to_sim = np.array([POLICY_JOINT_ORDER.index(n) for n in dof_names], dtype=np.int64)
        self.default_pos_pol = np.array([DEFAULT_POS_BY_NAME[n] for n in POLICY_JOINT_ORDER], dtype=np.float32)
        self.default_pos_sim = self.default_pos_pol[self.pol_to_sim]
        # 관절별 한계 (시뮬레이션 관절 순서)
        self.train_effort_sim = np.array(per_joint(TRAIN_EFFORT_LIMIT, dof_names), dtype=np.float32)
        self.sat_sim = np.array(per_joint(TRAIN_SATURATION_EFFORT, dof_names), dtype=np.float64)
        self.vlim_sim = np.array(per_joint(TRAIN_VELOCITY_LIMIT, dof_names), dtype=np.float64)
        if ARGS.actuator == "dcmotor" or ARGS.effort_limits == "train":
            self.max_effort_sim = self.train_effort_sim
        else:
            self.max_effort_sim = np.full(12, ORIGINAL_EFFORT, dtype=np.float32)
        self.target_sim = self.default_pos_sim.copy()
        return dof_names

    def note_upright(self, x, y, yaw, grav_z):
        """똑바로 서 있을 때 (기울기 약 18도 미만) 지나온 자리를 일정 간격으로 남긴다."""
        if grav_z >= -0.95:
            return
        self.upright_yaw = yaw
        if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) >= INPLACE_TRAIL_STEP:
            self.trail.append((x, y, yaw))

    def reset(self, pose=None):
        """pose = None 이면 시작 위치, (x, y, z, yaw) 면 그 자리에 기본 자세로 세운다."""
        if pose is None:
            place_pos, place_quat = self.spawn_pos, self.spawn_quat
            self.trail.clear()
            self.upright_yaw = self.spawn_yaw
        else:
            place_pos = np.array(pose[:3], dtype=np.float32)
            place_quat = np.array([math.cos(pose[3] * 0.5), 0.0, 0.0, math.sin(pose[3] * 0.5)], dtype=np.float32)
        ctrl = self.robot.get_articulation_controller()
        if ARGS.actuator == "dcmotor":
            # Isaac Lab 명시적 actuator: kp·kd 는 토크 계산에만 쓰고 PhysX 드라이브에는 0 을 넣는다
            # (actuator_base_cfg.py stiffness/damping 설명). PhysX 힘 상한은 USD 값 (= 학습 한계) 그대로.
            ctrl.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
        else:
            ctrl.set_gains(kps=np.full(12, TRAIN_STIFFNESS, dtype=np.float32),
                           kds=np.full(12, TRAIN_DAMPING, dtype=np.float32))
        ctrl.set_max_efforts(self.max_effort_sim)
        if not self.gains_checked:            # PhysX 에 실제로 들어간 게인 (dcmotor 는 0 이어야 이중 PD 가 아니다)
            kps, kds = (np.asarray(v).reshape(-1) for v in ctrl.get_gains())
            print(f"[Motor] {self.ns} actuator={ARGS.actuator} PhysX kp={sorted(set(kps.round(3).tolist()))} "
                  f"kd={sorted(set(kds.round(3).tolist()))}", flush=True)
            if ARGS.actuator == "dcmotor" and (np.any(kps != 0.0) or np.any(kds != 0.0)):
                raise RuntimeError("dcmotor 인데 PhysX 드라이브 게인이 0 이 아님")
            self.gains_checked = True
        self.robot.set_world_pose(position=place_pos, orientation=place_quat)
        self.robot.set_linear_velocity(np.zeros(3, dtype=np.float32))
        self.robot.set_angular_velocity(np.zeros(3, dtype=np.float32))
        self.robot.set_joint_positions(self.default_pos_sim)
        self.robot.set_joint_velocities(np.zeros(12, dtype=np.float32))
        self.goal_idx = 0
        self.crouch_s = 0.0
        self.last_action = np.zeros(12, dtype=np.float32)
        self.base_command = self.initial_cmd.copy()
        self.target_sim = self.default_pos_sim.copy()
        self.shaper.reset()
        self.tau_sub, self.contact_sub = [], []
        if self.stand_gate is not None:
            self.stand_gate.reset()

    def apply_dc_motor(self):
        """물리 스텝마다 (200 Hz, 물리 직전): 목표 관절 각도 → Isaac Lab DCMotor 토크 → set_joint_efforts.

        Isaac Lab 3.0.0rc1 과 대조 (isaaclab/actuators):
          - actuator_pd.py IdealPDActuator.compute: tau = kp (q_des - q) + kd (qd_des - qd) + tau_ff.
            Go2 과제는 위치 목표만 주므로 qd_des = 0, tau_ff = 0.
          - actuator_pd.py DCMotor._clip_effort → actuator_kernels.py dc_motor_clip: 속도별 토크 제한
              tau_max(qd) = min(stall (1 - qd / v_max), tau_cont),  tau_min(qd) = max(stall (-1 - qd / v_max), -tau_cont)
            → go2_multi_core.dc_motor_clip 이 같은 식 (단위 테스트 test_dc_motor_clip_matches_isaaclab_formula).
          - 값은 학습 params/env.yaml scene.robot.actuators.base_legs: kp 25, kd 0.5,
            hip · thigh 23.7 N·m / 30.1 rad/s, calf 45.43 N·m / 15.7 rad/s, stall = cont (ares_v1 · rough_2026 같음).
          - 명시적 actuator 라 PhysX 드라이브 kp = kd = 0 (actuator_base_cfg.py stiffness · damping 설명). reset() 에서 설정.
          - scene.write_data_to_sim 이 매 물리 스텝 직전에 부르는 것과 같이, 직전 물리 스텝이 끝난 q, qd 를 쓴다.
        """
        q = self.robot.get_joint_positions()
        qd = self.robot.get_joint_velocities()
        tau = dc_motor_effort(self.target_sim, q, qd, TRAIN_STIFFNESS, TRAIN_DAMPING,
                              self.sat_sim, self.vlim_sim, self.train_effort_sim)
        self.robot.set_joint_efforts(tau.astype(np.float32))
        if self.gait is not None:
            want = TRAIN_STIFFNESS * (self.target_sim - q) - TRAIN_DAMPING * qd
            self.tau_sub.append((tau, np.abs(want - tau) > 1e-3))

    def gait_row(self, t, rtf, pos, R, lin_b, ang_b, grav, scan, action):
        """--gait-log 한 줄. 토크는 직전 4 물리 스텝 중 절댓값이 가장 큰 값, 접촉은 그중 한 번이라도 닿음."""
        roll, pitch, yaw = rpy_deg(R)
        row = {"t": t, "rtf": rtf, "cmd_rx": self.holder.count, "x": float(pos[0]), "y": float(pos[1]), "z": float(pos[2]),
               "roll_deg": roll, "pitch_deg": pitch, "yaw_deg": yaw, "tilt_deg": tilt_deg(grav[2])}
        row.update(zip(("raw_vx", "raw_vy", "raw_wz"), self.raw_cmd))
        row.update(zip(("cmd_vx", "cmd_vy", "cmd_wz"), (float(v) for v in self.base_command)))
        row.update(zip(("vx_b", "vy_b", "vz_b", "wx_b", "wy_b", "wz_b"), (float(v) for v in (*lin_b, *ang_b))))
        if scan is not None:                 # 스캔 = z - 바닥 - 0.5 → 몸과 바닥 사이 간격 [m]
            row["clear_mean"], row["clear_min"] = float(np.mean(scan)) + 0.5, float(np.min(scan)) + 0.5
        if self.contact_sub:
            hit = np.any(np.array(self.contact_sub), axis=0)
            row.update({f"contact_{f}": int(h) for f, h in zip(self.gait_feet, hit)})
        if self.tau_sub:
            tau = np.array([s[0] for s in self.tau_sub])[:, self.sim_to_pol]
            peak = tau[np.argmax(np.abs(tau), axis=0), np.arange(12)]
            row.update({f"tau_{j}": float(v) for j, v in zip(JOINTS, peak)})
            row["tau_ratio_max"] = float(np.max(np.abs(peak) / self.train_effort_sim[self.sim_to_pol]))
            row["tau_sat"] = int(np.any([s[1] for s in self.tau_sub]))
        if action is not None:
            row.update({f"act_{j}": float(v) for j, v in zip(JOINTS, action)})
        return row


class MultiRosIO:
    """노드 하나에 로봇별 cmd_vel 구독 · odom 발행, TF 는 한 broadcaster 로 묶어 보낸다."""

    def __init__(self, units, mode, clock_fn):
        rclpy.init()
        self.node = rclpy.create_node("go2_multi_bridge")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.clock_fn = clock_fn                 # 시뮬레이션 시간 [s] (cmd_vel 수신 시각 · 타임아웃 기준)
        self.tf = TransformBroadcaster(self.node)
        self.tf_static = StaticTransformBroadcaster(self.node)
        self.clock_pub = self.node.create_publisher(Clock, "/clock", 10)
        self.odom_pubs, self.scan_pubs, self.multi_pubs = {}, {}, {}
        statics = []
        for u in units:
            self.odom_pubs[u.idx] = self.node.create_publisher(Odometry, f"/{u.ns}/odom", 10)
            if u.lidar:
                self.scan_pubs[u.idx] = self.node.create_publisher(LaserScan, f"/{u.ns}/scan", 10)
                st = TransformStamped()
                st.header.frame_id = u.base_frame
                st.child_frame_id = u.lidar_frame
                st.transform.translation.z = float(ARGS.lidar_height - BASE_NOMINAL_HEIGHT)
                st.transform.rotation.w = 1.0
                statics.append(st)
            if LIDAR_LAYERS and u.lidar:
                self.multi_pubs[u.idx] = self.node.create_publisher(LaserScan, f"/{u.ns}/scan_obstacles", 10)
            for cam in [m for m, on in ((front_cam, ARGS.front_cam), (person_cam, ARGS.person_cam)) if on]:
                for parent, child, xyz, q in cam.static_transforms(u.ns, u.base_frame):
                    st = TransformStamped()
                    st.header.frame_id, st.child_frame_id = parent, child
                    tr, ro = st.transform.translation, st.transform.rotation
                    tr.x, tr.y, tr.z = (float(v) for v in xyz)
                    ro.x, ro.y, ro.z, ro.w = (float(v) for v in q)
                    statics.append(st)
            if mode == "ros":
                self.node.create_subscription(Twist, f"/{u.ns}/cmd_vel", self._make_cb(u), 10)
            self.node.create_subscription(Empty, f"/{u.ns}/reset_pose", self._make_reset_cb(u), 10)
            print(f"[ROS] {u.prim}: sub /{u.ns}/cmd_vel  pub /{u.ns}/odom"
                  + (f" /{u.ns}/scan ({u.lidar_frame}, 바닥 위 {ARGS.lidar_height:.2f} m)" if u.lidar else " (라이다 끔)")
                  + f"  TF {u.odom_frame} → {u.base_frame}", flush=True)
        if statics:
            self.tf_static.sendTransform(statics)
        print(f"[ROS] node /go2_multi_bridge mode={mode} ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')} "
              f"rclpy={rclpy.__file__}", flush=True)

    @staticmethod
    def _make_reset_cb(unit):
        def cb(_msg):
            unit.reset_requested = True      # 물리 콜백에서 처리 (다음 정책 스텝)
        return cb

    def _make_cb(self, unit):
        def cb(msg):
            unit.raw_cmd = (float(msg.linear.x), float(msg.linear.y), float(msg.angular.z))
            unit.holder.on_cmd(self.clock_fn(), msg.linear.x, msg.linear.y, msg.angular.z)
        return cb

    def spin(self, max_callbacks):
        for _ in range(max_callbacks):
            self.executor.spin_once(timeout_sec=0)

    @staticmethod
    def _stamp(msg_stamp, t):
        msg_stamp.sec, msg_stamp.nanosec = sim_stamp(t)

    def publish_clock(self, t):
        c = Clock()
        self._stamp(c.clock, t)
        self.clock_pub.publish(c)

    def publish_scan(self, u, t, ranges, pub=None):
        m = LaserScan()
        self._stamp(m.header.stamp, t)
        m.header.frame_id = u.lidar_frame
        m.angle_min, m.angle_max, m.angle_increment = LIDAR_AMIN, LIDAR_AMAX, LIDAR_INC
        m.time_increment = 0.0
        m.scan_time = 1.0 / ARGS.lidar_rate
        m.range_min, m.range_max = LIDAR_RANGE_MIN, LIDAR_RANGE_MAX
        m.ranges = [float(r) for r in ranges]
        (pub or self.scan_pubs[u.idx]).publish(m)

    def publish(self, items, t):
        """items: [(unit, pos, quat_wxyz, lin_vel_b, ang_vel_b)], t = 시뮬레이션 시간 [s]"""
        stamp = Clock().clock
        self._stamp(stamp, t)
        tfs = []
        for u, pos, quat, lin_b, ang_b in items:
            w, x, y, z = (float(v) for v in quat)
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = u.odom_frame
            odom.child_frame_id = u.base_frame
            p = odom.pose.pose
            p.position.x, p.position.y, p.position.z = float(pos[0]), float(pos[1]), float(pos[2])
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = x, y, z, w
            tw = odom.twist.twist
            tw.linear.x, tw.linear.y, tw.linear.z = (float(v) for v in lin_b)
            tw.angular.x, tw.angular.y, tw.angular.z = (float(v) for v in ang_b)
            self.odom_pubs[u.idx].publish(odom)
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = u.odom_frame
            tf.child_frame_id = u.base_frame
            tf.transform.translation.x, tf.transform.translation.y = float(pos[0]), float(pos[1])
            tf.transform.translation.z = float(pos[2])
            r = tf.transform.rotation
            r.x, r.y, r.z, r.w = x, y, z, w
            tfs.append(tf)
        if tfs:
            self.tf.sendTransform(tfs)

    def close(self):
        try:
            self.executor.remove_node(self.node)
            self.node.destroy_node()
        finally:
            rclpy.try_shutdown()


class NullRosIO:
    """--no-ros: MultiRosIO 자리를 채우기만 한다 (rclpy.init 을 부르지 않으므로 네트워크를 쓰지 않음)."""

    def __init__(self):
        self.multi_pubs = {}
        print("[ROS] --no-ros: ROS 노드 없음 (cmd 0)", flush=True)

    def publish_clock(self, t):
        pass

    def publish_scan(self, u, t, ranges):
        pass

    def publish(self, items, t):
        pass

    def spin(self, max_callbacks):
        pass

    def close(self):
        pass


OBS_SLICES = {"lin_vel": slice(0, 3), "ang_vel": slice(3, 6), "gravity": slice(6, 9), "command": slice(9, 12),
              "joint_pos": slice(12, 24), "joint_vel": slice(24, 36), "last_action": slice(36, 48),
              "height_scan": slice(48, 235)}


def load_obs_override(text):
    """'item[,item]=A.json' → [(slice, 값 배열)] (점검용)."""
    if not text:
        return None
    items, path = text.split("=", 1)
    with open(os.path.expanduser(path), encoding="utf-8") as fh:
        ref = np.array(json.load(fh)["obs"], dtype=np.float32)
    out = [(OBS_SLICES[k.strip()], ref[OBS_SLICES[k.strip()]]) for k in items.split(",")]
    print(f"[ObsDump] 관측 고정: {items} ← {path}", flush=True)
    return out


OBS_DUMP = {"series": [], "snap": None}
sim_ref = {}           # main() 의 sim dict (obs_dump_step 이 check_done 을 켠다)
OBS_OVERRIDE = None


def track_link_speed(u, now):
    """--obs-dump: 물리 스텝마다 첫 로봇 링크의 최대 선 · 각 속도 (읽기만). 최대 속도 제한에 닿는지 보는 값."""
    v = u.robot._articulation_view._physics_view.get_link_velocities()
    v = np.asarray(v.numpy() if hasattr(v, "numpy") else v, dtype=float).reshape(-1, 6)
    names = u.robot._articulation_view.body_names
    peak = OBS_DUMP.setdefault("peak", {})
    for key, part in (("linear_mps", v[:, :3]), ("angular_radps", v[:, 3:])):
        s = np.linalg.norm(part, axis=1)
        k = int(np.argmax(s))
        if s[k] > peak.get(key, {"max": -1.0})["max"]:
            peak[key] = {"max": round(float(s[k]), 3), "link": names[k], "t": round(now, 3)}


def obs_dump_step(live0, obs0, act0, now):
    """--obs-dump: 첫 로봇의 관측 · 높이 · 관절각 기록, 끝나면 JSON 저장 후 종료 신호."""
    u, pos = live0[0], live0[1]
    q = live0[7]
    z = float(pos[2]) - ARGS.floor_z
    OBS_DUMP["series"].append([round(now, 3), z] + [float(v) for v in q] + [float(live0[6]), u.falls])
    if OBS_DUMP["snap"] is None and now >= ARGS.obs_dump_at:
        OBS_DUMP["snap"] = {"t": now, "obs": [float(v) for v in obs0], "action": [float(v) for v in act0],
                            "base_height": z, "joint_pos": [float(v) for v in q], "joint_names": POLICY_JOINT_ORDER,
                            "default_pos": [float(v) for v in u.default_pos_pol]}
        print(f"[ObsDump] t={now:.2f}s 관측 저장 (몸 높이 {z:.3f} m)", flush=True)
    if now >= ARGS.obs_dump_until:
        out = dict(OBS_DUMP["snap"] or {})
        out.update({"source": "bridge", "asset": ARGS.asset, "actuator": ARGS.actuator,
                    "friction": FRICTION,
                    "stand_gate": ARGS.stand_gate, "override": ARGS.obs_override,
                    "control_loop": ARGS.control_loop, "match": MATCH, "ground_plane": ARGS.ground_plane, "policy": ARGS.policy, "falls": u.falls,
                    "peak_link_speed": OBS_DUMP.get("peak"),
                    "series_cols": ["t", "base_height"] + POLICY_JOINT_ORDER + ["yaw", "falls"], "series": OBS_DUMP["series"]})
        with open(os.path.expanduser(ARGS.obs_dump), "w", encoding="utf-8") as fh:
            json.dump(out, fh)
        print(f"[ObsDump] 저장 {ARGS.obs_dump}", flush=True)
        sim_ref["check_done"] = True


def set_solver_iters(stage, u):
    """로봇 articulation root 의 PhysX 솔버 반복 횟수를 출력하고, --solver-iters 가 있으면 바꾼다."""
    from pxr import PhysxSchema

    roots = [p for p in Usd.PrimRange(stage.GetPrimAtPath(u.prim)) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    for rp in roots:
        api = PhysxSchema.PhysxArticulationAPI.Apply(rp)
        old = (api.GetSolverPositionIterationCountAttr().Get(), api.GetSolverVelocityIterationCountAttr().Get())
        if ARGS.solver_iters:
            pi, vi = (int(v) for v in ARGS.solver_iters.split(","))
            api.CreateSolverPositionIterationCountAttr().Set(pi)
            api.CreateSolverVelocityIterationCountAttr().Set(vi)
        new = (api.GetSolverPositionIterationCountAttr().Get(), api.GetSolverVelocityIterationCountAttr().Get())
        print(f"[Solver] {u.ns} {rp.GetPath()} 위치 · 속도 반복 {old} → {new}", flush=True)
    if not roots:
        print(f"[Solver] {u.ns} articulation root 없음 ({u.prim})", flush=True)


def clear_spawn_debris(stage, spawn_xy, cam_xy):
    """원본처럼 밝은 조명은 줄이고, 모든 spawn (1.55 m) 과 처음 카메라 (1.35 m) 주변 잔해를 치운다.
    --clear-debris low 면 라이다 높이보다 낮은 잔해도, all 이면 Collapse · OverturnedProps · Chunks 를 모두 치운다 (Rubble 바닥 · 불은 남긴다)."""
    removed = []
    xf_cache = UsdGeom.XformCache()
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy])
    low_top = ARGS.floor_z + ARGS.lidar_height + 0.05     # 꼭대기만 살짝 걸리는 조각 (윗면 0.31 m) 도 라이다에 거의 안 보여 부딪혔다

    def is_low(prim):                # --clear-debris low: 윗면이 low_top 보다 낮음
        box = bbox.ComputeWorldBound(prim).ComputeAlignedRange()
        if box.IsEmpty():
            return False
        if float(box.GetMax()[2]) < low_top:
            return True
        top = -math.inf              # 기울어진 물체는 상자가 실제보다 높게 나온다 → 꼭짓점으로 다시 잰다
        for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()):
            if p.IsA(UsdGeom.Mesh):
                m = np.array(xf_cache.GetLocalToWorldTransform(p))
                v = np.array(UsdGeom.Mesh(p).GetPointsAttr().Get() or np.empty((0, 3)), dtype=float).reshape(-1, 3)
                if len(v):
                    top = max(top, float((v @ m[:3, 2] + m[3, 2]).max()))
            elif p.IsA(UsdGeom.Gprim):
                return False         # 메시가 아닌 모양은 상자 결과를 따른다
        return math.isfinite(top) and top < low_top

    to_remove = []
    for prim in stage.Traverse():
        pstr = str(prim.GetPath())
        if pstr.startswith("/World/Hospital/"):
            if prim.IsA(UsdLux.LightAPI) or "Light" in prim.GetTypeName():
                inten = prim.GetAttribute("inputs:intensity") or prim.GetAttribute("intensity")
                if inten and inten.IsValid():
                    val = inten.Get()
                    if isinstance(val, (int, float)) and val > 25.0:
                        inten.Set(float(val) * 0.06)
        elif (pstr.startswith("/World/Disaster/OverturnedProps/") or pstr.startswith("/World/Disaster/Collapse/")
              or (ARGS.clear_debris in ("low", "all", "bare") and pstr.startswith("/World/Disaster/Chunks/"))
              or (ARGS.clear_debris in ("low", "bare") and (pstr.startswith("/World/Disaster/Rubble/")
                                                   or pstr.startswith("/World/Disaster/Embers/")))):
            if prim.GetParent().GetName() in ("OverturnedProps", "Collapse", "Chunks", "Rubble", "Embers"):
                t = xf_cache.GetLocalToWorldTransform(prim).ExtractTranslation()
                tx, ty = float(t[0]), float(t[1])
                near_spawn = any(math.hypot(tx - sx, ty - sy) < 1.55 for sx, sy in spawn_xy)
                near_cam = cam_xy is not None and math.hypot(tx - cam_xy[0], ty - cam_xy[1]) < 1.35
                if near_spawn or near_cam or ARGS.clear_debris in ("all", "bare") or (ARGS.clear_debris == "low" and is_low(prim)):
                    to_remove.append(prim.GetPath())
    for rp in to_remove:
        stage.RemovePrim(rp)
        removed.append(str(rp))
    return removed


def use_ground_plane(stage):
    """병원 · 재난 prim 을 끄고 (파일에는 저장하지 않음) 충돌 평면 하나를 놓는다. 마찰 material 은 묶지 않는다 (병원 바닥과 같은 조건)."""
    off = []
    for path in ("/World/Hospital", "/World/Disaster"):
        prim = stage.GetPrimAtPath(path)
        if prim:
            prim.SetActive(False)
            off.append(path)
    left = [str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]
    plane = UsdGeom.Plane.Define(stage, "/World/FlatGround")
    plane.CreateAxisAttr("Z")
    plane.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, float(ARGS.floor_z)))
    UsdPhysics.CollisionAPI.Apply(plane.GetPrim())
    print(f"[Multi] --ground-plane: {off} 끔, 평면 바닥 z = {ARGS.floor_z}. 남은 다른 충돌체 {len(left)} 개 {left[:5]}", flush=True)


def cam_pose(pos, yaw):
    eye = np.array([pos[0] - 2.8 * math.cos(yaw), pos[1] - 2.8 * math.sin(yaw), 1.40])
    tgt = np.array([pos[0] + 1.5 * math.cos(yaw), pos[1] + 1.5 * math.sin(yaw), 0.45])
    return eye, tgt


def find_feet(stage, root):
    """로봇 아래 발 강체 (*_foot), 없으면 종아리 (*_calf). → (경로 목록, 종류)."""
    bodies = [p for p in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies())
              if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    for suffix in ("_foot", "_calf"):
        got = sorted(str(p.GetPath()) for p in bodies if p.GetName().endswith(suffix))
        if len(got) == 4:
            return got, suffix[1:]
    return [], ""


def log_original_friction(stage, units):
    """시작할 때 발 충돌체 · 로봇 아래 바닥의 physics material 을 출력 (원래 값 기록)."""
    sq = omni.physx.get_physx_scene_query_interface()
    for u in units:
        x, y = float(u.spawn_pos[0]), float(u.spawn_pos[1])
        pts = [(x + dx, y + dy, 0.8) for dx, dy in ((0, 0), (0.5, 0), (-0.5, 0), (0, 0.3), (0, -0.3))]
        floors = friction_utils.floor_prims_below(sq, pts, skip_prefixes=("/World/Go2_",))
        print(f"[Friction] {u.ns} 시작 후 (바닥은 원래 값 그대로, 발은 "
              f"{FRICTION['label']}). 아래 바닥 prim: {floors}", flush=True)
        friction_utils.describe_friction(stage, u.prim, floors, log=lambda m: print(m, flush=True))


def dump_scan(u, t, pos, yaw, z, ranges, paths):
    """시험용 라이다 한 장: 거리 + 맞은 collision prim (PNG 그리기 · I빔 · 바닥 확인)."""
    import json
    out = {"ns": u.ns, "sim_time": round(t, 3), "pose": [float(pos[0]), float(pos[1]), float(yaw)],
           "base_z": float(pos[2]), "lidar_z": z, "lidar_height": ARGS.lidar_height,
           "angle_min": LIDAR_AMIN, "angle_increment": LIDAR_INC, "range_min": LIDAR_RANGE_MIN,
           "range_max": LIDAR_RANGE_MAX,
           "ranges": [r if math.isfinite(r) else (None if r > 0 else -1.0) for r in ranges], "hits": paths}
    path = os.path.join(ARGS.lidar_dump, f"scan_{u.ns}_{t:08.2f}.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f)


class _MainWindow:
    """원래 있던 큰 화면 (Viewport 창) 을 추적 창 하나로 쓴다"""

    def __init__(self):
        import omni.ui as ui
        from omni.kit.viewport.utility import get_active_viewport
        self.viewport_api = get_active_viewport()
        self.ui = ui.Workspace.get_window("Viewport")


class FollowCamView:
    """로봇 하나의 3인칭 추적 카메라 prim + 뷰포트 창. 위치 · yaw 만 지수 평활로 따라간다 (걸음 흔들림 없음)."""

    def __init__(self, stage, unit, k, res):
        from omni.kit.viewport.utility import create_viewport_window
        self.unit = unit
        self.path = f"/World/FollowCams/{unit.ns}"
        cam = UsdGeom.Camera.Define(stage, self.path)
        cam.CreateFocalLengthAttr(14.0)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 500.0))
        self.op = UsdGeom.Xformable(cam).AddTransformOp()
        self.smoother = FollowCamSmoother(unit.spawn_pos[0], unit.spawn_pos[1], unit.spawn_yaw,
                                          back=1.5, up=0.8, look_z=0.30)
        self._set(*self.smoother.pose())
        w, h = res
        if ARGS.only_follow_cams and k == 0:
            self.window = _MainWindow()
            self.window.viewport_api.camera_path = self.path
        else:
            self.window = create_viewport_window(name=f"Follow {unit.ns}", width=w, height=h + 40,
                                                 position_x=40 + k * 40, position_y=60 + k * (h + 80), camera_path=self.path)
            if ARGS.only_follow_cams:                        # 큰 화면을 나눠 오른쪽에 붙인다
                import omni.ui as ui
                for name in ("Content", "Console", "Stage", "Property", "Render Settings"):
                    panel = ui.Workspace.get_window(name)
                    if panel is not None:
                        panel.visible = False
                main = ui.Workspace.get_window("Viewport")
                if main is not None:
                    simulation_app.update()
                    self.window.dock_in(main, ui.DockPosition.RIGHT, 1.0 / (k + 1))
        self.res = res
        if self.window is not None:
            vp = self.window.viewport_api
            vp.set_texture_resolution(res)
            self.res = tuple(int(v) for v in vp.resolution)

    def _set(self, eye, tgt):
        view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*tgt), Gf.Vec3d(0.0, 0.0, 1.0))
        self.op.Set(view.GetInverse())

    def update(self, dt):
        u = self.unit
        self._set(*self.smoother.update(float(u.pos[0]), float(u.pos[1]), float(u.yaw), dt))


def overview_pose(spawns):
    """메인 뷰포트용: 모든 spawn 을 비스듬히 내려다보는 시점."""
    cx = sum(s[0] for s in spawns) / len(spawns)
    cy = sum(s[1] for s in spawns) / len(spawns)
    spread = max([math.hypot(s[0] - cx, s[1] - cy) for s in spawns] + [2.0])
    d = 3.0 + 1.6 * spread
    return np.array([cx - d, cy - d, 2.0 + 1.4 * d]), np.array([cx, cy, 0.0])


def write_check_results(units, partial=False):
    import json
    out_dir = os.path.expanduser(ARGS.policy_check)
    os.makedirs(out_dir, exist_ok=True)
    label = ARGS.check_label or (f"hospital_{ARGS.asset}_{ARGS.actuator}_"
                                 f"{FRICTION['label']}fric")
    per = []
    for u in units:
        u.recorder.write_csv(os.path.join(out_dir, f"{label}_{u.ns}.csv"))
        per.append(u.recorder.summary())
    extra = {"asset": ARGS.asset, "actuator": ARGS.actuator, "friction": FRICTION["label"],
             "floor": "hospital", "partial": partial}
    mean = write_summary(os.path.join(out_dir, f"{label}_summary.csv"), label, per, extra)
    with open(os.path.join(out_dir, f"{label}_summary.json"), "w", encoding="utf-8") as f:
        json.dump({"label": label, **extra, "mean": mean, "robots": per}, f, indent=1)
    print(f"[Check] {label}: {json.dumps(mean, ensure_ascii=False)}", flush=True)


def write_spawn_poses(units):
    path = os.path.expanduser(ARGS.spawn_poses_out)
    rows = [{"name": u.ns, "x": float(u.spawn_pos[0]), "y": float(u.spawn_pos[1]), "yaw": u.spawn_yaw,
             "prim": u.prim, "odom_frame": u.odom_frame, "base_frame": u.base_frame, "lidar_frame": u.lidar_frame}
            for u in units]
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(spawn_poses_yaml(rows, time.strftime("%Y-%m-%d %H:%M:%S") + " run_go2_multi_bridge.py"))
    return path


def main():
    mode = ARGS.mode
    n = ARGS.robots
    units = [Go2Unit(i + 1, NAMES[i], SPAWNS[i], mode, ARGS.cmd_timeout) for i in range(n)]
    gap = min_spawn_gap(SPAWNS)
    print(f"[Multi] robots={n} names={NAMES} mode={mode} fire={'off' if ARGS.no_fire else 'on'} "
          f"headless={ARGS.headless} realtime={'off' if ARGS.no_realtime else 'on'} "
          f"spawns={[tuple(round(v, 2) for v in s) for s in SPAWNS]} min_gap={gap:.2f} m", flush=True)
    if gap < 1.0:
        print(f"[Multi] 경고: spawn 사이 거리 {gap:.2f} m < 1.0 m (Go2 길이 약 0.7 m)", flush=True)
    if ARGS.torch_threads > 0:
        torch.set_num_threads(ARGS.torch_threads)

    if ARGS.no_fire:
        carb.settings.get_settings().set("/rtx/flow/enabled", False)
    else:
        enable_extension("omni.flowusd")
        simulation_app.update()
        apply_rtx_disaster_settings()

    ctx = omni.usd.get_context()
    ctx.open_stage(HOSPITAL_USD)
    for _ in range(5):
        simulation_app.update()
    if ARGS.no_fire:
        carb.settings.get_settings().set("/rtx/flow/enabled", False)
    else:
        apply_rtx_disaster_settings()
    stage = ctx.get_stage()

    cam_i = NAMES.index(ARGS.cam_robot) if ARGS.cam_robot in NAMES else min(max(int(ARGS.cam_robot), 1), n) - 1
    cam_eye0, cam_tgt0 = cam_pose(units[cam_i].spawn_pos, units[cam_i].spawn_yaw)
    removed = clear_spawn_debris(stage, [(s[0], s[1]) for s in SPAWNS],
                                 None if ARGS.headless else (float(cam_eye0[0]), float(cam_eye0[1])))
    if ARGS.clear_debris in ("all", "bare"):
        print(f"[Multi] --clear-debris all: 잔해 · 넘어진 소품 {len(removed)}개 모두 제거 (경로 추종 시험용)", flush=True)
    else:
        print(f"[Multi] spawn 주변 잔해 제거 {len(removed)}개: {removed}", flush=True)

    if ARGS.ground_plane:
        use_ground_plane(stage)

    if ARGS.victims:
        from isaacsim.storage.native import get_assets_root_path
        vcfg = victims.load(ARGS.victims)
        url = victims.spawn(stage, vcfg, get_assets_root_path() or "", ARGS.floor_z)
        print(f"[Multi] 생존자 {len(vcfg['victims'])}명 ({url}), 정답 → {victims.save_truth(vcfg, ARGS.victims_truth)}", flush=True)

    rendering_dt = 1.0 / 50.0
    physics_dt = 1.0 / 200.0
    decimation = 4
    world = World(stage_units_in_meters=1.0, physics_dt=physics_dt, rendering_dt=rendering_dt)

    if ARGS.asset == "isaaclab":
        from isaacsim.storage.native import get_assets_root_path
        root = get_assets_root_path()
        if not root:
            raise SystemExit("Isaac Sim 에셋 서버 (get_assets_root_path) 를 찾지 못했습니다")
        go2_usd = f"{root}/Isaac/Robots/Unitree/Go2/go2.usd"
    elif ARGS.asset == "train":
        go2_usd = GO2_TRAIN_USD
    else:
        go2_usd = GO2_URDF_USD
    print(f"[Multi] 걸음 설정: asset={ARGS.asset} ({go2_usd}) actuator={ARGS.actuator} "
          f"effort_limits={'train (DCMotor 는 항상 학습 한계)' if ARGS.actuator == 'dcmotor' else ARGS.effort_limits}",
          flush=True)
    for u in units:
        add_reference_to_stage(go2_usd, u.prim)
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint) and any(is_own_body(str(prim.GetPath()), u.prim) for u in units):
            drv = UsdPhysics.DriveAPI.Get(prim, "angular")
            if drv:
                drv.CreateTypeAttr("force")
    for u in units:
        robot = SingleArticulation(prim_path=u.prim, name=f"go2_{u.ns}",
                                   position=u.spawn_pos, orientation=u.spawn_quat)
        world.scene.add(robot)
        u.robot = robot
    for u in units:
        print(f"[SelfCol] {u.ns} 적용 전: {friction_utils.self_collision_report(stage, u.prim)}", flush=True)
    for u in units:           # 원래 발 마찰 (적용 전)
        print(f"[Friction] {u.ns} 원래 (적용 전):", flush=True)
        friction_utils.describe_friction(stage, u.prim, [], log=lambda m: print(m, flush=True))
    print(f"[Friction] 발 마찰 설정: {FRICTION}", flush=True)
    if FRICTION["static"] is not None:
        for u in units:       # 발 충돌체에만 combine max (바닥 · 씬 · 몸통은 그대로)
            friction_utils.apply_train_friction(stage, u.prim, static=FRICTION["static"], dynamic=FRICTION["dynamic"],
                                                material_path=f"/World/PhysicsMaterials/{FRICTION['label']}_{u.ns}",
                                                foot_only=True, log=lambda m: print(m, flush=True))
    for u in units:
        print(f"[SelfCol] {u.ns} 적용 후: {friction_utils.self_collision_report(stage, u.prim)}", flush=True)
    scene_path = world.get_physics_context().prim_path
    if MATCH:                 # (e) 학습 물리 설정에 맞추기
        physx_match.apply_scene(stage, scene_path, MATCH)
        for it in MATCH:
            for path, value in physx_match.CARB.get(it, ()):
                carb.settings.get_settings().set(path, value)
        for u in units:
            physx_match.apply_robot(stage, u.prim, MATCH)
        print(f"[Match] 학습 설정 적용: {MATCH}", flush=True)
    for u in units:           # 관절 솔버 반복 횟수 (점검: --solver-iters, 기본은 바꾸지 않음)
        set_solver_iters(stage, u)
    if ARGS.snap:
        from isaacsim.core.prims import RigidPrim
        su = units[0]
        snap_feet, _k = find_feet(stage, su.prim)
        su.snap_view = RigidPrim(prim_paths_expr=snap_feet, name="snap_feet")
        world.scene.add(su.snap_view)
        su.snap_feet = snap_feet
    if ARGS.policy_check:
        from isaacsim.core.prims import RigidPrim
        for u in units:
            feet, kind = find_feet(stage, u.prim)
            u.recorder = GaitRecorder(u.ns)
            u.feet = u.contacts = None
            if feet:
                # 디딤 = PhysX contact report 접촉 힘 > 1 N (Isaac Lab ContactSensor 기준), 물리 스텝마다
                u.feet = RigidPrim(prim_paths_expr=feet, name=f"feet_{u.ns}")
                u.contacts = friction_utils.FootContacts(stage, feet, u.prim)
                world.scene.add(u.feet)
            print(f"[Check] {u.ns} 발 미끄러짐 측정: {kind or '없음'} {feet}", flush=True)
    if ARGS.gait_log:
        for u in units:
            feet, _kind = find_feet(stage, u.prim)
            u.gait = GaitLog(os.path.expanduser(ARGS.gait_log), u.ns)
            u.gait_feet = [next((f for f in FEET if f"{f}_" in p.split("/")[-1]), p.split("/")[-1]) for p in feet]
            u.gait_contacts = friction_utils.FootContacts(stage, feet, u.prim) if feet else None
            print(f"[Gait] {u.ns} 50 Hz 기록 → {u.gait.path} (발 {u.gait_feet})", flush=True)
    print(f"[Multi] cmd_vel 다듬기: {units[0].shaper.describe()}", flush=True)
    world.reset()
    log_original_friction(stage, units)
    for u in units:
        names = u.bind(u.robot)
        print(f"[Multi] {u.prim} DOF: {names}", flush=True)
        print(f"[Multi] {u.prim} 힘 상한(PhysX): {[round(float(v), 2) for v in u.max_effort_sim]}", flush=True)

    def physx_report():       # 첫 명령 · reset 뒤 (게인 · 힘 상한까지 들어간 상태) 의 실제 값
        u = units[0]
        rep = physx_match.usd_report(stage, u.prim, scene_path)
        get = carb.settings.get_settings().get
        rep["carb"] = {k: get(k) for k in physx_match.CARB_REPORT}
        rep["physics_device"] = str(world.get_physics_context().device)
        rep["physics_dt"] = world.get_physics_dt()
        rep["asset"], rep["match"], rep["actuator"] = go2_usd, MATCH, ARGS.actuator
        rep["runtime"] = physx_match.runtime_report(u.robot._articulation_view, u.robot.dof_names)
        bad = physx_match.check_applied(rep, MATCH, get)
        x, y = float(u.spawn_pos[0]), float(u.spawn_pos[1])
        rep["floor_prims"] = friction_utils.floor_prims_below(      # 실제로 로봇 아래에 있는 바닥 (PhysX 레이캐스트)
            scene_query, [(x + dx, y + dy, 0.8) for dx, dy in ((0, 0), (0.5, 0), (-0.5, 0), (0, 0.3), (0, -0.3))],
            skip_prefixes=("/World/Go2_",))
        rep["floor_types"] = [str(stage.GetPrimAtPath(p).GetTypeName()) for p in rep["floor_prims"]]
        rep["ground_plane"] = ARGS.ground_plane
        if ARGS.ground_plane and rep["floor_prims"] != ["/World/FlatGround"]:
            bad.append(f"ground_plane: 바닥이 {rep['floor_prims']}")
        print(f"[Match] 로봇 아래 바닥: {rep['floor_prims']} {rep['floor_types']}", flush=True)
        rep["not_applied"] = bad
        print(f"[Match] 적용 확인: {'모두 맞음' if not bad else bad}, 링크 {rep['links']} 개, 총 질량 "
              f"{rep['runtime'].get('total_mass')} kg", flush=True)
        if ARGS.physx_report:
            with open(os.path.expanduser(ARGS.physx_report), "w", encoding="utf-8") as fh:
                json.dump(rep, fh, indent=1, ensure_ascii=False)

    policy_path = os.path.expanduser(ARGS.policy) if ARGS.policy else str(POLICY_PATH)
    policy = torch.jit.load(policy_path, map_location="cpu")
    policy.eval()
    print(f"[Multi] 정책 1 개 로드 (N={n} 묶음 추론): {policy_path}  torch threads={torch.get_num_threads()}",
          flush=True)

    scene_query = omni.physx.get_physx_scene_query_interface()

    fire_lights, emergency_lights = [], []
    lights_root = stage.GetPrimAtPath("/World/Disaster/Lights")
    if lights_root and lights_root.IsValid():
        for idx, child in enumerate(lights_root.GetChildren()):
            inten_attr = UsdLux.SphereLight(child).GetIntensityAttr()
            if not inten_attr or not inten_attr.IsValid():
                continue
            base_val = float(inten_attr.Get() or 36000.0)
            if child.GetName().startswith("FireLight_"):
                fire_lights.append((inten_attr, base_val, idx * 1.37))
            elif child.GetName().startswith("EmergencyRed_"):
                emergency_lights.append((inten_attr, base_val, idx * 0.9))

    follow_cams = []
    if not ARGS.headless:
        if ARGS.follow_cams:
            # 메인 뷰포트는 두 로봇을 함께 내려다보는 고정 시점, 로봇마다 추적 창
            ov_eye, ov_tgt = overview_pose(SPAWNS)
            set_camera_view(eye=ov_eye, target=ov_tgt)
            for k, u in enumerate(units):
                fc = FollowCamView(stage, u, k, CAM_RES[k])
                follow_cams.append(fc)
                print(f"[Multi] 추적 카메라 {fc.path} → 창 'Follow {u.ns}' {fc.res[0]}x{fc.res[1]}", flush=True)
        else:
            set_camera_view(eye=cam_eye0, target=cam_tgt0)
    elif ARGS.follow_cams:
        print("[Multi] --headless 라 --follow-cams 는 무시", flush=True)

    sim = {"time": 0.0, "physics_step": 0, "policy_step": 0, "first": True}
    globals()["sim_ref"] = sim
    globals()["OBS_OVERRIDE"] = load_obs_override(ARGS.obs_override)
    ros = NullRosIO() if ARGS.no_ros else MultiRosIO(units, mode, lambda: sim["time"])
    lidar_units = [u for u in units if u.lidar]
    lidar_sched = LidarSchedule(len(lidar_units), step_hz=1.0 / rendering_dt, rate_hz=ARGS.lidar_rate)
    lidar_slot = {u.idx: k for k, u in enumerate(lidar_units)}
    lidar_z = ARGS.floor_z + ARGS.lidar_height
    print(f"[Multi] 라이다 {[u.ns for u in lidar_units]} 높이 {ARGS.lidar_height:.2f} m (world z {lidar_z:.2f}), "
          f"{ARGS.lidar_rate:.0f} Hz = 정책 {lidar_sched.period} 스텝마다, 시작 스텝 {lidar_sched.offsets}", flush=True)
    if ARGS.lidar_dump:
        os.makedirs(ARGS.lidar_dump, exist_ok=True)
    if ARGS.spawn_poses_out:
        print(f"[Multi] 출발 pose 기록: {write_spawn_poses(units)}", flush=True)
    spin_n = ARGS.spin_per_frame if ARGS.spin_per_frame > 0 else max(2, n)
    print(f"[Multi] 프레임당 spin_once {spin_n} 회", flush=True)
    trace_dir = ARGS.trace or default_trace_dir()
    for u in units:
        u.trace = TraceWriter(os.path.join(trace_dir, f"{u.ns}.csv"), flush_every=1)
    print(f"[Multi] 지나간 길 기록: {trace_dir}/<ns>.csv", flush=True)

    perf_keys = ["loop", "step", "physx", "other", "cb", "state", "scan"] + \
                [f"scan_{u.ns}" for u in units] + ["lidar"] + [f"lidar_{u.ns}" for u in lidar_units] + \
                ["policy", "apply", "act", "pub", "spin", "cams", "frontcam"]
    perf = PerfLog(ARGS.perf_csv or default_perf_path(), period=ARGS.perf_period, keys=perf_keys)
    print(f"[Multi] 성능 로그: {perf.path} ({ARGS.perf_period:.0f} s 마다)", flush=True)

    # PhysX 시간 측정: pre / post step 이벤트 사이 시간에서, 그 사이에 돈 우리 콜백 시간을 뺀다
    px = {"pre": None, "cb_in": 0.0, "frame_ms": 0.0, "substeps": 0}
    pc = time.perf_counter

    def on_pre(_dt):
        px["pre"], px["cb_in"] = pc(), 0.0

    def on_post(_dt):
        if px["pre"] is not None:
            px["frame_ms"] += (pc() - px["pre"] - px["cb_in"]) * 1000.0
            px["substeps"] += 1
            px["pre"] = None

    physx_iface = omni.physx.get_physx_interface()
    subs = [physx_iface.subscribe_physics_on_step_events(on_pre, True, 0),
            physx_iface.subscribe_physics_on_step_events(on_post, False, 0)]
    cb_frame = {"ms": 0.0}

    # 제어 루프 (물리 200 Hz, 정책 = 물리 decimation 4 스텝마다 = 50 Hz)
    #   pre  : 물리 직전 콜백 하나에서 [4 스텝마다 관측 · 정책] → [토크]. 이전 방식.
    #          시각 (sim time) 은 콜백 앞에서 더하므로 관측 상태보다 1 물리 스텝 (5 ms) 앞선 값이 붙는다.
    #   post : 물리 직전 콜백 = [토크] 만, 물리 직후 이벤트 = [시각 갱신] → [4 스텝마다 관측 · 정책].
    #          Isaac Lab ManagerBasedRLEnv.step (manager_based_rl_env.py) 과 같은 순서:
    #            for _ in range(decimation): apply_action → scene.write_data_to_sim (DCMotor 토크) → sim.step → scene.update
    #            끝나고 observation_manager.compute() → 정책 → 다음 step() 의 4 스텝에 적용
    #          관측 상태와 시각이 같은 순간이고, 새 목표는 바로 다음 물리 스텝부터 4 스텝 동안 쓰인다.
    post_loop = ARGS.control_loop == "post"

    def start_if_first():
        if sim["first"]:
            for u in units:
                u.reset()
            sim["first"] = False
            return True
        return False

    def motor_step():
        if ARGS.actuator == "dcmotor":
            t = pc()
            for u in units:
                u.apply_dc_motor()
            perf.add("act", (pc() - t) * 1000.0)

    rtf_win = []                              # (벽시계, 시뮬레이션 시각) 최근 1 s

    def rtf_now(t_sim):
        w = pc()
        rtf_win.append((w, t_sim))
        while len(rtf_win) > 2 and w - rtf_win[0][0] > 1.0:
            rtf_win.pop(0)
        dw = w - rtf_win[0][0]
        return (t_sim - rtf_win[0][1]) / dw if dw > 0.2 else None

    def slip_step(step_size):
        for u in units:
            if u.gait_contacts is not None and not sim["first"]:
                u.contact_sub.append(list(u.gait_contacts.update(step_size)))
        if ARGS.policy_check and not sim["first"]:
            for u in units:       # 디딤 중 발 미끄러짐: contact report 는 한 물리 스텝만 남아서 매 스텝 읽는다
                if u.contacts is not None:
                    st = u.contacts.update(step_size)
                    fv = u.feet.get_linear_velocities()
                    u.recorder.add_slip(sim["time"], [float(np.hypot(v[0], v[1])) for v in fv], st, step_size)

    def policy_step():
        if control_loop_due(sim["physics_step"], decimation):
            now = sim["time"]                     # 명령 타임아웃 · 넘어짐 뒤 정지 모두 시뮬레이션 시간 기준
            # 1. 상태 읽기 (N 대)
            t = pc()
            live = []
            rtf = rtf_now(now) if ARGS.gait_log else None
            for u in units:
                if u.reset_requested:
                    u.reset_requested = False
                    print(f"[Multi] {u.ns} reset_pose 요청: 시작 위치로 (넘어짐으로 세지 않음)", flush=True)
                    u.holder.hold_zero(now, ARGS.reset_hold)
                    u.reset()
                    continue
                pos, quat = u.robot.get_world_pose()
                R_wb = quat_to_rot_matrix(quat)
                R_bw = R_wb.T
                lin_b = (R_bw @ u.robot.get_linear_velocity()).astype(np.float32)
                ang_b = (R_bw @ u.robot.get_angular_velocity()).astype(np.float32)
                grav = (R_bw @ np.array([0.0, 0.0, -1.0], dtype=np.float32)).astype(np.float32)
                yaw = math.atan2(float(R_wb[1, 0]), float(R_wb[0, 0]))
                u.crouch_s = (u.crouch_s + 0.02) if float(pos[2]) < 0.21 else 0.0
                if float(grav[2]) > -0.25 or float(pos[2]) < 0.05 or u.crouch_s >= 2.0:
                    u.falls += 1
                    why = fall_reasons(grav[2], pos[2], u.crouch_s)
                    if u.gait is not None:
                        u.gait.add(u.gait_row(now, rtf, pos, R_wb, lin_b, ang_b, grav, None, None))
                        saved = u.gait.fall(u.falls, now, why, {"pos": [round(float(v), 3) for v in pos],
                                                                "cmd": [round(float(v), 3) for v in u.base_command]})
                        print(f"[Gait] {u.ns} 넘어짐 #{u.falls} 직전 3 s → {saved}", flush=True)
                    if ARGS.policy_check:
                        u.recorder.fell()
                    place, where = None, "시작 위치로"
                    if ARGS.fall_reset == "inplace":
                        fall = (float(pos[0]), float(pos[1]), u.upright_yaw)
                        place, i = pick_stand_pose(fall, u.trail, stand_probe(scene_query, u.prim, max(float(pos[2]), 0.3)))
                        if place is None:
                            where = "주변이 모두 막혀 시작 위치로"
                        else:
                            where = ("그 자리" if i == 0 else f"그 자리가 막혀 {math.dist(place[:2], fall[:2]):.2f} m 떨어진 지나온 자리") + \
                                    f" ({place[0]:.2f}, {place[1]:.2f}, {place[2]:.2f}, yaw {place[3]:.2f}) 에서"
                    print(f"[Multi] {u.ns} 넘어짐 #{u.falls}: t={sim['time']:.1f}s pos=({float(pos[0]):.2f}, "
                          f"{float(pos[1]):.2f}, {float(pos[2]):.2f}) cmd=({float(u.base_command[0]):.2f}, "
                          f"{float(u.base_command[2]):.2f}) → {u.ns} 만 {where} reset, cmd 0 "
                          f"({ARGS.reset_hold:.1f}s), 원인: {' · '.join(why)}", flush=True)
                    u.holder.hold_zero(now, ARGS.reset_hold)
                    u.reset(place)
                    continue
                u.note_upright(float(pos[0]), float(pos[1]), yaw, float(grav[2]))
                q = u.robot.get_joint_positions().astype(np.float32)[u.sim_to_pol]
                qd = u.robot.get_joint_velocities().astype(np.float32)[u.sim_to_pol]
                live.append((u, pos, quat, lin_b, ang_b, grav, yaw, q, qd))
            perf.add("state", (pc() - t) * 1000.0)

            if live:
                # 2. 로봇별 높이 스캔
                scans = []
                t_all = pc()
                for u, pos, _q, _l, _a, _g, yaw, _jq, _jqd in live:
                    t = pc()
                    scans.append(raycast_height_scan(scene_query, pos, yaw, u.prim))
                    perf.add(f"scan_{u.ns}", (pc() - t) * 1000.0)
                perf.add("scan", (pc() - t_all) * 1000.0)

                # 3. 명령 + 관측 (N, 235) → 한 번 추론
                obs = np.empty((len(live), OBS_DIM), dtype=np.float32)
                for k, ((u, pos, _q, lin_b, ang_b, grav, yaw, jq, jqd), scan) in enumerate(zip(live, scans)):
                    if mode == "patrol":
                        goal_xy = WAYPOINTS[u.goal_idx]
                        if float(np.linalg.norm(goal_xy - pos[:2])) < 0.85:
                            u.goal_idx = (u.goal_idx + 1) % len(WAYPOINTS)
                            goal_xy = WAYPOINTS[u.goal_idx]
                        u.base_command = compute_obstacle_avoid_command(
                            scene_query, pos, yaw, goal_xy, scan, grav, float(u.base_command[0]), u.prim)
                    elif ARGS.policy_check:
                        u.base_command = np.array(phase_at(now)[1], dtype=np.float32)
                    else:
                        u.base_command = np.array(u.shaper.update(u.holder.get(now), physics_dt * decimation), dtype=np.float32)
                    obs[k] = np.concatenate([lin_b, ang_b, grav, u.base_command, jq - u.default_pos_pol, jqd,
                                             u.last_action, scan])
                if OBS_OVERRIDE is not None:
                    for sl, val in OBS_OVERRIDE:
                        obs[:, sl] = val
                t = pc()
                with torch.no_grad():
                    actions = policy(torch.from_numpy(obs)).numpy().astype(np.float32)
                if ARGS.obs_dump:
                    obs_dump_step(live[0], obs[0], actions[0], now)
                if ARGS.hold_default:
                    actions[:] = 0.0          # 점검용: 기본자세 고정
                perf.add("policy", (pc() - t) * 1000.0)

                # 4. 관절 목표 쓰기 (로봇별 순서 매핑)
                t = pc()
                for k, (u, _pos, _q, lin_b, ang_b, *_rest) in enumerate(live):
                    a = np.clip(actions[k], -10.0, 10.0)
                    if u.stand_gate is not None:
                        blend = u.stand_gate.update(u.base_command, lin_b, ang_b, 0.02)
                        a = a * blend
                    u.last_action = a
                    u.target_sim = (u.default_pos_pol + ACTION_SCALE * a)[u.pol_to_sim]
                    if u.gait is not None:
                        u.gait.add(u.gait_row(now, rtf, _pos, quat_to_rot_matrix(_q), lin_b, ang_b, _rest[0], scans[k], a))
                        u.tau_sub, u.contact_sub = [], []
                    if ARGS.actuator == "pd":
                        u.robot.apply_action(ArticulationAction(joint_positions=u.target_sim))
                perf.add("apply", (pc() - t) * 1000.0)

                # 5. 라이다 (10 Hz, 로봇마다 다른 스텝)
                scans_out, multi_out = [], []
                t_all = pc()
                for u, pos, _q, _l, _a, _g, yaw, _jq, _jqd in live:
                    if u.lidar and lidar_sched.due(sim["policy_step"], lidar_slot[u.idx]):
                        t = pc()
                        dump = bool(ARGS.lidar_dump) and sim["time"] >= u.next_dump
                        ranges, paths = lidar_scan(scene_query, pos, yaw, u.prim, lidar_z, want_paths=dump)
                        perf.add(f"lidar_{u.ns}", (pc() - t) * 1000.0)
                        scans_out.append((u, ranges))
                        if u.idx in ros.multi_pubs:
                            rows = [ranges if abs(h - ARGS.lidar_height) < 1e-6 else
                                    lidar_scan(scene_query, pos, yaw, u.prim, ARGS.floor_z + h)[0] for h in LIDAR_LAYERS]
                            multi_out.append((u, np.min(rows, axis=0)))
                        if dump:
                            u.next_dump = sim["time"] + ARGS.lidar_dump_period
                            dump_scan(u, sim["time"], pos, yaw, lidar_z, ranges, paths)
                perf.add("lidar", (pc() - t_all) * 1000.0)

                # 6. ROS 출력 + 지나간 길 (stamp = 시뮬레이션 시간)
                t = pc()
                ros.publish_clock(sim["time"])
                ros.publish([(u, pos, quat, lin_b, ang_b) for (u, pos, quat, lin_b, ang_b, *_r) in live], sim["time"])
                for u, ranges in scans_out:
                    ros.publish_scan(u, sim["time"], ranges)
                for u, ranges in multi_out:
                    ros.publish_scan(u, sim["time"], ranges, ros.multi_pubs[u.idx])
                for u, pos, _q, _l, _a, _g, yaw, _jq, _jqd in live:
                    u.trace.write(sim["time"], float(pos[0]), float(pos[1]), yaw,
                                  float(u.base_command[0]), float(u.base_command[2]))
                    u.pos, u.yaw = pos, yaw
                    u.cam_pose = (sim["time"], np.array(pos, float), np.array(_q, float))
                if ARGS.policy_check:
                    for u, pos, _q, lin_b, ang_b, _g, yaw, _jq, _jqd in live:
                        u.recorder.add(now, pos[0], pos[1], yaw, lin_b[0], lin_b[1], ang_b[2], pos[2])
                    if now >= CHECK_TOTAL_S:
                        sim["check_done"] = True
                perf.add("pub", (pc() - t) * 1000.0)
            else:
                ros.publish_clock(sim["time"])
            sim["policy_step"] += 1

    def probe_max_velocity():
        """측정이 끝난 뒤: 몸통을 공중에서 200 rad/s 로 돌려 한 스텝 뒤 속도를 읽는다 → PhysX 가 실제로 쓰는 최대 각속도."""
        u, rep = units[0], {}
        sim["probe"] = True                    # 우리 제어 콜백은 멈춘다
        try:
            u.robot.set_world_pose(position=np.array([*u.spawn_pos[:2], 3.0], dtype=np.float32), orientation=u.spawn_quat)
            u.robot.set_joint_positions(u.default_pos_sim)
            u.robot.set_joint_velocities(np.zeros(12, dtype=np.float32))
            u.robot.set_linear_velocity(np.zeros(3, dtype=np.float32))
            u.robot.set_angular_velocity(np.array([0.0, 0.0, 200.0], dtype=np.float32))
            world.step(render=False)
            got = float(np.linalg.norm(u.robot.get_angular_velocity()))
            lim = [math.radians(float(v)) for v in
                   physx_match.usd_report(stage, u.prim, scene_path)["body"]["maxAngularVelocity"]["values"]]
            rep = {"set_radps": 200.0, "after_step_radps": round(got, 3), "usd_limit_radps": [round(v, 3) for v in lim]}
        except Exception as exc:  # noqa: BLE001
            rep = {"error": str(exc)}
        print(f"[Match] 최대 각속도 시험: {rep}", flush=True)
        path = os.path.expanduser(ARGS.physx_report)
        with open(path, encoding="utf-8") as fh:
            full = json.load(fh)
        full["max_velocity_probe"] = rep
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(full, fh, indent=1, ensure_ascii=False)

    def on_physics_step(step_size):            # 물리 스텝 직전 (200 Hz)
        if sim.get("probe"):
            return
        if ARGS.obs_dump and not sim["first"] and "error" not in OBS_DUMP.get("peak", {}):
            try:
                track_link_speed(units[0], sim["time"])
            except Exception as exc:  # noqa: BLE001  (점검용 값이라 측정은 계속)
                OBS_DUMP["peak"] = {"error": str(exc)}
                print(f"[Match] 링크 속도를 읽지 못함: {exc}", flush=True)
        t_cb0 = pc()
        if post_loop:
            if start_if_first():               # 맨 처음 (또는 world.reset 뒤): 초기 상태로 첫 행동
                sim["physics_step"] = 0
                policy_step()
        else:
            sim["time"] += step_size
            slip_step(step_size)
            start_if_first()
            policy_step()
        motor_step()
        if not post_loop:
            sim["physics_step"] += 1
        dt_cb = pc() - t_cb0
        cb_frame["ms"] += dt_cb * 1000.0
        if px["pre"] is not None:
            px["cb_in"] += dt_cb

    def on_physics_done(step_size):            # 물리 스텝 직후 (--control-loop post 만)
        if sim.get("probe"):
            return
        if sim["first"]:
            return
        t_cb0 = pc()
        sim["time"] += step_size
        slip_step(step_size)
        sim["physics_step"] += 1
        policy_step()
        cb_frame["ms"] += (pc() - t_cb0) * 1000.0

    if post_loop:                              # order 10: 위의 시간 측정 on_post (0) 다음에
        subs.append(physx_iface.subscribe_physics_on_step_events(on_physics_done, False, 10))
    print(f"[Multi] 제어 루프 {ARGS.control_loop}: 물리 {1.0 / physics_dt:.0f} Hz, 정책 {1.0 / (physics_dt * decimation):.0f} Hz",
          flush=True)
    world.add_physics_callback("go2_multi_bridge", on_physics_step)
    world.play()

    stop = {"sig": None}

    def on_signal(signum, _frame):
        stop["sig"] = signum

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    front_cams = []
    if ARGS.front_cam and not ARGS.no_ros:
        every = max(front_cam.READ_AFTER + 2, round(1.0 / rendering_dt / ARGS.front_cam_rate))
        for k, u in enumerate(units):
            front_cams.append(front_cam.FrontCam(stage, ros.node, u, parse_res(ARGS.front_cam_res), every, k * every // n,
                                                 ARGS.floor_z, *ARGS.front_cam_band, range_max=5.0))
        print(f"[Multi] 앞쪽 카메라 {[u.ns for u in units]} {ARGS.front_cam_res} {1 / rendering_dt / every:.1f} Hz, 장애물 높이 "
              f"{ARGS.front_cam_band[0]:.2f}~{ARGS.front_cam_band[1]:.2f} m → /<ns>/front_camera/(image, depth, camera_info, scan)", flush=True)
    if ARGS.person_cam and not ARGS.no_ros:
        every = max(front_cam.READ_AFTER + 2, round(1.0 / rendering_dt / ARGS.person_cam_rate))
        want = [r.strip() for r in ARGS.person_cam_robots.split(",") if r.strip()]
        eyes = [u for u in units if not want or u.ns in want]
        front_cams += [person_cam.PersonCam(stage, ros.node, u, parse_res(ARGS.person_cam_res), every, k * every // max(1, len(eyes)))
                       for k, u in enumerate(eyes)]
        print(f"[Multi] 탐지용 앞 카메라 {[u.ns for u in eyes]} {ARGS.person_cam_res} {1 / rendering_dt / every:.1f} Hz, "
              f"base 기준 {person_cam.MOUNT} → /<ns>/camera/image_raw, camera_info", flush=True)
    render_frame = 0
    rt_base, rt_frames = time.monotonic(), 0
    cam_eye, cam_target = cam_eye0.copy(), cam_tgt0.copy()
    t0 = time.monotonic()
    reset_needed = False
    substep_warned = False
    snap_state = {"i": 0, "wait": 0}

    def snap_step(u, t_sim):
        """--snap: snap-at 초 뒤 카메라 3 곳에서 캡처 + 자세 JSON. 끝나면 True."""
        import json
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
        if t_sim < ARGS.snap_at:
            return False
        pos, quat = u.robot.get_world_pose()
        R = quat_to_rot_matrix(quat)
        fwd, left = R[:, 0], R[:, 1]
        base = np.array(pos, dtype=float)
        views = [("front", base + 1.3 * fwd + np.array([0, 0, 0.35]), base + np.array([0, 0, -0.1])),
                 ("front_low", base + 0.9 * fwd + np.array([0, 0, -0.12]), base + np.array([0, 0, -0.15])),
                 ("side", base + 1.4 * left + np.array([0, 0, 0.2]), base + np.array([0, 0, -0.1]))]
        st = snap_state
        if st["i"] < len(views):
            name, eye, tgt = views[st["i"]]
            if st["wait"] == 0:
                set_camera_view(eye=eye, target=tgt)
            st["wait"] += 1
            if st["wait"] == 8:
                capture_viewport_to_file(get_active_viewport(), f"{ARGS.snap}_{name}.png")
                st["i"] += 1
                st["wait"] = 0
            return False
        if st["i"] == len(views):
            q = u.robot.get_joint_positions()
            names = list(u.robot.dof_names)
            fp, _fq = u.snap_view.get_world_poses()
            feet_b = {p.split("/")[-1]: [round(float(v), 4) for v in R.T @ (np.array(f) - base)]
                      for p, f in zip(u.snap_feet, fp)}
            out = {"t": t_sim, "hold_default": ARGS.hold_default, "asset": ARGS.asset, "actuator": ARGS.actuator,
                   "friction": FRICTION, "base_pos": [float(v) for v in base],
                   "base_z_axis_up": float(R[2, 2]),
                   "joints": {n: {"q": round(float(v), 4), "default": DEFAULT_POS_BY_NAME[n],
                                  "diff": round(float(v) - DEFAULT_POS_BY_NAME[n], 4)} for n, v in zip(names, q)},
                   "feet_in_base_frame": feet_b,
                   "crossed": {"front_FL_y_minus_FR_y": round(feet_b.get("FL_foot", [0, 0])[1] - feet_b.get("FR_foot", [0, 0])[1], 4),
                               "rear_RL_y_minus_RR_y": round(feet_b.get("RL_foot", [0, 0])[1] - feet_b.get("RR_foot", [0, 0])[1], 4)}}
            with open(f"{ARGS.snap}_pose.json", "w", encoding="utf-8") as fh:
                json.dump(out, fh, indent=1)
            print(f"[Snap] {json.dumps(out['crossed'])} joints diff "
                  f"{ {n: v['diff'] for n, v in out['joints'].items()} }", flush=True)
            st["i"] += 1
            return False
        st["wait"] += 1
        return st["wait"] > 30        # 캡처 파일이 써질 때까지 몇 프레임 더

    try:
        while simulation_app.is_running() and stop["sig"] is None and not sim.get("check_done"):
            t_loop = pc()
            px["frame_ms"], px["substeps"], cb_frame["ms"] = 0.0, 0, 0.0
            t = pc()
            for c in front_cams:
                if c.unit.cam_pose is not None:
                    tc, pc_, qc = c.unit.cam_pose
                    c.before(render_frame, sim_stamp(tc), pc_, quat_to_rot_matrix(qc))
            ms_cam = (pc() - t) * 1000.0
            t = pc()
            world.step(render=True)
            step_ms = (pc() - t) * 1000.0
            perf.add("step", step_ms)
            perf.add("physx", px["frame_ms"])
            perf.add("cb", cb_frame["ms"])
            perf.add("other", step_ms - px["frame_ms"] - cb_frame["ms"])
            if px["substeps"] not in (0, decimation) and not substep_warned:
                print(f"[Multi] 참고: 이 프레임 물리 스텝 {px['substeps']} 회 (기대 {decimation})", flush=True)
                substep_warned = True
            render_frame += 1
            if render_frame == 3 and (MATCH or ARGS.physx_report):
                physx_report()
            t = pc()
            for c in front_cams:
                c.after(render_frame - 1)
            perf.add("frontcam", ms_cam + (pc() - t) * 1000.0)
            t = pc()
            ros.spin(spin_n)
            perf.add("spin", (pc() - t) * 1000.0)

            if world.is_stopped():
                reset_needed = True
            elif world.is_playing() and reset_needed:
                world.reset()
                sim["first"] = True
                reset_needed = False

            if follow_cams:
                t = pc()
                for fc in follow_cams:
                    fc.update(rendering_dt)
                perf.add("cams", (pc() - t) * 1000.0)
            elif ARGS.snap:
                if snap_step(units[0], sim["time"]):
                    break
            elif not ARGS.headless and not ARGS.no_follow_cam and render_frame % 2 == 0:
                cu = units[cam_i]
                eye, tgt = cam_pose(cu.pos, cu.yaw)
                cam_eye += 0.12 * (eye - cam_eye)
                cam_target += 0.12 * (tgt - cam_target)
                set_camera_view(eye=cam_eye, target=cam_target)

            if render_frame % 3 == 0 and (fire_lights or emergency_lights):
                tl = time.monotonic() - t0
                for attr, base, phase in fire_lights:
                    attr.Set(base * (1.0 + 0.22 * math.sin(7.0 * tl + phase) + 0.12 * math.sin(14.3 * tl + phase * 1.9)))
                for attr, base, phase in emergency_lights:
                    attr.Set(base * (0.20 + 0.80 * (0.5 + 0.5 * math.sin(4.0 * tl + phase))))

            perf.add("loop", (pc() - t_loop) * 1000.0)
            extra = {"robots": n, "fire": int(not ARGS.no_fire), "headless": int(ARGS.headless),
                     "realtime": int(not ARGS.no_realtime), "follow_cams": len(follow_cams),
                     "lidar_h": ARGS.lidar_height if lidar_units else ""}
            for u in units:
                extra[f"falls_{u.ns}"] = u.falls
                extra[f"cmd_rx_{u.ns}"] = u.holder.count
            row = perf.maybe_flush(time.monotonic(), sim["time"], extra)
            if row is not None:
                where = " ".join(f"{u.ns}=({float(u.pos[0]):.2f},{float(u.pos[1]):.2f}) "
                                 f"cmd={float(u.base_command[0]):.2f}/{float(u.base_command[2]):.2f} "
                                 f"rx={u.holder.count} falls={u.falls}" for u in units)
                print(f"[Perf] {format_perf(row, perf_keys)}", flush=True)
                print(f"[Perf] {where}", flush=True)

            # 실시간 맞추기 (원본과 같음): world.step 한 번 = 0.02 s. 벽시계보다 앞서면 기다린다
            rt_frames += 1
            if not ARGS.no_realtime:
                ahead = rt_base + rt_frames * rendering_dt - time.monotonic()
                if ahead > 0:
                    time.sleep(ahead)
                elif ahead < -0.2:
                    rt_base, rt_frames = time.monotonic(), 0
        if sim.get("check_done") and ARGS.obs_dump and ARGS.physx_report:
            probe_max_velocity()
    except KeyboardInterrupt:
        pass
    finally:
        if stop["sig"] is not None:
            print(f"[Multi] 신호 {signal.Signals(stop['sig']).name} 받음: 종료합니다", flush=True)
        perf.close()
        if ARGS.policy_check:     # 중간에 멈춰도 (신호) 그때까지 결과를 partial 로 저장
            write_check_results(units, partial=not sim.get("check_done"))
        for u in units:
            u.trace.close()
            if u.gait is not None:
                u.gait.close()
                print(f"[Gait] {u.ns} {u.gait.rows}줄 → {u.gait.path}", flush=True)
            print(f"[Multi] 종료 {u.ns}: 지나간 길 {u.trace.rows}줄 → {u.trace.path}, 넘어짐 {u.falls}회", flush=True)
        print(f"[Multi] 성능 로그 {perf.rows}줄 → {perf.path}", flush=True)
        subs.clear()
        ros.close()
        simulation_app.close()


if __name__ == "__main__":
    main()
