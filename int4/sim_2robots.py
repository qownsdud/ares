"""test1 의 병원 시뮬레이션 (run_go2_hospital_mapping.py) 을 로봇 2대로. 원본은 고치지 않고 불러와서 장면 정리 · 정책 · 센서 설정을 그대로 쓴다.

/World/Go2_1 = robot1 (정찰: RGB + 깊이 + 360° RTX 라이다), /World/Go2_2 = robot2 (보급: 라이다만. rtx 또는 가벼운 ray)
발행  /clock  /robotN/odom (map 좌표)  /robotN/scan  /robot1/camera/{image_raw,depth/image_raw,camera_info}
TF    robotN/odom → robotN/base → robotN/lidar, robot1/FrontCamera   (map → robot1/odom 은 매퍼, map → robot2/odom 은 nav launch)
구독  /robotN/cmd_vel (0.5 s 동안 안 오면 정지)
로봇마다 mixed_74k 정책 하나씩 (안에 기록이 있어 공유하지 않는다). torch 스레드 2개.
"""
import argparse, csv, math, os, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent; SCRIPTS = HERE.parent / "isaacpjt" / "scripts"
ap = argparse.ArgumentParser()
ap.add_argument("--headless", action="store_true"); ap.add_argument("--no-rgb", action="store_true"); ap.add_argument("--no-people", action="store_true")
ap.add_argument("--spawns", default="3.4,1.25,176;8.0,-1.6,180", help="robot1;robot2 의 x,y,yaw[도]")
ap.add_argument("--area", default="part", choices=("part", "full"), help="part = 로비 둘레만 남기고 먼 벽 · 가구를 끔 (test1 과 같음), full = 병원 전체")
ap.add_argument("--people", default="", help="생존자 x,y,yaw[도][,자세];... 자세: stand, stand_wave, sit, sit_wall, crouch, side, prone. 비우면 스폰 시야 밖 현실 배치 5명")
ap.add_argument("--lidar2", choices=("rtx", "ray"), default="rtx", help="robot2 라이다: rtx (Slamtec) 또는 ray (PhysX 360줄, 가볍다)")
ap.add_argument("--lidar1", choices=("rtx", "ray"), default="rtx", help="robot1 라이다: rtx (원래 값) 또는 ray (광선 720줄, 30 m, 몸 위 0.47 m 수평. 빠지는 조각이 없다)")
ap.add_argument("--teleport", action="store_true", help="시험용: /sim/teleport (String \"robotN x y yaw[도]\") 를 받으면 그 로봇을 옮겨 세운다 (DWA 시험 코스, int4/tools/dwa_course.py)")
ap.add_argument("--fall-reset", choices=("inplace", "spawn"), default="inplace", help="넘어지면: 그 자리에서 다시 세움 / 출발점 (원본 방식)")
ap.add_argument("--view", default="auto", help="화면이 따라갈 로봇: robot1, robot2, both, fix:눈xyz,목표xyz, auto (robot2 가 움직이면 robot2), split (로봇마다 창 하나씩)")
ap.add_argument("--view-res", default="960x540"); ap.add_argument("--trace", default="", help="로봇 궤적 csv"); ap.add_argument("--no-cap", action="store_true", help="실시간보다 빨라도 기다리지 않음")
ap.add_argument("--step-rays", action="store_true", help="robot1 아래로 기울인 광선 라이다 (E39, 안 B 높이 지도 입력). 바닥 0.3~2.5 m, 18줄 × 360, 약 2.5 Hz → /robot1/step_rays (PointCloud2, robot1/odom)")
ap.add_argument("--slam-scan", action="store_true", help="robot1 SLAM 용 광선 라이다 /robot1/scan_ray (720줄, 10 Hz). 화면 갱신이 밀려도 빠지는 구간이 없다")
ap.add_argument("--stand-mode", choices=("freeze", "policy"), default="policy", help="멈춰 있을 때: policy (기본) = 정책을 계속 돌리며 속도 0 (걸을 때 높이 그대로), freeze = 원래처럼 0.3 s 뒤 기본 자세 고정 (KP 25 로는 약 10 cm 주저앉고 출렁임). 두 로봇 모두")
ap.add_argument("--no-fire", action="store_true", help="Level 3 Flow 화재 효과 비활성화")
ap.add_argument("--fire-test", action="store_true", help="정찰로봇 시작 경로에 실제 바닥 Flow 화염 밀집 구역 추가")
ap.add_argument("--fire-config", default="", help="화재 설정 JSON 경로 (기본: isaacpjt/config/hospital_fire_config.json)")
ap.add_argument("--bed-fires", type=int, default=5, help="매트리스 위 무작위 WispyFire 위치 수 (0 = 끔)")
ap.add_argument("--bed-fire-seed", type=int, default=None, help="매트리스 선택 재현용 seed (생략하면 실행마다 무작위)")
ap.add_argument("--fire-positions", default="", help="추가 WispyFire 월드 좌표 x,y,z 목록 (세미콜론으로 구분; z는 표면 높이)")
ap.add_argument("--thermal-source", type=Path, help="test1 WispyFire corridor scripts")
ap.add_argument("--policy", choices=("mixed_74k", "v3_matched", "v3_highspec", "flat_sprint", "rough_fast", "dual"), default=os.environ.get("ARES_POLICY", "v3_highspec"), help="Go2 보행 정책 (기본: v3_highspec, 환경변수 ARES_POLICY 로도 지정)")
ap.add_argument("--light-scale", type=float, default=0.55, help="화재 모드 병원 천장등 밝기 배율 (0~1, 기본 0.55; 천장 조명 메쉬는 유지)")
ap.add_argument("--headlight", type=float, default=75000.0, help="robot1 전방 카메라 헤드라이트 강도 (원본 15000, 기본 75000)")
ap.add_argument("--cam3p", default="", help="robot1 3인칭 카메라 ROS 발행 'WxH:skip' (예: 640x360:4 -> /robot1/camera_3p/image_raw)")
A = ap.parse_args()
if A.thermal_source:
    if A.no_rgb or A.no_fire or A.fire_test or A.fire_positions:
        ap.error("Thermal corridor requires RGB and its own fire layout")
    A.bed_fires = 0
    A.fire_test = True
CAMERA_PITCH = 6 if A.thermal_source else 18
if A.bed_fires < 0: ap.error("--bed-fires must be >= 0")
sys.path[:0] = [str(HERE), str(SCRIPTS)]
from bedside_fire_utils import parse_fire_positions
try:
    FIRE_POSITIONS = parse_fire_positions(A.fire_positions)
except ValueError as exc:
    ap.error(str(exc))
if A.thermal_source:
    sys.path.append(str(A.thermal_source))
    from wispy_fire_layout import corridor_fire_layout
    # BedsideWispyFire accepts surface heights and adds 0.19 m internally.
    FIRE_POSITIONS = [(0.90, 1.95, 0.14)] + [
        (x, y, z - 0.19) for _, _, (x, y, z) in corridor_fire_layout(A.bed_fire_seed or 0)
    ]
if FIRE_POSITIONS and A.no_fire:
    ap.error("--fire-positions requires Level 3 fire to be enabled")
sys.argv = [sys.argv[0]] + (["--headless"] if A.headless else [])
import isaacsim                                        # noqa: E402
_App = isaacsim.SimulationApp
W, H = map(int, A.view_res.split("x"))
isaacsim.SimulationApp = lambda cfg: _App({**cfg, "width": W, "height": H})
import run_go2_hospital_mapping as T1                  # noqa: E402  (여기서 Isaac 이 켜진다)
import viewport_recorder                               # noqa: E402
import numpy as np, omni.usd, omni.kit.commands, torch, omni.graph.core as og  # noqa: E401,E402
import omni.replicator.core as rep                     # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402
from isaacsim.core.api import World                    # noqa: E402
from isaacsim.core.prims import SingleArticulation     # noqa: E402
from isaacsim.core.utils.rotations import quat_to_rot_matrix  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction      # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view     # noqa: E402

app = T1.simulation_app; REC = viewport_recorder.attach(app); torch.set_num_threads(2)
KP, KD, CMD_SCALE = 25.0, 0.5, np.array([0.5, 1, 1], np.float32)      # 원본 main() 의 mixed_74k 값


class Robot:
    def __init__(self, i, spawn):
        self.ns, self.path = f"robot{i}", f"/World/Go2_{i}"; x, y, yaw = spawn; self.spawn = (x, y, math.radians(yaw))
        self.cmd = np.zeros(3, np.float32); self.want = np.zeros(3, np.float32); self.cmd_t = -9.0
        self.falls = 0; self.trail = []; self.last_fall = -9.0; self.first = True; self.step = 0; self.calm = 99; self.tilt_bad = 0

    def build(self, stage, world, usd):
        T1.add_reference_to_stage(usd, self.path)
        for p in stage.Traverse():
            if str(p.GetPath()).startswith(self.path + "/") and p.IsA(UsdPhysics.RevoluteJoint):
                d = UsdPhysics.DriveAPI.Get(p, "angular")
                if d: d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(0.0)
        self.art = world.scene.add(SingleArticulation(prim_path=self.path, name=self.ns, position=np.array([*self.spawn[:2], 0.42]), orientation=self.quat(self.spawn[2])))

    @staticmethod
    def quat(yaw): return np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)], np.float32)

    def ready(self, sq=None):
        n = list(self.art.dof_names); self.sq = sq; self.runner = None
        if A.policy != "mixed_74k":
            for root_p in (str(HERE.parent), str(HERE.parent.parent)):
                if root_p not in sys.path: sys.path.insert(0, root_p)
            from rl_locomotion.adapter import PolicyRunner, StandStillGate
            gate = StandStillGate(calm_steps=10**9 if A.stand_mode == "policy" else 15)
            self.runner = PolicyRunner(mode=A.policy, dof_names=n, own_prim=self.path, stand_gate=gate)
            self.q0 = self.runner.default_sim; self.lim = self.runner.effort_sim
        else:
            self.s2m = np.array([n.index(j) for j in T1.MODEL_JOINT_NAMES]); self.m2s = np.array([T1.MODEL_JOINT_NAMES.index(j) for j in n])
            self.q0 = T1.MOE_DEFAULT_POS[self.m2s]; self.lim = T1.MOE_EFFORT_LIMITS[self.m2s]

    def put(self, x, y, yaw, z=0.42):
        c = self.art.get_articulation_controller(); c.set_gains(kps=np.zeros(12, np.float32), kds=np.zeros(12, np.float32)); c.set_max_efforts(self.lim)
        if self.runner is not None: self.runner.reset(start_standing=(A.stand_mode == "freeze"))
        else: self.policy = torch.jit.load(str(T1.MIXED_74K_POLICY_PATH), map_location="cpu").eval()
        self.art.set_world_pose(position=np.array([x, y, z], np.float32), orientation=self.quat(yaw)); z0 = np.zeros(3, np.float32)
        self.art.set_linear_velocity(z0); self.art.set_angular_velocity(z0); self.art.set_joint_positions(self.q0); self.art.set_joint_velocities(np.zeros(12, np.float32))
        self.act = np.zeros(12, np.float32); self.target = self.q0.copy(); self.step = 0; self.tilt_bad = 0

    def fell(self, pos, yaw):
        t = sim_t(); self.falls += 1; again = t - self.last_fall < 6.0; self.last_fall = t
        to = (float(pos[0]), float(pos[1]), yaw, max(0.42, float(pos[2]) + 0.25))
        if A.fall_reset == "spawn": to = self.spawn
        elif (again or self.runner is not None) and self.trail: to = self.trail[0]  # 안전하게 지나온 직전 지점으로 복귀
        print(f"[FALL] {self.ns} #{self.falls} t={t:.1f} ({pos[0]:.2f},{pos[1]:.2f}) → ({to[0]:.2f},{to[1]:.2f})", flush=True); self.put(*to)

    def physics(self):                                            # 원본 on_physics_step 과 같은 계산
        if self.first: self.put(*self.spawn); self.first = False
        if getattr(self, "tp", None): to, self.tp = self.tp, None; self.put(*to); self.cmd[:] = 0; self.want[:] = 0; self.trail = []; return
        q = self.art.get_joint_positions().astype(np.float32); qd = self.art.get_joint_velocities().astype(np.float32)
        if self.runner is not None:
            if self.step % 4 == 0:
                pos, quat = self.art.get_world_pose(); g = T1.gravity_from_quat(quat); lv = self.art.get_linear_velocity()
                self.tilt_bad = self.tilt_bad + 1 if (g[2] > -0.82 and float(np.linalg.norm(lv[:2])) < 0.12) else 0
                if g[2] > -0.25 or pos[2] < -4.2 or self.tilt_bad >= 150: return self.fell(pos, self.yaw)
                self.target = self.runner.compute_target(pos, quat, lv, self.art.get_angular_velocity(), q, qd, self.cmd, self.sq)
            self.art.apply_action(ArticulationAction(joint_efforts=self.runner.compute_effort(q, qd))); self.step += 1; return
        if self.step % 4 == 0:
            pos, quat = self.art.get_world_pose(); g = T1.gravity_from_quat(quat)
            if g[2] > -0.25 or pos[2] < 0.08: return self.fell(pos, self.yaw)
            # 원본은 명령이 0 이 되는 즉시 정책을 끄고 서 있는 자세로 고정한다 → 걷던 중이면 앞으로 넘어진다. 몸이 멈출 때까지는 정책이 걷게 둔다
            still = np.all(np.abs(self.cmd) < 0.04); v = float(np.linalg.norm(self.art.get_linear_velocity()[:2])); self.calm = self.calm + 1 if still and v < 0.15 else (0 if not still or v > 0.3 else self.calm)
            if still and self.calm >= 15 and A.stand_mode == "freeze": self.act[:] = 0; self.target = self.q0.copy()
            else:
                w = (quat_to_rot_matrix(quat).T @ self.art.get_angular_velocity()).astype(np.float32)
                o = np.concatenate([w * 0.25, g, self.cmd * CMD_SCALE, q[self.s2m] - T1.MOE_DEFAULT_POS, qd[self.s2m] * 0.05, self.act]).astype(np.float32)
                with torch.no_grad(): self.act = np.clip(self.policy(torch.from_numpy(o)[None])[0].numpy(), -10, 10).astype(np.float32)
                self.target = (T1.MOE_DEFAULT_POS + self.act * 0.25)[self.m2s]
        self.art.apply_action(ArticulationAction(joint_efforts=np.clip(KP * (self.target - q) - KD * qd, -self.lim, self.lim))); self.step += 1

    yaw = 0.0

    def read(self):
        self.pos, self.q = self.art.get_world_pose(); self.R = quat_to_rot_matrix(self.q); self.yaw = math.atan2(self.R[1, 0], self.R[0, 0])
        self.v = self.R.T @ self.art.get_linear_velocity(); self.w = self.R.T @ self.art.get_angular_velocity()


class Sweep:
    """광선 라이다 한 바퀴를 5프레임에 나눠 쏜다 (한 프레임에 몰면 화면 갱신이 밀려 RTX 라이다 조각이 버려진다).
    맞은 곳을 지도 좌표로 모았다가 마지막 프레임의 로봇 자리에서 본 거리로 바꿔 낸다 (움직이며 생기는 일그러짐 없음). 잰 줄이 없는 각도는 NaN, 안 맞음은 inf."""
    def __init__(self, sq, r, n, z=0.30, rmax=12.0, parts=5): self.sq, self.r, self.n, self.z, self.rmax, self.parts, self.j, self.buf = sq, r, n, z, rmax, parts, 0, []

    def tick(self):
        r, n = self.r, self.n; i = np.arange(self.j * n // self.parts, (self.j + 1) * n // self.parts); a = -math.pi + i * 2 * math.pi / n + r.yaw; o = r.pos[:2].copy(); d = np.array([self.cast(o, math.cos(b), math.sin(b)) for b in a]); self.buf.append((o, a, d)); self.j += 1
        if self.j < self.parts: return None
        self.j = 0; out = np.full(n, np.nan, np.float32)
        for o, a, d in self.buf:
            hit = np.isfinite(d); f = np.where(hit, d, 1e3); v = o[:, None] + f * np.vstack((np.cos(a), np.sin(a))) - r.pos[:2, None]; rr = np.hypot(*v); k = np.round((np.arctan2(v[1], v[0]) - r.yaw + math.pi) / (2 * math.pi / n)).astype(int) % n
            for q, x in zip(k, np.where(hit, rr, np.inf)): out[q] = np.fmin(out[q], x)
        self.buf = []; return out

    def cast(self, o, c, s):
        d = 0.18
        for _ in range(6):
            h = self.sq.raycast_closest((float(o[0] + c * d), float(o[1] + s * d), self.z), (c, s, 0.0), self.rmax - d)
            if not h["hit"]: return np.inf
            d += h["distance"]
            if not str(h["collision"]).startswith(self.r.path + "/"): return d
            d += 0.02
        return np.inf


class FloorRays:
    """아래로 기울인 광선 라이다 (줄 · 간격 근거는 step_layer.floor_ray_rings). 몸 위 0.47 m 에서 쏘고 몸 기울기는 따르지 않는다 (SLAM 평면 라이다 Sweep 과 같은 방식).
    한 바퀴를 parts 프레임에 나눠 쏘고, 맞은 점을 지도 (= robot1/odom) 좌표로 모아 한 바퀴마다 낸다. 자기 몸에 맞으면 그 뒤로 다시 쏜다"""
    def __init__(self, sq, r, parts=20):              # 한 바퀴 20 프레임 (약 2.5 Hz): 10 이면 RTF 0.93 → 0.69 (12/16 점검)
        sys.path.insert(0, str(HERE)); import step_layer as S
        rs, deg = S.floor_ray_rings(); el = np.radians(deg); az = np.arange(S.RAY_AZ) * 2 * math.pi / S.RAY_AZ
        E, Z = np.meshgrid(el, az, indexing="ij"); self.el, self.az = E.ravel(), Z.ravel(); self.len = (S.RAY_H / np.sin(self.el)) * 1.3
        self.sq, self.r, self.h, self.parts, self.j, self.buf = sq, r, S.RAY_H, parts, 0, []

    def tick(self):
        n = len(self.el); i = np.arange(self.j * n // self.parts, (self.j + 1) * n // self.parts); o = (float(self.r.pos[0]), float(self.r.pos[1]), self.h); yaw = self.r.yaw
        ce = np.cos(self.el[i]); D = np.column_stack((ce * np.cos(self.az[i] + yaw), ce * np.sin(self.az[i] + yaw), -np.sin(self.el[i])))
        for d, L in zip(D, self.len[i]):
            k = self.cast(o, d, L)
            if k is not None: self.buf.append((o[0] + d[0] * k, o[1] + d[1] * k, o[2] + d[2] * k))
        self.j += 1
        if self.j < self.parts: return None
        self.j = 0; out = np.array(self.buf, np.float32).reshape(-1, 3); self.buf = []; return out

    def cast(self, o, d, L):
        t = 0.0
        for _ in range(6):
            h = self.sq.raycast_closest((o[0] + d[0] * t, o[1] + d[1] * t, o[2] + d[2] * t), (float(d[0]), float(d[1]), float(d[2])), L - t)
            if not h["hit"]: return None
            t += h["distance"]
            if not str(h["collision"]).startswith(self.r.path + "/"): return t
            t += 0.02
        return None


def sim_t():
    try: return float(og.Controller.get(og.Controller.attribute("/Int4/T.outputs:simulationTime")))
    except Exception: return 0.0


def add_floor_fire_test_zone(stage, layer):
    root = "/World/Disaster/Level3FlowFire/Zones/Robot1FloorFireTest"
    UsdGeom.Xform.Define(stage, root)
    positions = [
        (x, y, 0.14)
        for x in (2.45, 1.90, 1.35, 0.80)
        for y in (0.90, 1.55)
    ]
    types = Sdf.ValueTypeNames
    for index, position in enumerate(positions):
        emitter = stage.DefinePrim(f"{root}/Emitter_{index:02d}", "FlowEmitterSphere")
        for name, value_type, value in [
            ("enabled", types.Bool, True),
            ("layer", types.Int, int(layer)),
            ("position", types.Float3, Gf.Vec3f(*position)),
            ("radius", types.Float, 0.18),
            ("radiusIsWorldSpace", types.Bool, True),
            ("allocationScale", types.Float, 1.0),
            ("temperature", types.Float, 2.8),
            ("coupleRateTemperature", types.Float, 14.0),
            ("fuel", types.Float, 1.2),
            ("coupleRateFuel", types.Float, 4.5),
            ("smoke", types.Float, 1.25),
            ("coupleRateSmoke", types.Float, 4.2),
            ("velocity", types.Float3, Gf.Vec3f(0.0, 0.0, 1.35)),
            ("coupleRateVelocity", types.Float, 2.2),
            ("velocityIsWorldSpace", types.Bool, True),
        ]:
            emitter.CreateAttribute(name, value_type).Set(value)
    return root, len(positions)


def activate_original_flow_pipeline(stage):
    root = "/World/Disaster/FlowFire"
    fire = stage.GetPrimAtPath(root)
    if not fire or not fire.IsValid():
        raise RuntimeError(f"Original NVIDIA Flow pipeline is missing: {root}")
    fire.SetActive(True)
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if not path.startswith(root + "/") or not prim.GetTypeName().startswith("FlowEmitter"):
            continue
        enabled = prim.GetAttribute("enabled")
        if enabled and enabled.IsValid():
            enabled.Set(False)


def graph(cam, lidars, rgb_render_product=None):
    K = og.Controller.Keys; P = "isaacsim.ros2.bridge."
    nodes = [("Tick", "omni.graph.action.OnPlaybackTick"), ("Ctx", P + "ROS2Context"), ("T", "isaacsim.core.nodes.IsaacReadSimulationTime"), ("Clock", P + "ROS2PublishClock")]
    vals = [("Clock.inputs:topicName", "/clock")]; con = [("Tick.outputs:tick", "Clock.inputs:execIn"), ("Ctx.outputs:context", "Clock.inputs:context"), ("T.outputs:simulationTime", "Clock.inputs:timeStamp")]

    def add(name, kind, **kw):
        nodes.append((name, P + kind)); vals.extend((f"{name}.inputs:{k}", v) for k, v in kw.items())
        con.extend([("Tick.outputs:tick", f"{name}.inputs:execIn"), ("Ctx.outputs:context", f"{name}.inputs:context")])
    rp, f = cam.get_render_product_path(), "robot1/FrontCamera"; c = "/robot1/camera/"      # 주기는 원본과 같다 (깊이 3, RGB 6 프레임 건너뜀)
    add("Depth", "ROS2CameraHelper", renderProductPath=rp, topicName=c + "depth/image_raw", type="depth", frameId=f, frameSkipCount=3)
    add("Info", "ROS2CameraInfoHelper", renderProductPath=rp, topicName=c + "camera_info", frameId=f, frameSkipCount=3)
    if not A.no_rgb: add("Rgb", "ROS2CameraHelper", renderProductPath=rgb_render_product or rp, topicName=c + "image_raw", type="rgb", frameId=f, frameSkipCount=6)
    for ns, path in lidars.items():
        add("Scan_" + ns, "ROS2RtxLidarHelper", renderProductPath=path, topicName=f"/{ns}/scan", type="laser_scan", frameId=f"{ns}/lidar", resetSimulationTimeOnStop=True, useSystemTime=False)
    og.Controller.edit({"graph_path": "/Int4", "evaluator_name": "execution"}, {K.CREATE_NODES: nodes, K.SET_VALUES: vals, K.CONNECT: con})


class CamGuard:
    """창을 띄우면 뷰포트에서 앞 카메라를 골라 마우스로 움직일 수 있다. 그러면 깊이 · 사람 위치가 통째로 틀어져 가짜 벽이 생긴다 → 잠그고, 그래도 움직이면 제자리로"""
    def __init__(self, stage, prim):
        from pxr import Sdf, UsdGeom
        self.stage, self.x = stage, UsdGeom.Xformable(prim); prim.CreateAttribute("omni:kit:cameraLock", Sdf.ValueTypeNames.Bool).Set(True)
        self.order = self.x.GetXformOpOrderAttr().Get(); self.ops = [(o.GetAttr(), o.Get()) for o in self.x.GetOrderedXformOps()]; self.home = self.x.GetLocalTransformation()

    def check(self):
        if Gf.IsClose(self.x.GetLocalTransformation(), self.home, 1e-3): return False
        from pxr import Usd
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):        # 창에서 바꾼 값보다 위 층에 써야 되돌아간다
            self.x.GetXformOpOrderAttr().Set(self.order); [at.Set(v) for at, v in self.ops]
        print("[CAM] 앞 카메라가 움직여져 있어 제자리로 되돌림", flush=True); return True


class SecondWindow:
    """로봇 하나를 따라가는 창 (기본 robot2, 불 모드는 robot1 · robot2 둘). 로봇 센서 카메라가 아니라 보기 전용 카메라라서 마우스로 움직여도 탐색에 영향이 없다"""
    def __init__(self, stage, who="robot2", slot=0):
        from omni.kit.viewport.utility import create_viewport_window, get_active_viewport_window
        from pxr import UsdGeom
        self.who = who; self.cam = f"/World/View_{who}"; c = UsdGeom.Camera.Define(stage, self.cam); c.CreateFocalLengthAttr(18.0); c.CreateClippingRangeAttr(Gf.Vec2f(0.05, 1000.0)); self.eye = None
        main = get_active_viewport_window(); self.main = main.viewport_api
        self.win = create_viewport_window(who, width=W // 2 * 2, height=H + 40, position_x=60 + slot * (W // 2 * 2 + 20), position_y=60, camera_path=self.cam); self.api = self.win.viewport_api; self.api.resolution = (W, H)
        for _ in range(3): app.update()
        try: self.win.move_to_new_os_window()
        except Exception as e: print(f"[VIEW] {who} 창을 따로 떼지 못해 Isaac 창 안에 둔다: {e}", flush=True)
        print(f"[VIEW] '{who}' 창 = {who} 뒤를 따라감 (보기 전용)", flush=True)


class Ros:
    def __init__(self, robots):
        import rclpy
        from builtin_interfaces.msg import Time
        from geometry_msgs.msg import TransformStamped, Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, DurabilityPolicy
        self.Time, self.TF, self.Odom, self.Scan, self.TFM = Time, TransformStamped, Odometry, LaserScan, TFMessage; rclpy.init(); n = self.n = rclpy.create_node("int4_sim")
        self.ex = SingleThreadedExecutor(); self.ex.add_node(n); self.robots = robots
        self.tfp = n.create_publisher(TFMessage, "/tf", 10); self.tfs = n.create_publisher(TFMessage, "/tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.odom = {r.ns: n.create_publisher(Odometry, f"/{r.ns}/odom", 10) for r in robots}; self.scan = n.create_publisher(LaserScan, "/robot2/scan", 5) if A.lidar2 == "ray" else None; self.scan1 = n.create_publisher(LaserScan, "/robot1/scan" if A.lidar1 == "ray" else "/robot1/scan_ray", 5) if A.slam_scan or A.lidar1 == "ray" else None
        if A.step_rays:
            from sensor_msgs.msg import PointCloud2, PointField
            self.PC, self.PF = PointCloud2, PointField; self.rays = n.create_publisher(PointCloud2, "/robot1/step_rays", 2)
        if A.cam3p:
            from sensor_msgs.msg import Image
            self.Img = Image; self.cam3p_pub = n.create_publisher(Image, "/robot1/camera_3p/image_raw", 1)
        for r in robots: n.create_subscription(Twist, f"/{r.ns}/cmd_vel", lambda m, r=r: self.on_cmd(r, m), 1)
        if A.teleport:
            from std_msgs.msg import String
            n.create_subscription(String, "/sim/teleport", lambda m: [setattr(r, "tp", (float(m.data.split()[1]), float(m.data.split()[2]), math.radians(float(m.data.split()[3])))) for r in robots if r.ns == m.data.split()[0]], 5)
        st = [self.tf(f"{r.ns}/base", f"{r.ns}/lidar", (0, 0, 0.14), (1, 0, 0, 0), 0.0) for r in robots]
        a = math.radians(CAMERA_PITCH) / 2; cam = (math.cos(a), 0, math.sin(a), 0)       # 몸 기준 (+X 앞) 카메라 자세 → 광학 좌표 (Z 앞, X 오른쪽)
        st.append(self.tf("robot1/base", "robot1/FrontCamera", (0.32, 0, 0.06), self.mul(cam, (0.5, -0.5, 0.5, -0.5)), 0.0)); self.tfs.publish(TFMessage(transforms=st))

    @staticmethod
    def mul(a, b):
        w, x, y, z = a; W_, X, Y, Z = b
        return (w*W_-x*X-y*Y-z*Z, w*X+x*W_+y*Z-z*Y, w*Y-x*Z+y*W_+z*X, w*Z+x*Y-y*X+z*W_)

    def on_cmd(self, r, m): r.want[:] = np.clip(np.nan_to_num([m.linear.x, m.linear.y, m.angular.z]), [-0.8, -0.6, -1.2], [2.0, 0.6, 1.2]); r.cmd_t = sim_t()

    def stamp(self, t): return self.Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))

    def tf(self, parent, child, p, q, t):
        m = self.TF(); m.header.stamp = self.stamp(t); m.header.frame_id = parent; m.child_frame_id = child; v, o = m.transform.translation, m.transform.rotation
        v.x, v.y, v.z = map(float, p); o.w, o.x, o.y, o.z = map(float, q); return m

    def publish(self, t):
        self.tfp.publish(self.TFM(transforms=[self.tf(f"{r.ns}/odom", f"{r.ns}/base", r.pos, r.q, t) for r in self.robots]))
        for r in self.robots:
            m = self.Odom(); m.header.stamp = self.stamp(t); m.header.frame_id = f"{r.ns}/odom"; m.child_frame_id = f"{r.ns}/base"; p = m.pose.pose
            p.position.x, p.position.y, p.position.z = map(float, r.pos); p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = map(float, r.q)
            m.twist.twist.linear.x, m.twist.twist.linear.y = float(r.v[0]), float(r.v[1]); m.twist.twist.angular.z = float(r.w[2]); self.odom[r.ns].publish(m)
        for _ in range(4): self.ex.spin_once(timeout_sec=0)

    def send_rays(self, t, xyz):
        m = self.PC(); m.header.stamp = self.stamp(t); m.header.frame_id = "robot1/odom"; m.height = 1; m.width = len(xyz)
        m.fields = [self.PF(name=c, offset=4 * k, datatype=self.PF.FLOAT32, count=1) for k, c in enumerate("xyz")]
        m.is_bigendian = False; m.point_step = 12; m.row_step = 12 * len(xyz); m.is_dense = True; m.data = xyz.astype("<f4").tobytes(); self.rays.publish(m)

    def send_scan(self, t, rng, ns="robot2"):
        m = self.Scan(); m.header.stamp = self.stamp(t); m.header.frame_id = f"{ns}/lidar"; n = len(rng); m.angle_min = -math.pi; m.angle_increment = 2 * math.pi / n
        m.angle_max = math.pi - m.angle_increment; m.range_min = 0.2; m.range_max = 12.0; m.scan_time = 0.1; m.ranges = rng.tolist()
        if ns == "robot1" and A.lidar1 == "ray": m.range_max = 30.0; m.ranges = np.where(np.isnan(rng), 0.0, np.where(np.isinf(rng), -1.0, rng)).tolist()      # RTX 라이다와 같은 약속: 안 맞음 = -1 (매퍼가 빈칸으로 칠함), 재지 않은 각도 = 0 (아무것도 안 함)
        (self.scan if ns == "robot2" else self.scan1).publish(m)

    def send_cam3p(self, t, rgba):
        if not self.cam3p_pub.get_subscription_count(): return
        arr = np.asarray(rgba)
        if arr.ndim != 3 or arr.shape[2] < 3: return
        rgb = np.ascontiguousarray(arr[:, :, :3], dtype=np.uint8)
        m = self.Img(); m.header.stamp = self.stamp(t); m.header.frame_id = "robot1/FollowCam1"
        m.height, m.width = rgb.shape[:2]; m.encoding = "rgb8"; m.step = m.width * 3; m.data = rgb.tobytes()
        self.cam3p_pub.publish(m)


def follow(sq, view, who, r1, r2, eye):
    """보기용 카메라의 다음 (눈, 목표). 벽 · 천장 뒤로 넘어가면 앞으로 당긴다"""
    if view.startswith("fix:"): c = np.array(list(map(float, view[4:].split(",")))); e, tg = c[:3], c[3:]
    elif view == "both":
        tg = (r1.pos + r2.pos) / 2; e = tg + [3.2, -2.2, 1.9]; e[0] = min(e[0], 9.0); e[1] = max(e[1], -1.8)
    else: f = np.array([math.cos(who.yaw), math.sin(who.yaw), 0]); e = who.pos - 2.4 * f + [0, 0, 1.4]; tg = who.pos + 0.8 * f
    o = tg + [0, 0, 0.3] if view == "both" else who.pos + [0, 0, 0.45]; v = e - o; L = float(np.linalg.norm(v)); v = v / L
    hit = sq.sweep_sphere_closest(0.12, tuple(map(float, o)), tuple(map(float, v)), L) if view[:4] != "fix:" else {"hit": False}
    if hit["hit"] and not str(hit.get("collision", "")).startswith("/World/FireAvoidance/"): e = o + v * max(0.5, hit["distance"] - 0.05)
    al = 1.0 if eye is None or np.linalg.norm(e - eye[0]) > 5 else 0.06
    return (e, tg) if eye is None else (eye[0] + al * (e - eye[0]), eye[1] + max(al, 0.12) * (tg - eye[1]))


def main():
    import hospital_fire_module
    fire_config = hospital_fire_module.load_fire_config(A.fire_config or None)
    fire_config.setdefault("flow", {})["steps_per_second"] = 50.0  # 50 Hz 렌더와 동기화
    if not A.no_fire:
        lcfg = fire_config.setdefault("lighting", {})
        lcfg["dim_hospital_lights"] = False   # 천장 조명 메쉬(geo_m_light) 숨김 방지
        lcfg["enable_fog"] = False            # 검은 안개 제거로 Stage Light 시야 확보
    if A.thermal_source:
        fire_config["zones"] = []  # Only the tracked WispyFire effects.
    if not A.no_fire:
        T1.enable_extension("omni.flowusd")
        hospital_fire_module.apply_flow_rtx_settings(fire_config)
        app.update()
    T1.enable_extension("isaacsim.ros2.bridge"); T1.enable_extension("isaacsim.sensors.rtx"); app.update()
    root = T1.get_assets_root_path(); ctx = omni.usd.get_context(); ctx.open_stage(T1.HOSPITAL_USD)
    for _ in range(5): app.update()
    if not A.no_fire:
        hospital_fire_module.apply_flow_rtx_settings(fire_config)
        app.update()
    stage = ctx.get_stage(); far = (-1e4, 1e4); print(f"[SCENE] {T1.prune_hospital_scene(stage, *((far, far) if A.area == 'full' else ()), preserve_flow=A.fire_test)} 개 끔 ({'병원 전체' if A.area == 'full' else '원본과 같은 정리'})", flush=True)
    # 내려가는 계단(서쪽/북동쪽) 위를 막던 무한 z=0 CollisionPlane 을 계단 구멍이 뚫린 바닥 슬랩들로 교체해 실제 계단 메쉬 콜라이더를 노출
    gp = stage.GetPrimAtPath("/World/Hospital/GroundPlane/CollisionPlane")
    if gp and gp.IsValid():
        gp.SetActive(False)
        slabs = [(-100.0, 100.0, -100.0, 100.0)]
        holes = [(-48.35, -42.04, 1.75, 6.97), (10.71, 17.96, 32.25, 36.91), (10.71, 13.36, 30.27, 32.25)]
        for hx0, hx1, hy0, hy1 in holes:
            nxt = []
            for x0, x1, y0, y1 in slabs:
                if x1 <= hx0 or x0 >= hx1 or y1 <= hy0 or y0 >= hy1:
                    nxt.append((x0, x1, y0, y1)); continue
                if x0 < hx0: nxt.append((x0, hx0, y0, y1))
                if x1 > hx1: nxt.append((hx1, x1, y0, y1))
                cx0, cx1 = max(x0, hx0), min(x1, hx1)
                if y0 < hy0: nxt.append((cx0, cx1, y0, hy0))
                if y1 > hy1: nxt.append((cx0, cx1, hy1, y1))
            slabs = nxt
        UsdGeom.Xform.Define(stage, "/World/HospitalFloorCutout")
        for idx, (x0, x1, y0, y1) in enumerate(slabs):
            c = UsdGeom.Cube.Define(stage, f"/World/HospitalFloorCutout/Slab_{idx}")
            c.CreateSizeAttr(1.0); c.GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)
            xf = UsdGeom.Xformable(c); xf.AddTranslateOp().Set(Gf.Vec3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), -0.10))
            xf.AddScaleOp().Set(Gf.Vec3f(x1 - x0, y1 - y0, 0.20)); UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        print(f"[SCENE] 내려가는 계단 2곳 콜라이더 개방 (바닥 슬랩 {len(slabs)}개 교체)", flush=True)
        # 계단 하단/지하층 에셋 미구현 → 돌출 난간 숨김 + 병원 복도 벽과 동일한 M_Wall_Plaster 재질의 바닥~천장 벽체로 계단 2곳 깔끔하게 밀봉
        for rail in ("Geo_M_StairsPlaneHalfRail", "Geo_M_StairsPlaneHalfRail2", "Geo_M_StairsPlaneHalfRail3", "Geo_M_StairsPlaneHalfRail4", "Geo_M_StairsPlaneHalfRail5"):
            rp_ = stage.GetPrimAtPath(f"/World/Hospital/{rail}")
            if rp_ and rp_.IsValid(): UsdGeom.Imageable(rp_).MakeInvisible(); rp_.SetActive(False)
        wall_mat_prim = stage.GetPrimAtPath("/World/Hospital/Geo_M1_WallPanelDoor24/Looks/M_Wall_Plaster")
        if not (wall_mat_prim and wall_mat_prim.IsValid()):
            wall_mat_prim = next((p for p in stage.Traverse(Usd.TraverseInstanceProxies()) if p.IsA(UsdShade.Material) and p.GetName() == "M_Wall_Plaster"), None)
        wall_mat = UsdShade.Material(wall_mat_prim) if wall_mat_prim and wall_mat_prim.IsValid() else None
        UsdGeom.Xform.Define(stage, "/World/StairBlockers")
        for idx, (x0, x1, y0, y1) in enumerate(((-48.35, -41.95, 1.65, 7.15), (10.65, 18.20, 31.98, 36.95), (10.65, 13.45, 30.15, 32.30))):
            b = UsdGeom.Cube.Define(stage, f"/World/StairBlockers/Wall_{idx}")
            b.CreateSizeAttr(1.0)
            xf = UsdGeom.Xformable(b); xf.AddTranslateOp().Set(Gf.Vec3d(0.5 * (x0 + x1), 0.5 * (y0 + y1), 1.55))
            xf.AddScaleOp().Set(Gf.Vec3f(x1 - x0, y1 - y0, 3.10)); UsdPhysics.CollisionAPI.Apply(b.GetPrim())
            if wall_mat: UsdShade.MaterialBindingAPI.Apply(b.GetPrim()).Bind(wall_mat)
        print(f"[SCENE] 내려가는 계단 2곳 복도 동일 재질 벽체 밀봉 완료 (mat={wall_mat_prim.GetPath() if wall_mat_prim else None})", flush=True)
    fire_info = hospital_fire_module.apply_level3_fire(
        stage, config=fire_config, force_enabled=(False if A.no_fire else None),
        preserve_base_flow=A.fire_test,
    )
    print(f"[FIRE] Level3FlowFire: {fire_info}", flush=True)
    if FIRE_POSITIONS and not fire_info["enabled"]:
        raise RuntimeError("--fire-positions requires Level 3 fire to be enabled")
    if A.fire_test and FIRE_POSITIONS:
        activate_original_flow_pipeline(stage)
        flow = stage.GetPrimAtPath("/World/Disaster/FlowFire/flowSimulate_Fire")
        rate = flow.GetAttribute("stepsPerSecond") if flow and flow.IsValid() else None
        if rate:
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                rate.Set(50.0)
            print(f"[FIRE] WispyFire layer 0 synced to {rate.Get()} Hz (render=50 Hz)", flush=True)
        print(
            "[FIRE] Original layer-0 FlowFire pipeline kept active; "
            "its original emitters are disabled for the WispyFire camera check",
            flush=True,
        )
    if A.fire_test:
        if not fire_info["enabled"]:
            raise RuntimeError("--fire-test requires Level 3 fire to be enabled")
        if FIRE_POSITIONS:
            print(
                f"[FIRE] Concentrated floor fire uses WispyFire positions: "
                f"{FIRE_POSITIONS}",
                flush=True,
            )
        else:
            fire_config = hospital_fire_module.load_fire_config(A.fire_config or None)
            test_zone, emitter_count = add_floor_fire_test_zone(
                stage, fire_config.get("flow", {}).get("layer", 2)
            )
            print(
                f"[FIRE] Concentrated floor fire zone: {test_zone}, "
                f"real Flow emitters={emitter_count}, "
                "area=x[0.80,2.45] y[0.90,1.55] z=0.14m",
                flush=True,
            )
    bed_fire = None
    if fire_info["enabled"] and (A.bed_fires or FIRE_POSITIONS):
        import bedside_fire

        bed_fire, selected_beds = bedside_fire.apply_bedside_fire(
            stage,
            count=A.bed_fires,
            seed=A.bed_fire_seed,
            world_positions=FIRE_POSITIONS,
        )
        print(
            f"[FIRE] WispyFire mattresses: {len(selected_beds)}/{A.bed_fires} "
            f"(seed={A.bed_fire_seed}) {selected_beds}; "
            f"world placements: {FIRE_POSITIONS}",
            flush=True,
        )
        # 화염은 순수 볼륨 효과라 라이다·깊이·충돌에 보이지 않음 → 투명 PhysX 원기둥 콜라이더로 라이다·SLAM·A*·DWA·Nav2 우회 유도
        fire_pts = list(FIRE_POSITIONS)
        if not fire_pts and bed_fire and getattr(bed_fire, "effects", None):
            for eff in bed_fire.effects:
                p0 = eff.get("origin") or eff.get("position")
                if p0 is not None: fire_pts.append((float(p0[0]), float(p0[1]), float(p0[2])))
        if fire_pts:
            UsdGeom.Xform.Define(stage, "/World/FireAvoidance")
            for idx, (fx, fy, _fz) in enumerate(fire_pts):
                cyl = UsdGeom.Cylinder.Define(stage, f"/World/FireAvoidance/FireCol_{idx}")
                cyl.CreateRadiusAttr(0.52); cyl.CreateHeightAttr(0.55); cyl.CreateAxisAttr("Z")
                cyl.GetVisibilityAttr().Set(UsdGeom.Tokens.invisible)
                UsdGeom.Xformable(cyl).AddTranslateOp().Set(Gf.Vec3d(float(fx), float(fy), 0.375))
                UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
            print(f"[FIRE] 화염 회피 투명 콜라이더 {len(fire_pts)}개 배치 (r=0.52m, z=0.10~0.65m)", flush=True)
    fire_lights = hospital_fire_module.collect_fire_lights(stage)
    if not A.no_fire and 0.0 < float(A.light_scale) < 1.0:
        for p in stage.Traverse():
            if str(p.GetPath()).startswith("/World/Hospital/") and (p.IsA(UsdLux.LightAPI) or "Light" in p.GetTypeName()):
                at = p.GetAttribute("inputs:intensity") or p.GetAttribute("intensity")
                if at and at.IsValid() and isinstance(at.Get(), (int, float)) and at.Get() > 15.0:
                    at.Set(float(at.Get()) * float(A.light_scale))
    if not A.no_people:
        people_spec = A.people or "5.05,14.2,90,sit_wall;-4.5,9.55,180,sit;-13.4,14.0,90,crouch;-29.5,7.5,90,stand_wave;18.0,14.5,0,stand"
        people_items = [p.strip() for p in people_spec.split(";") if p.strip()]
        T1.HOSPITAL_PEOPLE_SPAWNS = tuple((f"Person_{i+1}", *map(float, p.split(",")[:2]), 0.0, float(p.split(",")[2])) for i, p in enumerate(people_items))
        n_people = T1.spawn_hospital_people(stage, root)
        for root_p in (str(HERE.parent), str(HERE.parent.parent)):
            if root_p not in sys.path: sys.path.insert(0, root_p)
        from rl_locomotion.person_poses import POSE_PRESETS, apply_person_pose
        poses_applied = []
        for i, p in enumerate(people_items):
            pose = (p.split(",") + ["stand"])[3].strip().lower()
            char_path = f"/World/HospitalPeople/Person_{i+1}/Character"
            if pose in POSE_PRESETS:
                apply_person_pose(stage, char_path, pose)
            else:
                ch = T1.UsdGeom.Xformable(stage.GetPrimAtPath(char_path)); old = ch.GetOrderedXformOps(); up = ch.AddTranslateOp(opSuffix="lie"); up.Set(T1.Gf.Vec3d(0, 0, 0.22 if pose == "side" else 0.14)); turn = (ch.AddRotateYOp if pose == "side" else ch.AddRotateXOp)(opSuffix="lie"); turn.Set(90.0); ch.SetXformOpOrder([up, turn, *old])
            poses_applied.append(pose)
        print("[PEOPLE]", n_people, [(round(p[1], 2), round(p[2], 2), poses_applied[i]) for i, p in enumerate(T1.HOSPITAL_PEOPLE_SPAWNS)], flush=True)
    world = World(stage_units_in_meters=1.0, physics_dt=1 / 200, rendering_dt=1 / 50)
    robots = [Robot(i + 1, tuple(map(float, s.split(",")))) for i, s in enumerate(A.spawns.split(";"))]
    for r in robots: r.build(stage, world, root + "/Isaac/Robots/Unitree/Go2/go2.usd")
    r1, r2 = robots; a = math.radians(CAMERA_PITCH) / 2                      # 카메라 · 전조등 값은 원본 main() 그대로
    use_shared_vp = bool(A.fire_test or (not A.no_fire and A.view != "split"))
    shared_product = None
    if use_shared_vp:
        from omni.kit.viewport.utility import get_active_viewport
        viewport = get_active_viewport()
        if viewport is None: raise RuntimeError("No active viewport is available for Flow fire rendering")
        shared_product = viewport.get_render_product_path()
        if not shared_product: raise RuntimeError("Missing Flow viewport render product")
    cam = world.scene.add(T1.Camera(prim_path=r1.path + "/base/FrontCamera", render_product_path=shared_product, name="cam1", frequency=15, resolution=(320, 240), translation=np.array([0.32, 0, 0.06]),
                                    orientation=np.array([math.cos(a), 0, math.sin(a), 0], np.float32), annotator_device="cpu"))
    cam.set_clipping_range(0.05, 50.0)
    for k, v in (("focalLength", 11.0), ("horizontalAperture", 20.955), ("verticalAperture", 15.716)): cam.prim.GetAttribute(k).Set(v)
    L = UsdLux.SphereLight.Define(stage, r1.path + "/base/FrontCamera/Headlight"); L.CreateRadiusAttr(0.18); L.CreateIntensityAttr(float(A.headlight))
    cam3p_ann = None; cam3p_op = None; cam3p_skip = 4; cam3p_res = None; eye3p = None
    if A.cam3p:
        res_s, skip_s = (A.cam3p.split(":") + ["4"])[:2]; cam3p_res = tuple(map(int, res_s.split("x"))); cam3p_skip = max(1, int(skip_s))
        c3 = UsdGeom.Camera.Define(stage, "/World/FollowCam1"); c3.CreateFocalLengthAttr(18.0); c3.CreateClippingRangeAttr(Gf.Vec2f(0.05, 1000.0))
        cam3p_op = UsdGeom.Xformable(c3.GetPrim()).AddTransformOp()
    lid = {}
    for r in robots:
        if (A.lidar1 if r is r1 else A.lidar2) == "ray": continue
        _, p = omni.kit.commands.execute("IsaacSensorCreateRtxLidar", path="/Lidar360", parent=r.path + "/base", config="Slamtec_RPLIDAR_S2E", translation=Gf.Vec3d(0, 0, 0.14))
        lid[r.ns] = rep.create.render_product(str(p.GetPath()), resolution=(128, 128), render_vars=["GenericModelOutput", "RtxSensorMetadata"]).path
    world.reset()
    rgb_render_product = None
    if use_shared_vp:
        viewport.camera_path = cam.prim.GetPath(); viewport.resolution = (320, 240)
        for _ in range(12): app.update()
        rgb_render_product = viewport.get_render_product_path()
        if not rgb_render_product: raise RuntimeError("Go2 Flow RGB viewport render product is unavailable")
        if cam.get_render_product_path() != rgb_render_product:
            raise RuntimeError("Camera and viewport render products differ")
        print(f"[FIRE] RGB and Depth share Flow viewport render product: {rgb_render_product}", flush=True)
    graph(cam, lid, rgb_render_product)
    if cam3p_res is not None:
        # world.reset() 이후 생성 + rep.Annotator 직접 발행 (ROS2CameraHelper frameSkipCount 와 Flow 충돌 방지)
        cam3p_rp = rep.create.render_product("/World/FollowCam1", resolution=cam3p_res)
        cam3p_ann = rep.AnnotatorRegistry.get_annotator("rgb"); cam3p_ann.attach([cam3p_rp.path])
        print(f"[CAM3P] /robot1/camera_3p/image_raw ({cam3p_res[0]}x{cam3p_res[1]}, skip={cam3p_skip}, annotator)", flush=True)
    guard = CamGuard(stage, cam.prim)
    from omni.physx import get_physx_scene_query_interface
    sq = get_physx_scene_query_interface()
    for r in robots: r.ready(sq)
    # 불 모드: 기본 화면은 앞 카메라 (불 RGB) 라서 robot1 · robot2 를 따라가는 창을 따로 하나씩 띄운다
    wins = [SecondWindow(stage, w, i) for i, w in enumerate(("robot1", "robot2") if A.fire_test else ("robot2",))] if A.view == "split" and not A.headless else []
    win2 = next((w for w in wins if w.who == "robot2"), None) if not A.fire_test else None
    world.add_physics_callback("int4", lambda _dt: [r.physics() for r in robots]); world.play(); world.step(render=True)
    for r in robots: r.read()
    ros = Ros(robots)
    if A.thermal_source:
        from thermal_flow import FlowSamples
        samples = FlowSamples(ros.n, "/robot1/camera", CAMERA_PITCH, stage)
    tr = csv.writer(open(A.trace, "w", newline="", buffering=1)) if A.trace else None
    if tr: tr.writerow("wall t robot x y z yaw up cmd_vx cmd_vy cmd_wz vx vy wz falls".split())
    sweeps = {**({"robot2": Sweep(sq, r2, 360)} if A.lidar2 == "ray" else {}), **({"robot1": Sweep(sq, r1, 720, z=0.47, rmax=30.0 if A.lidar1 == "ray" else 12.0)} if A.slam_scan or A.lidar1 == "ray" else {})}; ray_ms = 0.0
    floor_rays = FloorRays(sq, r1) if A.step_rays else None; ray2_ms = 0.0
    print(f"[READY] 로봇 2대 준비 (policy={A.policy})", flush=True); k = 0; eye = None; who = r1; keep = 0.0; log_t = 0.0; w0 = time.time(); s0 = world.current_time; last_w, last_s = w0, s0
    while app.is_running():
        world.step(render=True); k += 1
        if bed_fire:
            bed_fire.update(world.current_time)
        if k % 2 == 0 and fire_lights:
            hospital_fire_module.update_fire_lights(fire_lights, world.current_time)
        if k % 10 == 0: guard.check()
        if not world.is_playing(): continue
        t = sim_t(); now = world.current_time
        for r in robots:
            r.read()
            if t - r.cmd_t > 0.5: r.want[:] = 0
            al = 0.65 if r.runner is not None else 0.35
            r.cmd[:] = (1.0 - al) * r.cmd + al * r.want            # mixed_74k 원본(0.35) 유지, RL 정책은 이중 스무딩 완화
            if k % 25 == 0 and t - r.last_fall > 3 and r.R[2, 2] > 0.95: r.trail = (r.trail + [(float(r.pos[0]), float(r.pos[1]), r.yaw, float(r.pos[2]) + 0.05)])[-6:]
            if tr and k % 10 == 0: tr.writerow([round(time.time(), 2), round(t, 2), r.ns, *[round(float(x), 3) for x in (*r.pos, r.yaw, r.R[2, 2], *r.cmd, *r.v[:2], r.w[2])], r.falls])
        if A.thermal_source and k % 2 == 0:
            samples.publish(bed_fire.effects, r1, ros.stamp(t))
        ros.publish(t)
        c0 = time.perf_counter()
        for ns, sw in sweeps.items():
            o = sw.tick()
            if o is not None: ros.send_scan(t, o, ns)
        ray_ms += (time.perf_counter() - c0) * 1e3
        if floor_rays is not None:
            c1 = time.perf_counter(); xyz = floor_rays.tick()
            if xyz is not None: ros.send_rays(t, xyz)
            ray2_ms += (time.perf_counter() - c1) * 1e3
        # 보기용 카메라: 뒤에서 부드럽게 따라간다
        view = A.view
        if view == "auto":
            if np.abs(r2.cmd).max() > 0.05: who = r2; keep = t
            elif t - keep > 3: who = r1
        elif view in ("robot1", "robot2"): who = r1 if view == "robot1" else r2
        if not use_shared_vp:
            eye = follow(sq, view, who, r1, r2, eye); set_camera_view(eye=eye[0], target=eye[1], **({"viewport_api": win2.main} if win2 else {}))
        if cam3p_op is not None:
            eye3p = follow(sq, "robot1", r1, r1, r2, eye3p)
            cam3p_op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye3p[0]), Gf.Vec3d(*eye3p[1]), Gf.Vec3d(0.0, 0.0, 1.0)).GetInverse())
            if cam3p_ann is not None and k % cam3p_skip == 0:
                ros.send_cam3p(t, cam3p_ann.get_data())
        for w in wins: w.eye = follow(sq, view, r1 if w.who == "robot1" else r2, r1, r2, w.eye); set_camera_view(eye=w.eye[0], target=w.eye[1], camera_prim_path=w.cam, viewport_api=w.api)
        if now - log_t > 5:
            wt = time.time(); print(f"[SIM] t={t:.0f} RTF={(now-last_s)/(wt-last_w):.2f} " + " | ".join(f"{r.ns} ({r.pos[0]:.2f},{r.pos[1]:.2f}) cmd=({r.cmd[0]:.2f},{r.cmd[1]:.2f},{r.cmd[2]:.2f}) 넘어짐 {r.falls}" for r in robots) + f" | 광선 {ray_ms / max(k, 1):.1f} ms/프레임" + (f" | 바닥 광선 {ray2_ms / max(k, 1):.1f} ms/프레임" if floor_rays is not None else ""), flush=True); log_t = now; last_w, last_s = wt, now
        if not A.no_cap:
            late = (now - s0) - (time.time() - w0)
            if late > 0: time.sleep(min(late, 0.05))
            elif late < -0.2: w0, s0 = time.time(), now            # 밀린 시간은 따라잡지 않는다


try: main()
except Exception:
    import traceback; traceback.print_exc(); raise
finally: app.close()
