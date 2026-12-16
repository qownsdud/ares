"""턱 높이별 걷기 시험 (E38): 평평한 빈 장면에 상자 · 떠 있는 막대 · 병원 둥근 의자를 놓고, 정책 (mixed_74k) 만으로 직진시켜 넘는지 본다.

    python.sh int4/tools/step_test.py --out <폴더> [--plan plan.json] [--only 이름,...] [--reps 5] [--video]

- 로봇 · 정책 · 관절 제어 (KP 25, KD 0.5, 4 물리 스텝마다 정책) 와 넘어짐 판정은 sim_2robots.py 와 같다. 물리 1/200 s.
- 바닥: 기본 평면, 마찰 0.5 / 0.5, 튕김 0 (병원 바닥에는 물리 재질이 없어 PhysX 기본값과 같다).
- 장애물 회피 없음: 출발선 → 장애물 → 1 m 뒤를 잇는 직선을 따라 앞으로만 (방향만 DWA 와 같은 이득 1.25 로 붙잡음, 옆 속도 0).
- 발 · 몸과 장애물의 접촉은 PhysX 접촉 보고 (PhysxContactReportAPI) 로 물리 스텝마다 센다.
  발이 장애물 윗면 (윗면 - 1.5 cm 위) 에 닿으면 "올라탐", 옆면에만 닿으면 "부딪힘", 발이 아닌 부분 (종아리 · 허벅지 · 몸) 이 닿으면 "몸 닿음".
- 결과: 통과 / 올라타서 통과 / 걸림 (3 s 동안 5 cm 못 감) / 넘어짐 / 시간 초과.
--video: 조건마다 한 번씩 옆 카메라로 시뮬 렌더만 녹화 (viewport_recorder, ARES_REC_CTL). 측정 횟수에는 넣지 않는다.
"""
import argparse, csv, json, math, os, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent; INT4 = HERE.parent; SCRIPTS = INT4.parent / "isaacpjt" / "scripts"
ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True); ap.add_argument("--reps", type=int, default=5); ap.add_argument("--only", default="")
ap.add_argument("--video", action="store_true"); ap.add_argument("--window", action="store_true", help="창을 띄운다 (기본은 headless)")
A = ap.parse_args()
sys.path[:0] = [str(INT4), str(SCRIPTS)]; sys.argv = [sys.argv[0]] + ([] if A.window else ["--headless"])
import run_go2_hospital_mapping as T1                  # noqa: E402  (여기서 Isaac 이 켜진다)
import viewport_recorder                               # noqa: E402
import numpy as np, omni.usd, torch                    # noqa: E401,E402
from pxr import Gf, PhysicsSchemaTools, PhysxSchema, UsdGeom, UsdLux, UsdPhysics  # noqa: E402
from isaacsim.core.api import World                    # noqa: E402
from isaacsim.core.prims import SingleArticulation     # noqa: E402
from isaacsim.core.utils.rotations import quat_to_rot_matrix  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction      # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view     # noqa: E402
from omni.physx import get_physx_scene_query_interface, get_physx_simulation_interface  # noqa: E402

app = T1.simulation_app; REC = viewport_recorder.attach(app) if A.video else None; torch.set_num_threads(2)
KP, KD, CMD_SCALE = 25.0, 0.5, np.array([0.5, 1, 1], np.float32)
FEET = ("FL_foot", "FR_foot", "RL_foot", "RR_foot")              # 발. 이름에 calf 가 든 것은 종아리 (아랫다리), 나머지 (허벅지 · 엉덩이 · 몸통 · 머리) 는 몸
OFF = 0.40                                                         # 의자: 걷는 직선과 의자 중심 사이
LANE = 6.0                                                         # 조건마다 y 로 6 m 씩 떨어진 길
OUT = Path(A.out); OUT.mkdir(parents=True, exist_ok=True)


def conditions():
    """(이름, 종류, 높이, 각도[도], 속도[m/s])"""
    c = [("flat_v0.9", "flat", 0.0, 0, 0.9), ("flat_v0.4", "flat", 0.0, 0, 0.4)]
    for h in (0.04, 0.08, 0.10, 0.12, 0.14, 0.16, 0.20):
        for a in (0, 45): c.append((f"box{h:.2f}_a{a}_v0.9", "box", h, a, 0.9))
        if 0.10 <= h <= 0.16: c.append((f"box{h:.2f}_a0_v0.4", "box", h, 0, 0.4))
    for h in (0.10, 0.14, 0.18):
        for a in (0, 45): c.append((f"bar{h:.2f}_a{a}_v0.9", "bar", h, a, 0.9))
        c.append((f"bar{h:.2f}_a0_v0.4", "bar", h, 0, 0.4))
    c += [("chair_tip_v0.9", "chair_tip", 0.0, 0, 0.9), ("chair_gap_v0.9", "chair_gap", 0.0, 0, 0.9)]
    return c


class Go2:
    path = "/World/Go2"

    def build(self, world, usd):
        T1.add_reference_to_stage(usd, self.path); st = omni.usd.get_context().get_stage(); self.links = {}
        for p in st.Traverse():
            s = str(p.GetPath())
            if not s.startswith(self.path + "/"): continue
            if p.IsA(UsdPhysics.RevoluteJoint):
                d = UsdPhysics.DriveAPI.Get(p, "angular")
                if d: d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(0.0)
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr().Set(0.0); self.links[s] = p.GetName()
        self.art = world.scene.add(SingleArticulation(prim_path=self.path, name="go2", position=np.array([0, 0, 0.42])))
        self.cmd = np.zeros(3, np.float32); self.step = 0; self.calm = 99; self.fallen = False

    def ready(self):
        n = list(self.art.dof_names); self.s2m = np.array([n.index(j) for j in T1.MODEL_JOINT_NAMES]); self.m2s = np.array([T1.MODEL_JOINT_NAMES.index(j) for j in n])
        self.q0 = T1.MOE_DEFAULT_POS[self.m2s]; self.lim = T1.MOE_EFFORT_LIMITS[self.m2s]

    def put(self, x, y, yaw):
        c = self.art.get_articulation_controller(); c.set_gains(kps=np.zeros(12, np.float32), kds=np.zeros(12, np.float32)); c.set_max_efforts(self.lim)
        self.policy = torch.jit.load(str(T1.MIXED_74K_POLICY_PATH), map_location="cpu").eval()      # 정책 안의 기록도 처음부터
        q = np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)], np.float32)
        self.art.set_world_pose(position=np.array([x, y, 0.42]), orientation=q); z = np.zeros(3, np.float32)
        self.art.set_linear_velocity(z); self.art.set_angular_velocity(z); self.art.set_joint_positions(self.q0); self.art.set_joint_velocities(np.zeros(12, np.float32))
        self.act = np.zeros(12, np.float32); self.target = self.q0.copy(); self.step = 0; self.cmd[:] = 0; self.calm = 99; self.fallen = False

    def physics(self):                                  # sim_2robots.Robot.physics 와 같은 계산 (넘어지면 세우지 않고 표시만)
        if self.fallen or not hasattr(self, "policy"): return          # put() 전에는 아무것도 안 함
        q = self.art.get_joint_positions().astype(np.float32); qd = self.art.get_joint_velocities().astype(np.float32)
        if self.step % 4 == 0:
            pos, quat = self.art.get_world_pose(); g = T1.gravity_from_quat(quat)
            if g[2] > -0.25 or pos[2] < 0.08: self.fallen = True; return
            still = np.all(np.abs(self.cmd) < 0.04); v = float(np.linalg.norm(self.art.get_linear_velocity()[:2])); self.calm = self.calm + 1 if still and v < 0.15 else (0 if not still or v > 0.3 else self.calm)
            if still and self.calm >= 15: self.act[:] = 0; self.target = self.q0.copy()
            else:
                w = (quat_to_rot_matrix(quat).T @ self.art.get_angular_velocity()).astype(np.float32)
                o = np.concatenate([w * 0.25, g, self.cmd * CMD_SCALE, q[self.s2m] - T1.MOE_DEFAULT_POS, qd[self.s2m] * 0.05, self.act]).astype(np.float32)
                with torch.no_grad(): self.act = np.clip(self.policy(torch.from_numpy(o)[None])[0].numpy(), -10, 10).astype(np.float32)
                self.target = (T1.MOE_DEFAULT_POS + self.act * 0.25)[self.m2s]
        self.art.apply_action(ArticulationAction(joint_efforts=np.clip(KP * (self.target - q) - KD * qd, -self.lim, self.lim))); self.step += 1


def add_box(stage, path, centre, size, yaw_deg):
    c = UsdGeom.Cube.Define(stage, path); c.CreateSizeAttr(1.0); x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(*centre)); x.AddRotateZOp().Set(float(yaw_deg)); x.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim()); PhysxSchema.PhysxContactReportAPI.Apply(c.GetPrim()).CreateThresholdAttr().Set(0.0)
    c.CreateDisplayColorAttr([Gf.Vec3f(0.85, 0.45, 0.15)])


def layout(stage, root):
    """조건마다 길 하나: 장애물 중심 (0, y). 로봇은 +x 로 걷는다 (의자만 방향이 다름). 돌려주는 것: 이름 → 출발 · 방향 · 장애물 앞뒤 [m]"""
    lanes = {}
    for k, (name, kind, h, ang, v) in enumerate(conditions()):
        y = k * LANE; ob = f"/World/Obs_{k:02d}"
        if kind == "box": add_box(stage, ob, (0, y, h / 2), (0.30, 2.0, h), ang); half = 0.15 / math.cos(math.radians(ang))
        elif kind == "bar": add_box(stage, ob, (0, y, h - 0.02), (0.06, 2.0, 0.04), ang); half = 0.03 / math.cos(math.radians(ang))
        else: half = 0.0
        if kind.startswith("chair"):
            p = stage.DefinePrim(ob, "Xform"); p.GetReferences().AddReference(root + "/Isaac/Environments/Hospital/Props/SM_Chair_01a.usd")
            UsdGeom.Xformable(p).AddTranslateOp().Set(Gf.Vec3d(0, y, 0.001))
        lanes[name] = dict(k=k, kind=kind, h=h, ang=ang, v=v, y=y, obs=ob, half=half)
    return lanes


def chair_arms(sq, y):
    """의자 받침 다리 방향 [도]: 중심에서 0.25~0.45 m 를 위 (0.40 m, 앉는 판 아래) 에서 아래로 훑어 윗면이 0.09~0.22 m 인 각도 (1도씩) 무리의 가운데"""
    hit = []
    for a in range(360):
        r = math.radians(a); n = 0
        for rr in np.arange(0.25, 0.46, 0.02):
            h = sq.raycast_closest((float(rr * math.cos(r)), float(y + rr * math.sin(r)), 0.40), (0.0, 0.0, -1.0), 0.40)
            n += bool(h["hit"]) and 0.09 <= 0.40 - h["distance"] <= 0.22
        hit.append(n >= 3)
    arms, a = [], 0
    while a < 360:
        if hit[a] and not hit[a - 1]:
            b = a
            while hit[(b + 1) % 360] and b - a < 40: b += 1
            arms.append(((a + b) / 2) % 360); a = b
        a += 1
    return sorted(arms)


def route(lane, arms):
    """출발점 · 방향 · 장애물 들어가는 / 나오는 거리 (출발점에서 직선 거리) 와 '지나감' 거리"""
    if lane["kind"].startswith("chair"):
        # 기둥 · 앉는 판 아래 기계에 몸이 부딪히지 않게 중심에서 옆으로 OFF (0.40 m) 떨어진 직선 (안쪽 발은 중심에서 약 0.26 m → 다리 위를 지난다). 받침 원 (반지름 0.53) 에 들어가는 자리가
        # tip: 다리 하나의 끝, gap: 두 다리 사이 가운데. 들어가는 자리 각도 = 방향 + 180 - atan(0.30 / 0.40) 쯤 (반지름 0.5 기준)
        ent = math.degrees(math.atan2(OFF, -math.sqrt(0.5 ** 2 - OFF ** 2)))
        want = arms[0] if lane["kind"] == "chair_tip" else (arms[0] + ((arms[1] - arms[0]) % 360) / 2) % 360
        th = math.radians(want - ent); d = np.array([math.cos(th), math.sin(th)]); n = np.array([-d[1], d[0]])
        c = np.array([0.0, lane["y"]]); half = math.sqrt(0.53 ** 2 - OFF ** 2); start = c + OFF * n - (half + 1.5) * d
        return start, th, 1.5 - 0.1, 1.5 + 2 * half + 0.1, 1.5 + 2 * half + 1.0
    start = np.array([-1.5 - 0.3, lane["y"]]); s_in = 1.5 + 0.3 - lane["half"] - 0.1
    return start, 0.0, s_in, 1.8 + lane["half"] + 0.1, 1.8 + lane["half"] + 1.0


def main():
    root = T1.get_assets_root_path(); ctx = omni.usd.get_context(); ctx.new_stage()
    for _ in range(5): app.update()
    stage = ctx.get_stage(); world = World(stage_units_in_meters=1.0, physics_dt=1 / 200, rendering_dt=1 / 50)
    world.scene.add_default_ground_plane(static_friction=0.5, dynamic_friction=0.5, restitution=0.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/Sun"); sun.CreateIntensityAttr(3000.0); UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-40, 0, 30))
    UsdLux.DomeLight.Define(stage, "/World/Sky").CreateIntensityAttr(600.0)
    lanes = layout(stage, root)
    for _ in range(60): app.update()                                   # 의자 (S3 참조) 를 다 불러올 때까지
    robot = Go2(); robot.build(world, root + "/Isaac/Robots/Unitree/Go2/go2.usd")
    world.reset(); robot.ready(); sim = get_physx_simulation_interface(); sq = get_physx_scene_query_interface()
    obs_paths = {L["obs"]: n for n, L in lanes.items()}
    S = dict(contacts=[])                                           # 이번 물리 스텝의 접촉 (발 / 몸, 장애물, 높이)

    def on_physics(_dt):
        robot.physics(); hd, data = sim.get_contact_report()
        for h in hd:
            a, b = str(PhysicsSchemaTools.intToSdfPath(h.actor0)), str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            ca, cb = str(PhysicsSchemaTools.intToSdfPath(h.collider0)), str(PhysicsSchemaTools.intToSdfPath(h.collider1))
            me, other = (a, cb) if a.startswith(Go2.path) else ((b, ca) if b.startswith(Go2.path) else (None, None))
            if me is None: continue
            ob = next((o for o in obs_paths if other.startswith(o)), None)
            if ob is None: continue
            pts = [data[i] for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data)]
            if not pts: continue
            z = max(c.position.z for c in pts); nz = max(abs(c.normal.z) for c in pts)          # 윗면 접촉은 법선이 거의 수직
            S["contacts"].append((robot.links.get(me, me.rsplit("/", 1)[-1]), obs_paths[ob], z, nz))
    world.add_physics_callback("step_test", on_physics); world.play(); world.step(render=A.video)
    for _ in range(20): world.step(render=A.video)
    arms = {}
    for n, L in lanes.items():
        if L["kind"].startswith("chair"): arms[n] = chair_arms(sq, L["y"]); print("[ARMS]", n, [round(a) for a in arms[n]], flush=True)
    json.dump({n: {**L, "arms": arms.get(n)} for n, L in lanes.items()}, open(OUT / "lanes.json", "w"), indent=1)
    only = set(filter(None, A.only.split(",")))
    rows_f = OUT / ("video_runs.csv" if A.video else "runs.csv"); new = not rows_f.exists(); fout = open(rows_f, "a", newline="", buffering=1); W = csv.writer(fout)
    cols = "cond kind h ang v rep result t_pass tilt_max tilt_flat_p95 pitch_flat_mean roll_flat_absmax z_rise_max stuck_s foot_top foot_side shin_hit body_hit body_parts body_z on_top_s wall_s".split()
    if new: W.writerow(cols)
    done = set()
    if rows_f.exists():
        for r in csv.DictReader(open(rows_f)): done.add((r["cond"], int(r["rep"])))
    w0 = time.time(); s0 = world.current_time; print("[READY]", len(lanes), "조건", flush=True)
    for name, L in lanes.items():
        if only and name not in only: continue
        reps = 1 if A.video else A.reps
        for rep in range(reps):
            if (name, rep) in done: continue
            start, th, s_in, s_out, s_pass = route(L, arms.get(name))
            d = np.array([math.cos(th), math.sin(th)]); n_ = np.array([-d[1], d[0]])
            robot.put(start[0], start[1], th)
            t_stand = world.current_time
            while world.current_time - t_stand < 1.0: world.step(render=A.video)          # 1 s 서 있기 (world.step 은 물리 한 번 = 5 ms)
            if A.video:
                mid = start + d * (s_in + s_out) / 2; eye = mid - n_ * 2.4 - d * 0.3
                set_camera_view(eye=[eye[0], eye[1], 0.8], target=[mid[0], mid[1], 0.2], camera_prim_path="/OmniverseKit_Persp")
                vid = OUT / "video" / f"{name}.mp4"; vid.parent.mkdir(exist_ok=True); open(os.environ["ARES_REC_CTL"], "w").write(str(vid)); w1 = time.time()
                while time.time() - w1 < 1.5: world.step(render=True); time.sleep(0.01)          # 녹화가 켜질 때까지 (0.5 s 마다 확인)
            S["contacts"].clear(); t0 = world.current_time; limit = (s_pass / L["v"]) * 1.6 + 4.0; hist = []; tilt, zr = [], []; z0 = None
            top_s = 0.0; foot_top = foot_side = shin = body = 0; pr = []; tt = []; bz = []; parts = set(); result = None; t_pass = ""; stuck_s = 0.0; wall0 = time.time()
            while True:
                t = world.current_time - t0; ramp = min(1.0, t / 0.5)
                pos, quat = robot.art.get_world_pose(); R = quat_to_rot_matrix(quat); yaw = math.atan2(R[1, 0], R[0, 0])
                p = np.array(pos[:2]) - start; s = float(p @ d); e = float(p @ n_)
                look = start + d * (s + 1.0); err = math.atan2(look[1] - pos[1], look[0] - pos[0]) - yaw; err = math.atan2(math.sin(err), math.cos(err))
                robot.cmd[:] = (L["v"] * ramp, 0.0, float(np.clip(1.25 * err, -0.95, 0.95)))
                tb = world.current_time; world.step(render=A.video); dt = world.current_time - tb
                if A.video:                                                  # 영상은 실제 속도로 (녹화는 벽시계 기준)
                    lag = (world.current_time - t0) - (time.time() - wall0)
                    if lag > 0: time.sleep(lag)
                pr.append((math.degrees(math.asin(max(-1, min(1, -R[2, 0])))), math.degrees(math.atan2(R[2, 1], R[2, 2]))))
                up = float(R[2, 2]); tilt.append(math.degrees(math.acos(max(-1, min(1, up))))); z0 = pos[2] if z0 is None and t > 0.3 else z0; zr.append(pos[2] - (z0 or pos[2]))
                hist.append((t, s)); on_top = False; tt.append(t)
                for link, _ob, z, nz in S["contacts"]:
                    if link in FEET:
                        top = nz > 0.7 and (z >= L["h"] - 0.02 if L["kind"] in ("box", "bar") else z >= 0.09)
                        if top: foot_top += 1; on_top = True
                        else: foot_side += 1
                    elif "calf" in link: shin += 1
                    else: body += 1; parts.add(link); bz.append(z)
                S["contacts"].clear(); top_s += dt if on_top else 0.0
                v_now = float(np.linalg.norm(robot.art.get_linear_velocity()[:2]))
                if s_in - 0.5 < s < s_out + 0.3 and v_now < 0.10: stuck_s += dt
                if robot.fallen: result = "넘어짐"; break
                if s >= s_pass: result = "올라타서 통과" if foot_top else "통과"; t_pass = round(t, 2); break
                back = [q for q in hist if q[0] >= t - 3.0]
                if t > 3.5 and back[-1][1] - back[0][1] < 0.05: result = "걸림"; break
                if t > limit: result = "시간 초과"; break
            robot.cmd[:] = 0
            if A.video:
                w1 = time.time()
                while time.time() - w1 < 1.0: world.step(render=True); time.sleep(0.01)
                os.remove(os.environ["ARES_REC_CTL"]); [world.step(render=True) for _ in range(10)]
            T_ = np.array(tt); TL = np.array(tilt); PR = np.array(pr); go = T_ >= 0.8                  # 처음 0.8 s (서 있다가 걷기 시작) 는 뺀다
            fl = go & (np.array([q[1] for q in hist]) < s_in - 0.3); flat = TL[fl]
            row = [name, L["kind"], L["h"], L["ang"], L["v"], rep, result, t_pass, round(float(TL[go].max()) if go.any() else 0, 1), round(float(np.percentile(flat, 95)) if flat.size else 0, 1),
                   round(float(PR[fl, 0].mean()) if fl.any() else 0, 1), round(float(np.abs(PR[fl, 1]).max()) if fl.any() else 0, 1),
                   round(max(zr), 3), round(stuck_s, 1), foot_top, foot_side, shin, body, "|".join(sorted(parts)), (f"{min(bz):.2f}~{max(bz):.2f}" if bz else ""), round(top_s, 2), round(time.time() - wall0, 1)]
            W.writerow(row); print("[RUN]", *row, flush=True)
            (OUT / "ts").mkdir(exist_ok=True); np.savez_compressed(OUT / "ts" / f"{name}_{rep}.npz", t=np.array([q[0] for q in hist]), s=np.array([q[1] for q in hist]), tilt=np.array(tilt), pr=np.array(pr), zr=np.array(zr))
    rtf = (world.current_time - s0) / max(1e-6, time.time() - w0); print(f"[DONE] sim {world.current_time - s0:.0f} s, wall {time.time() - w0:.0f} s, RTF {rtf:.2f}", flush=True)
    fout.close(); app.close()


main()
