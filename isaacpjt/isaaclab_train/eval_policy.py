"""학습 후 자동 평가: ares_v1 (마지막 + 성능 좋은 중간 체크포인트) vs Hugging Face 정책.

Play 과제 ARES-Velocity-Rough-Go2-Play-v1, 로봇 64 대, 관측 잡음 · 밀기 · 질량 · 무게중심 · 리셋 무작위 끔,
로봇 재질 고정 (평지 · 거친 지형 = 학습 기본값 0.8/0.6, 저마찰 평지 = 0.4/0.4, 지형 1.0 multiply).
시나리오 (고정 명령, 매 스텝 직접 씀):
  S1 정지 20 s / S2 직진 0.5 m/s 20 s / S3 직진 1.0 m/s 20 s / S4 회전 0.5 rad/s 10 s / S5 직진 0.5 + 회전 0.3 20 s
지형: flat (평지), rough (학습 거친 지형, 난이도 0.4~0.6 = 커리큘럼 중간), lowfric (평지, 마찰 0.4)
지표 (env 마다, 넘어지기 전까지, 처음 1 s 는 속도 오차에서 뺌):
  넘어짐 (base 접촉), 직선 속도 오차 |v_xy − cmd_xy| 평균, 회전 오차 |w_z − cmd_wz| 평균, 실제/명령 비율 (vx, wz),
  S1 정지 밀림 (시작 → 끝 수평 거리), 디딤 중 발 미끄러짐 (접촉력 > 1 N 일 때 발 수평 속도 평균),
  몸 높이 (몸 z − 높이 스캔 바닥 중앙값), 무릎 (calf) 평균 각도
시나리오 성공 = 안 넘어짐 AND 직선 오차 < 0.25 m/s AND 회전 오차 < 0.3 rad/s

사용:
  eval_policy.py --run-dir RUN --terrain flat|rough|lowfric   # 지형 하나 (Isaac Lab 프로세스 하나)
  eval_policy.py --run-dir RUN --summarize                    # eval/results.csv · summary.md · *.png
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import re
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

TASK = "ARES-Velocity-Rough-Go2-Play-v1"
HF_POLICY = os.path.expanduser("~/hf_policy/policy.pt")
SCENARIOS = [("S1", "정지", (0.0, 0.0, 0.0), 20.0), ("S2", "직진 0.5", (0.5, 0.0, 0.0), 20.0),
             ("S3", "직진 1.0", (1.0, 0.0, 0.0), 20.0), ("S4", "회전 0.5", (0.0, 0.0, 0.5), 10.0),
             ("S5", "직진 0.5 + 회전 0.3", (0.5, 0.0, 0.3), 20.0)]
TERRAINS = ("flat", "rough", "lowfric")
LIN_OK, YAW_OK, SETTLE_S = 0.25, 0.3, 1.0
NUM_ENVS = 64


def pick_policies(run_dir):
    """[(이름, 경로)]: ares_v1 마지막, 중간 체크포인트 중 학습 보상 (±10 iteration 평균) 이 가장 높은 것, HF."""
    out = []
    exp = os.path.join(run_dir, "exported")
    its = sorted(int(m.group(1)) for d in glob.glob(os.path.join(exp, "model_*"))
                 if (m := re.search(r"model_(\d+)$", d)))
    if its:
        last = its[-1]
        out.append((f"ares_v1_it{last}", os.path.join(exp, f"model_{last}", "policy.pt")))
        rew = {}
        log = os.path.join(run_dir, "train_log.csv")
        if os.path.exists(log):
            with open(log, encoding="utf-8") as fh:
                for r in csv.DictReader(fh):
                    try:
                        rew[int(r["iteration"])] = float(r["mean_reward"])
                    except ValueError:
                        pass
        best, best_v = None, -math.inf
        for it in its[:-1]:
            if it == 0:
                continue
            w = [v for k, v in rew.items() if abs(k - it) <= 10 and not math.isnan(v)]
            v = sum(w) / len(w) if w else -math.inf
            if v > best_v:
                best, best_v = it, v
        if best is not None:
            out.append((f"ares_v1_it{best}", os.path.join(exp, f"model_{best}", "policy.pt")))
    out.append(("hf_go2_rough", HF_POLICY))
    return out


def configure(env_cfg, terrain):
    import isaaclab.sim as sim_utils  # noqa: F401
    from isaaclab.terrains import MeshPlaneTerrainCfg

    env_cfg.scene.num_envs = NUM_ENVS
    env_cfg.seed = 7
    env_cfg.episode_length_s = 1.0e4                       # time_out 이 평가 중에 안 나게
    env_cfg.observations.policy.enable_corruption = False
    ev = env_cfg.events
    for name in ("add_base_mass", "base_com", "push_robot", "base_external_force_torque"):
        if getattr(ev, name, None) is not None:
            setattr(ev, name, None)
    ev.reset_base.params["velocity_range"] = {}
    ev.reset_base.params["pose_range"] = {}
    ev.reset_robot_joints.params["position_range"] = (1.0, 1.0)
    mu = (0.4, 0.4) if terrain == "lowfric" else (0.8, 0.6)
    from isaaclab.envs import mdp
    from isaaclab.managers import EventTermCfg

    ev.physics_material = EventTermCfg(func=mdp.randomize_rigid_body_material, mode="startup", params={
        "asset_cfg": ev.physics_material.params["asset_cfg"], "static_friction_range": (mu[0], mu[0]),
        "dynamic_friction_range": (mu[1], mu[1]), "restitution_range": (0.0, 0.0), "num_buckets": 1})
    cmd = env_cfg.commands.base_velocity
    cmd.heading_command = False
    cmd.rel_heading_envs = 0.0
    cmd.rel_standing_envs = 0.0
    cmd.resampling_time_range = (1.0e9, 1.0e9)
    cmd.debug_vis = False
    tg = env_cfg.scene.terrain.terrain_generator
    env_cfg.curriculum.terrain_levels = None
    tg.curriculum = False
    if terrain in ("flat", "lowfric"):
        tg.sub_terrains = {"flat": MeshPlaneTerrainCfg(proportion=1.0)}
        tg.num_rows, tg.num_cols = 4, 4
    else:
        tg.num_rows, tg.num_cols = 6, 6
        tg.difficulty_range = (0.4, 0.6)
    return mu


def T(x):
    if hasattr(x, "torch"):
        return x.torch
    if "warp" in type(x).__module__:
        import warp as wp
        return wp.to_torch(x)
    return x


def run_terrain(args):
    from isaaclab.app import add_launcher_args

    from isaaclab_tasks.utils import setup_preset_cli

    ap = argparse.ArgumentParser()
    add_launcher_args(ap)
    ap.set_defaults(device=None)
    argv = ["physics=isaacsim_physx"]
    largs, hydra_args = setup_preset_cli(ap, argv)
    largs.frontend = "torch"
    import torch

    import ares_tasks  # noqa: F401
    from isaaclab_tasks.utils import resolve_task_config

    sys.argv = [sys.argv[0]] + hydra_args
    env_cfg, _ = resolve_task_config(TASK, "")
    mu = configure(env_cfg, args.terrain)
    if largs.device is None:
        largs.device = env_cfg.sim.device
    out_dir = os.path.join(args.run_dir, "eval")
    os.makedirs(out_dir, exist_ok=True)
    policies = pick_policies(args.run_dir)
    print(f"[Eval] 지형 {args.terrain} (로봇 마찰 {mu}), 정책 {[p[0] for p in policies]}", flush=True)
    from isaaclab.app import launch_simulation

    rows = []
    with launch_simulation(env_cfg, largs):
        import gymnasium as gym

        env = gym.make(TASK, cfg=env_cfg)
        u = env.unwrapped
        om = u.observation_manager
        terms = list(om.active_terms["policy"])
        dims = [int(math.prod(d)) for d in om.group_obs_term_dim["policy"]]
        assert sum(dims) == 235, dims
        c0 = sum(dims[:terms.index("velocity_commands")])
        cmd_term = u.command_manager.get_term("base_velocity")
        robot = u.scene["robot"]
        calf_ids, _ = robot.find_joints(".*_calf_joint")
        foot_ids, _ = robot.find_bodies(".*_foot")
        sensor = u.scene["contact_forces"]
        sfoot_ids, _ = sensor.find_bodies(".*_foot")
        scanner = u.scene["height_scanner"]
        dt = u.step_dt
        for pname, ppath in policies:
            policy = torch.jit.load(ppath, map_location=u.device).eval()
            for sid, sname, cmd, dur in SCENARIOS:
                t0 = time.time()
                c = torch.tensor(cmd, device=u.device, dtype=torch.float32)
                n = u.num_envs
                fallen = torch.zeros(n, dtype=torch.bool, device=u.device)
                acc = {k: torch.zeros(n, device=u.device) for k in
                       ("lin_err", "yaw_err", "vx", "wz", "cnt", "height", "calf", "hcnt", "slip", "scnt")}
                with torch.inference_mode():
                    obs, _ = env.reset()
                    start_xy = T(robot.data.root_pos_w)[:, :2].clone()
                    end_xy = start_xy.clone()
                    steps = int(round(dur * float(os.environ.get("ARES_EVAL_TIME_SCALE", "1")) / dt))   # 점검용으로만 줄임
                    for k in range(steps):
                        cmd_term.vel_command_b[:] = c
                        o = obs["policy"].clone()
                        o[:, c0:c0 + 3] = c
                        act = policy(o)
                        obs, _r, term, _tr, _e = env.step(act)
                        t = (k + 1) * dt
                        alive = ~fallen & ~term
                        fallen |= term
                        vb, wb = T(robot.data.root_lin_vel_b), T(robot.data.root_ang_vel_b)
                        pos = T(robot.data.root_pos_w)
                        end_xy = torch.where(alive[:, None], pos[:, :2], end_xy)
                        a = alive.float()
                        hits = T(scanner.data.ray_hits_w)[..., 2]
                        ground = torch.nan_to_num(hits, nan=0.0, posinf=0.0, neginf=0.0).median(dim=1).values
                        acc["height"] += a * (pos[:, 2] - ground)
                        acc["calf"] += a * T(robot.data.joint_pos)[:, calf_ids].mean(dim=1)
                        acc["hcnt"] += a
                        fv = T(robot.data.body_lin_vel_w)[:, foot_ids, :2].norm(dim=-1)
                        ff = T(sensor.data.net_forces_w)[:, sfoot_ids].norm(dim=-1)
                        stance = (ff > 1.0).float()
                        acc["slip"] += a * (fv * stance).sum(dim=1)
                        acc["scnt"] += a * stance.sum(dim=1)
                        if t > SETTLE_S:
                            acc["lin_err"] += a * (vb[:, :2] - c[:2]).norm(dim=1)
                            acc["yaw_err"] += a * (wb[:, 2] - c[2]).abs()
                            acc["vx"] += a * vb[:, 0]
                            acc["wz"] += a * wb[:, 2]
                            acc["cnt"] += a
                cnt = acc["cnt"].clamp(min=1)
                lin_err = acc["lin_err"] / cnt
                yaw_err = acc["yaw_err"] / cnt
                ok = (~fallen) & (lin_err < LIN_OK) & (yaw_err < YAW_OK)
                vx, wz = acc["vx"] / cnt, acc["wz"] / cnt
                stand = ~fallen
                m = lambda x: float(x[stand].mean()) if bool(stand.any()) else float("nan")  # noqa: E731
                row = {"terrain": args.terrain, "policy": pname, "scenario": sid, "scenario_name": sname,
                       "cmd_vx": cmd[0], "cmd_wz": cmd[2], "duration_s": dur, "num_envs": n,
                       "not_fallen_rate": float((~fallen).float().mean()),
                       "scenario_success_rate": float(ok.float().mean()),
                       "lin_vel_err": m(lin_err), "yaw_rate_err": m(yaw_err),
                       "vx_ratio": (m(vx) / cmd[0]) if cmd[0] else float("nan"),
                       "wz_ratio": (m(wz) / cmd[2]) if cmd[2] else float("nan"),
                       "drift_m": m((end_xy - start_xy).norm(dim=1)) if sid == "S1" else float("nan"),
                       "stance_slip_mps": float((acc["slip"].sum() / acc["scnt"].sum().clamp(min=1))),
                       "body_height_m": float((acc["height"] / acc["hcnt"].clamp(min=1))[stand].mean())
                       if bool(stand.any()) else float("nan"),
                       "calf_rad": float((acc["calf"] / acc["hcnt"].clamp(min=1))[stand].mean())
                       if bool(stand.any()) else float("nan"),
                       "wall_s": round(time.time() - t0, 1)}
                rows.append(row)
                write_rows(out_dir, args.terrain, rows)        # 매번 저장 (Kit 종료가 프로세스를 끝내도 남게)
                print(f"[Eval] {args.terrain} {pname} {sid}: 성공 {row['scenario_success_rate']:.2f} "
                      f"안넘어짐 {row['not_fallen_rate']:.2f} 직선오차 {row['lin_vel_err']:.3f} "
                      f"회전오차 {row['yaw_rate_err']:.3f} 높이 {row['body_height_m']:.3f} ({row['wall_s']} s)", flush=True)
        print(f"[Eval] 저장 {os.path.join(out_dir, f'results_{args.terrain}.csv')}", flush=True)
        env.close()
    return 0


def write_rows(out_dir, terrain, rows):
    path = os.path.join(out_dir, f"results_{terrain}.csv")
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def summarize(run_dir):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    out_dir = os.path.join(run_dir, "eval")
    os.makedirs(out_dir, exist_ok=True)
    rows = []
    for t in TERRAINS:
        p = os.path.join(out_dir, f"results_{t}.csv")
        if os.path.exists(p):
            with open(p, encoding="utf-8") as fh:
                rows += list(csv.DictReader(fh))
    if rows:
        with open(os.path.join(out_dir, "results.csv"), "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    f = lambda r, k: float(r[k]) if r[k] not in ("", "nan") else float("nan")  # noqa: E731
    pols = list(dict.fromkeys(r["policy"] for r in rows))
    L = [f"# ares_v1 평가 ({os.path.basename(run_dir)})", ""]
    L.append("Play 과제, 로봇 64 대, 랜덤화 · 관측 잡음 끔. 성공 = 안 넘어짐 AND 직선 오차 < 0.25 m/s AND 회전 오차 < 0.3 rad/s "
             "(처음 1 s 제외). 지형: flat = 평지 (로봇 0.8/0.6), rough = 거친 지형 난이도 0.4~0.6, lowfric = 평지 마찰 0.4.")
    L.append("")
    missing = [t for t in TERRAINS if not any(r["terrain"] == t for r in rows)]
    if missing:
        L.append(f"**주의: 결과 없는 지형 {missing} (로그 eval_<지형>.log 확인)**\n")
    for t in TERRAINS:
        tr = [r for r in rows if r["terrain"] == t]
        if not tr:
            continue
        L.append(f"## {t}\n")
        L.append("| 시나리오 | 정책 | 성공률 | 안 넘어짐 | 직선 오차 | 회전 오차 | vx 비율 | wz 비율 | S1 밀림 m | "
                 "디딤 미끄러짐 m/s | 몸 높이 m | 무릎 rad |")
        L.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
        for r in tr:
            L.append(f"| {r['scenario']} {r['scenario_name']} | {r['policy']} | {f(r, 'scenario_success_rate'):.2f} | "
                     f"{f(r, 'not_fallen_rate'):.2f} | {f(r, 'lin_vel_err'):.3f} | {f(r, 'yaw_rate_err'):.3f} | "
                     f"{f(r, 'vx_ratio'):.2f} | {f(r, 'wz_ratio'):.2f} | {f(r, 'drift_m'):.3f} | "
                     f"{f(r, 'stance_slip_mps'):.3f} | {f(r, 'body_height_m'):.3f} | {f(r, 'calf_rad'):+.2f} |")
        L.append("")
    # 해석: 정책별 평균 성공률, 지형별
    if rows:
        L.append("## 해석 (자동)\n")
        L.append("| 정책 | " + " | ".join(f"{t} 성공률 평균" for t in TERRAINS) + " | S1 밀림 평균 (flat) | 회전 오차 S4 (flat) |")
        L.append("|---|" + "---|" * (len(TERRAINS) + 2))
        means = {}
        for p in pols:
            cells = []
            for t in TERRAINS:
                v = [f(r, "scenario_success_rate") for r in rows if r["policy"] == p and r["terrain"] == t]
                means[(p, t)] = sum(v) / len(v) if v else float("nan")
                cells.append(f"{means[(p, t)]:.2f}")
            s1 = [f(r, "drift_m") for r in rows if r["policy"] == p and r["terrain"] == "flat" and r["scenario"] == "S1"]
            s4 = [f(r, "yaw_rate_err") for r in rows if r["policy"] == p and r["terrain"] == "flat" and r["scenario"] == "S4"]
            L.append(f"| {p} | " + " | ".join(cells) + f" | {s1[0] if s1 else float('nan'):.3f} | "
                     f"{s4[0] if s4 else float('nan'):.3f} |")
        L.append("")
        ares = [p for p in pols if p.startswith("ares")]
        if ares and "hf_go2_rough" in pols:
            a = ares[0]
            for t in TERRAINS:
                d = means.get((a, t), float("nan")) - means.get(("hf_go2_rough", t), float("nan"))
                if not math.isnan(d):
                    L.append(f"- {t}: {a} 성공률 평균이 HF 보다 {d:+.2f} ({'좋음' if d > 0.02 else '나쁨' if d < -0.02 else '비슷'})")
            L.append("")
    # 학습 곡선
    log = os.path.join(run_dir, "train_log.csv")
    if os.path.exists(log):
        with open(log, encoding="utf-8") as fh:
            tr = list(csv.DictReader(fh))
        it = [int(r["iteration"]) for r in tr]
        keys = [("mean_reward", "mean reward"), ("mean_episode_length_s", "episode length [s]"),
                ("success_rate", "success rate (time_out / done)"), ("terrain_level", "terrain level"),
                ("error_vel_xy", "lin vel error"), ("error_vel_yaw", "yaw rate error"),
                ("mean_noise_std", "action noise std"), ("iter_time_s", "iteration time [s]")]
        fig, axes = plt.subplots(2, 4, figsize=(18, 7))
        for ax, (k, lab) in zip(axes.flat, keys):
            ax.plot(it, [float(r[k]) if r[k] not in ("", "nan") else float("nan") for r in tr])
            ax.set_title(lab)
            ax.set_xlabel("iteration")
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, "learning_curves.png"), dpi=100)
        last = tr[-1]
        L.append(f"학습 마지막 iteration {last['iteration']}: 보상 {float(last['mean_reward']):.2f}, 에피소드 "
                 f"{float(last['mean_episode_length_s']):.1f} s, 성공률 {float(last['success_rate']):.2f}, "
                 f"지형 단계 {float(last['terrain_level']):.2f}\n")
    if rows:
        fig, axes = plt.subplots(1, len(TERRAINS), figsize=(6 * len(TERRAINS), 4), sharey=True)
        sc = [s[0] for s in SCENARIOS]
        w = 0.8 / max(len(pols), 1)
        for ax, t in zip(axes, TERRAINS):
            for k, p in enumerate(pols):
                v = []
                for s in sc:
                    m = [f(r, "scenario_success_rate") for r in rows if r["terrain"] == t and r["policy"] == p
                         and r["scenario"] == s]
                    v.append(m[0] if m else float("nan"))
                ax.bar([i + k * w for i in range(len(sc))], v, w, label=p)
            ax.set_xticks([i + w * (len(pols) - 1) / 2 for i in range(len(sc))], sc)
            ax.set_title(f"{t}: scenario success rate")
            ax.set_ylim(0, 1.05)
        axes[0].legend()
        fig.tight_layout()
        fig.savefig(os.path.join(out_dir, "policy_compare.png"), dpi=100)
    L.append("그림: learning_curves.png, policy_compare.png. 원자료: results.csv")
    with open(os.path.join(out_dir, "summary.md"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(L) + "\n")
    print("\n".join(L))
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--terrain", choices=TERRAINS)
    ap.add_argument("--summarize", action="store_true")
    args, _ = ap.parse_known_args()
    args.run_dir = os.path.expanduser(args.run_dir)
    if args.summarize:
        return summarize(args.run_dir)
    sys.argv = [sys.argv[0]]
    return run_terrain(args)


if __name__ == "__main__":
    rc = main()
    sys.stdout.flush()
    os._exit(rc or 0)
