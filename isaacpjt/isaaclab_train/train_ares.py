"""ares_v1 학습 (Isaac Lab 3.0 rsl_rl 학습 entrypoint 와 같은 순서, 로그 위치 · 기록만 덧붙임).

isaaclab_rl/entrypoints/backends/train_rsl_rl.py 의 _run 을 따라가되:
  - 로그 폴더: <--run-root>/<--run-name>_<날짜시각>/ (TensorBoard, model_*.pt, params/)
  - train_log.csv: 매 iteration 지표 (아래 COLUMNS), WARN 줄 (보상 NaN · 에피소드 길이 200 iteration 그대로 ·
    행동 표준편차 1.0 넘어 계속 커짐 · GPU 메모리 부족)
  - 체크포인트 저장 (save_interval=100 + 마지막) 마다 exported/model_<it>/policy.pt (TorchScript, 235 → 12)
  - run_info.json: 과제, seed, num_envs, 바꾼 설정 5 개, git 커밋, 버전, 시작 시각
  - 시작 전에 관측 항목 · 순서 · 보상 항목 · 가중치 · 몇 env 의 실제 마찰 값을 출력 (setup_report.json)
메모리 부족 (CUDA OOM) 이면 종료 코드 99 (run_train.sh 가 num_envs 2048 로 다시 시작).

실행 예: ~/il/bin/python train_ares.py --task ARES-Velocity-Rough-Go2-v1 --num_envs 4096 --seed 42 \
           --max_iterations 1500 physics=isaacsim_physx
"""

from __future__ import annotations

import csv
import datetime as dt
import importlib.metadata as md
import json
import math
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

OOM_EXIT = 99
OBS_EXPECTED = [("base_lin_vel", 3), ("base_ang_vel", 3), ("projected_gravity", 3), ("velocity_commands", 3),
                ("joint_pos", 12), ("joint_vel", 12), ("actions", 12), ("height_scan", 187)]


def pop_opt(argv, name, default):
    if name in argv:
        i = argv.index(name)
        val = argv[i + 1]
        del argv[i:i + 2]
        return val
    return default


def git_info():
    def g(*a):
        try:
            return subprocess.run(["git", "-C", HERE, *a], capture_output=True, text=True, timeout=10).stdout.strip()
        except Exception:  # noqa: BLE001
            return ""
    return {"commit": g("rev-parse", "HEAD"), "branch": g("rev-parse", "--abbrev-ref", "HEAD"),
            "dirty": bool(g("status", "--porcelain", "--", HERE))}


def versions():
    out = {}
    for p in ("isaaclab", "isaacsim", "rsl-rl-lib", "torch"):
        try:
            out[p] = md.version(p)
        except md.PackageNotFoundError:
            out[p] = None
    return out


class TrainLog:
    """train_log.csv + WARN 줄. rsl_rl Logger.log 앞에서 ep_extras 를 읽는다 (원래 log 가 비우기 전)."""

    BASE_COLS = ["iteration", "time", "elapsed_s", "iter_time_s", "mean_reward", "mean_episode_length_s",
                 "success_rate", "fall_rate", "time_out_frac", "base_contact_frac", "error_vel_xy", "error_vel_yaw",
                 "terrain_level", "mean_noise_std", "gpu_mem_used_gb", "gpu_mem_total_gb", "fps"]

    def __init__(self, out_dir, step_dt, reward_terms):
        self.path = os.path.join(out_dir, "train_log.csv")
        self.warn_path = os.path.join(out_dir, "warnings.log")
        self.step_dt = step_dt
        self.cols = self.BASE_COLS + [f"rew_{t}" for t in reward_terms]
        self.reward_terms = reward_terms
        self.t0 = time.time()
        self.len_hist, self.std_hist = [], []
        self.warned = {}
        with open(self.path, "w", newline="", encoding="utf-8") as fh:
            csv.writer(fh).writerow(self.cols)

    def warn(self, key, msg, it, every=50):
        last = self.warned.get(key)
        if last is not None and it - last < every:
            return
        self.warned[key] = it
        line = f"WARN [{dt.datetime.now():%Y-%m-%d %H:%M:%S}] it={it} {key}: {msg}"
        print(line, flush=True)
        with open(self.warn_path, "a", encoding="utf-8") as fh:
            fh.write(line + "\n")

    @staticmethod
    def extras_mean(ep_extras, key):
        import torch
        vals = []
        for e in ep_extras:
            if key in e:
                v = e[key]
                vals.append(float(v.float().mean()) if isinstance(v, torch.Tensor) else float(v))
        return sum(vals) / len(vals) if vals else float("nan")

    def record(self, logger, it, collect_time, learn_time, action_std):
        import statistics

        import torch
        ex = logger.ep_extras
        m = lambda k: self.extras_mean(ex, k)  # noqa: E731
        rew = statistics.mean(logger.rewbuffer) if len(logger.rewbuffer) else float("nan")
        ep_len = statistics.mean(logger.lenbuffer) * self.step_dt if len(logger.lenbuffer) else float("nan")
        to, bc = m("Episode_Termination/time_out"), m("Episode_Termination/base_contact")
        done = to + bc
        succ = to / done if done > 0 else float("nan")
        std = float(action_std.mean())
        it_time = collect_time + learn_time
        if torch.cuda.is_available():
            free, total = torch.cuda.mem_get_info()
            used_gb, total_gb = (total - free) / 2**30, total / 2**30
        else:
            used_gb = total_gb = float("nan")
        n = logger.cfg["num_steps_per_env"] * logger.num_envs
        row = {"iteration": it, "time": f"{dt.datetime.now():%Y-%m-%d %H:%M:%S}",
               "elapsed_s": round(time.time() - self.t0, 1), "iter_time_s": round(it_time, 3),
               "mean_reward": rew, "mean_episode_length_s": ep_len, "success_rate": succ,
               "fall_rate": (bc / done if done > 0 else float("nan")), "time_out_frac": to, "base_contact_frac": bc,
               "error_vel_xy": m("Metrics/base_velocity/error_vel_xy"),
               "error_vel_yaw": m("Metrics/base_velocity/error_vel_yaw"),
               "terrain_level": m("Curriculum/terrain_levels"), "mean_noise_std": std,
               "gpu_mem_used_gb": used_gb, "gpu_mem_total_gb": total_gb, "fps": round(n / max(it_time, 1e-9))}
        for t in self.reward_terms:
            row[f"rew_{t}"] = m(f"Episode_Reward/{t}")
        with open(self.path, "a", newline="", encoding="utf-8") as fh:
            csv.writer(fh).writerow([(f"{row[c]:.6g}" if isinstance(row[c], float) else row[c]) for c in self.cols])
        # WARN
        if math.isnan(rew) and it > 30:
            self.warn("reward_nan", "평균 보상이 NaN (또는 끝난 에피소드 없음)", it)
        elif isinstance(rew, float) and (math.isinf(rew)):
            self.warn("reward_inf", f"평균 보상 {rew}", it)
        self.len_hist.append(ep_len)
        if len(self.len_hist) > 200:
            w = [v for v in self.len_hist[-200:] if not math.isnan(v)]
            if len(w) == 200 and max(w) - min(w) < 1e-6:
                self.warn("ep_len_flat", f"에피소드 길이가 200 iteration 동안 그대로 ({w[-1]:.3f} s)", it, every=200)
        self.std_hist.append(std)
        h = self.std_hist[-20:]
        if std > 1.0 and len(h) == 20 and h[-1] > h[0] and sum(b > a for a, b in zip(h, h[1:])) >= 14:
            self.warn("std_growing", f"행동 표준편차 {std:.3f} > 1.0 이고 20 iteration 동안 커지는 중 ({h[0]:.3f}→{std:.3f})", it)
        if total_gb == total_gb and used_gb / total_gb > 0.95:
            self.warn("gpu_mem", f"GPU 메모리 {used_gb:.1f}/{total_gb:.1f} GB (95 % 초과)", it)
        return row


def setup_report(env, out_dir):
    """관측 항목 · 순서, 보상 항목 · 가중치, 명령 · 이벤트 설정, 몇 env 의 실제 로봇 재질 값."""
    import warp as wp

    u = env.unwrapped
    om = u.observation_manager
    terms = list(om.active_terms["policy"])
    dims = [int(math.prod(d)) for d in om.group_obs_term_dim["policy"]]
    rm = u.reward_manager
    rewards = {n: float(rm.get_term_cfg(n).weight) for n in rm.active_terms}
    cmd = u.cfg.commands.base_velocity
    robot = u.scene["robot"]
    mat = wp.to_torch(robot.root_view.get_material_properties())       # (num_envs, shapes, 3) CPU
    n_env = mat.shape[0]
    pick = sorted({0, 1, 2, 3, n_env // 2, n_env - 1} & set(range(n_env)))
    env_mats = {}
    for i in pick:
        m = mat[i]
        same = bool((m == m[0]).all())
        env_mats[str(i)] = {"static": round(float(m[0, 0]), 4), "dynamic": round(float(m[0, 1]), 4),
                            "restitution": round(float(m[0, 2]), 4), "all_shapes_same": same, "shapes": int(m.shape[0])}
    st, dy = mat[:, 0, 0], mat[:, 0, 1]
    tm = u.cfg.scene.terrain.physics_material
    rep = {
        "obs_terms": [{"name": n, "dim": d} for n, d in zip(terms, dims)], "obs_total": sum(dims),
        "obs_matches_expected": [(n, d) for n, d in zip(terms, dims)] == OBS_EXPECTED,
        "action_dim": int(u.action_manager.total_action_dim),
        "action_scale": float(u.cfg.actions.joint_pos.scale), "sim_dt": u.cfg.sim.dt, "decimation": u.cfg.decimation,
        "physics": type(u.cfg.sim.physics).__name__,
        "actuator": type(robot.cfg.actuators["base_legs"]).__name__,
        "default_joint_pos": dict(zip(robot.joint_names, wp.to_torch(robot.data.default_joint_pos)[0].cpu().tolist())),
        "rewards": rewards,
        "commands": {"rel_standing_envs": cmd.rel_standing_envs, "rel_heading_envs": cmd.rel_heading_envs,
                     "heading_command": cmd.heading_command,
                     "ranges": {k: list(getattr(cmd.ranges, k)) for k in ("lin_vel_x", "lin_vel_y", "ang_vel_z")}},
        "terrain_material": {"static": tm.static_friction, "dynamic": tm.dynamic_friction,
                             "combine": tm.friction_combine_mode},
        "robot_material_envs": env_mats,
        "robot_static_friction_all_envs": {"min": float(st.min()), "max": float(st.max()), "mean": float(st.mean())},
        "robot_dynamic_le_static_all": bool((dy <= st + 1e-6).all()),
        "events": {k: {"func": str(getattr(v, "func", "")), "params": {pk: str(pv) for pk, pv in v.params.items()
                                                                        if pk != "asset_cfg"}}
                   for k, v in vars(u.cfg.events).items() if v is not None and hasattr(v, "params")},
    }
    try:
        def tt(x):
            return x if hasattr(x, "cpu") else wp.to_torch(x)
        base_id = robot.find_bodies("base")[0][0]
        bm = tt(robot.root_view.get_masses())[:, base_id].float().cpu()
        rep["base_mass"] = {"min": float(bm.min()), "max": float(bm.max()), "mean": float(bm.mean())}
        dm = getattr(robot.data, "default_mass", None)
        if dm is not None:
            add = bm - tt(dm)[:, base_id].float().cpu()
            rep["base_mass_added"] = {"min": float(add.min()), "max": float(add.max())}
    except Exception as exc:  # noqa: BLE001
        rep["base_mass_error"] = str(exc)
    with open(os.path.join(out_dir, "setup_report.json"), "w", encoding="utf-8") as fh:
        json.dump(rep, fh, indent=1, ensure_ascii=False)
    print("[ARES] 관측 " + ", ".join(f"{t['name']}({t['dim']})" for t in rep["obs_terms"]) +
          f" = {rep['obs_total']} (기대와 같음: {rep['obs_matches_expected']}), 행동 {rep['action_dim']}", flush=True)
    print(f"[ARES] 보상: {rewards}", flush=True)
    print(f"[ARES] 명령: {rep['commands']}", flush=True)
    print(f"[ARES] 지형 재질 {rep['terrain_material']}, 로봇 재질 (env 몇 개) {env_mats}", flush=True)
    print(f"[ARES] 로봇 정지 마찰 전체 {rep['robot_static_friction_all_envs']}, 운동 ≤ 정지 {rep['robot_dynamic_le_static_all']}",
          flush=True)
    print(f"[ARES] base 질량 {rep.get('base_mass')} 추가 {rep.get('base_mass_added', rep.get('base_mass_error'))}",
          flush=True)
    return rep


def main():
    argv = sys.argv[1:]
    run_root = os.path.expanduser(pop_opt(argv, "--run-root", "~/ares_train"))
    run_name = pop_opt(argv, "--run-name", "ares_v1")
    out_dir = pop_opt(argv, "--out-dir", "")
    lr_scale = float(pop_opt(argv, "--lr-scale", "1.0"))     # 재개할 때 학습률 배율 (NaN 뒤 재시작용)
    import ares_tasks  # noqa: F401  (gym 등록)
    from isaaclab_rl.entrypoints.backends import train_rsl_rl as B

    args_cli = B._parse_args(argv)
    from isaaclab_rl.entrypoints.backends import cli_args_rsl_rl as cli_args
    with B.scoped_torch_backend_flags(cuda_matmul_allow_tf32=True, cudnn_allow_tf32=True,
                                      cudnn_deterministic=False, cudnn_benchmark=False):
        return run(args_cli, cli_args, B, run_root, run_name, out_dir, lr_scale)


def run(args_cli, cli_args, B, run_root, run_name, out_dir, lr_scale=1.0):
    import torch
    from rsl_rl.runners import OnPolicyRunner

    from isaaclab.app import launch_simulation

    from isaaclab_rl.entrypoints.common import apply_env_overrides, create_isaaclab_env, dump_train_configs
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, handle_deprecated_rsl_rl_cfg

    from isaaclab_tasks.utils import resolve_task_config

    installed = B._check_rsl_rl_version()
    env_cfg, agent_cfg = resolve_task_config(args_cli.task, args_cli.agent)
    started = dt.datetime.now()
    out_dir = out_dir or os.path.join(run_root, f"{run_name}_{started:%Y%m%d_%H%M%S}")
    os.makedirs(out_dir, exist_ok=True)
    print(f"[ARES] 로그 폴더 {out_dir}", flush=True)
    with launch_simulation(env_cfg, args_cli):
        agent_cfg = cli_args.update_rsl_rl_cfg(agent_cfg, args_cli)
        apply_env_overrides(args_cli, env_cfg)
        if args_cli.max_iterations is not None:
            agent_cfg.max_iterations = args_cli.max_iterations
        agent_cfg = handle_deprecated_rsl_rl_cfg(agent_cfg, installed)
        if args_cli.device is not None:
            agent_cfg.device = args_cli.device
        env_cfg.seed = agent_cfg.seed
        env_cfg.log_dir = out_dir
        env = create_isaaclab_env(args_cli.task, env_cfg, args_cli, convert_marl_to_single_agent=False)
        report = setup_report(env, out_dir)
        env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
        runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=out_dir, device=agent_cfg.device)
        runner.add_git_repo_to_log(__file__)
        if args_cli.checkpoint:
            print(f"[ARES] 체크포인트에서 재개: {args_cli.checkpoint}", flush=True)
            runner.load(os.path.expanduser(args_cli.checkpoint))
        if lr_scale != 1.0:
            runner.alg.learning_rate *= lr_scale
            for g in runner.alg.optimizer.param_groups:
                g["lr"] = runner.alg.learning_rate
            print(f"[ARES] 학습률 × {lr_scale} → {runner.alg.learning_rate:.2e}", flush=True)
        dump_train_configs(out_dir, env_cfg, agent_cfg)

        from ares_tasks.ares_v1_env_cfg import CHANGES
        info = {"task": args_cli.task, "seed": agent_cfg.seed, "num_envs": env_cfg.scene.num_envs,
                "max_iterations": agent_cfg.max_iterations, "device": agent_cfg.device,
                "physics": report["physics"], "changes": CHANGES, "git": git_info(), "versions": versions(),
                "started": started.isoformat(timespec="seconds"), "resume_from": args_cli.checkpoint,
                "lr_scale": lr_scale,
                "obs_total": report["obs_total"], "action_dim": report["action_dim"],
                "agent": {k: v for k, v in agent_cfg.to_dict().items() if k in ("actor", "critic", "algorithm",
                                                                                   "num_steps_per_env", "save_interval",
                                                                                   "max_iterations", "seed")}}
        with open(os.path.join(out_dir, "run_info.json"), "w", encoding="utf-8") as fh:
            json.dump(info, fh, indent=1, ensure_ascii=False, default=str)

        tl = TrainLog(out_dir, env.unwrapped.step_dt, list(report["rewards"]))
        orig_log = runner.logger.log

        def log_hook(**kw):
            if runner.logger.writer is not None:
                tl.record(runner.logger, kw["it"], kw["collect_time"], kw["learn_time"], kw["action_std"])
            return orig_log(**kw)

        runner.logger.log = log_hook
        orig_save = runner.save

        def save_hook(path, infos=None):
            orig_save(path, infos)
            it = runner.current_learning_iteration
            exp = os.path.join(out_dir, "exported", f"model_{it}")
            runner.export_policy_to_jit(exp, "policy.pt")
            runner.export_policy_to_jit(os.path.join(out_dir, "exported"), "policy.pt")   # 마지막 것
            print(f"[ARES] 체크포인트 {os.path.basename(path)} → {exp}/policy.pt", flush=True)

        runner.save = save_hook
        t0 = time.time()
        code = 0
        try:
            runner.learn(num_learning_iterations=agent_cfg.max_iterations,
                         init_at_random_ep_len=agent_cfg.init_at_random_ep_len)
        except torch.OutOfMemoryError as exc:
            tl.warn("gpu_oom", f"CUDA 메모리 부족: {exc}", -1, every=0)
            code = OOM_EXIT
        except KeyboardInterrupt:
            print("[ARES] 중단 (Ctrl-C): 마지막 체크포인트 저장", flush=True)
            runner.save(os.path.join(out_dir, f"model_{runner.current_learning_iteration}.pt"))
            code = 130
        with open(os.path.join(out_dir, "run_info.json"), "r+", encoding="utf-8") as fh:
            info = json.load(fh)
            info.update({"finished": dt.datetime.now().isoformat(timespec="seconds"),
                         "train_time_s": round(time.time() - t0, 1), "exit_code": code,
                         "last_iteration": runner.current_learning_iteration})
            fh.seek(0)
            json.dump(info, fh, indent=1, ensure_ascii=False, default=str)
            fh.truncate()
        print(f"[ARES] 학습 끝 ({time.time() - t0:.0f} s, 종료 코드 {code})", flush=True)
        env.close()
    return code


if __name__ == "__main__":
    rc = main()
    sys.stdout.flush()
    os._exit(rc or 0)
