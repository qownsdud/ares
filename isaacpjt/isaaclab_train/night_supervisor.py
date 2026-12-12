"""밤새 자동 진행: ares_v1 학습 감시 → 재시작 규칙 → 평가 → 합격 판정 → NIGHT_LOG → push → (불합격이면) 추가 학습.

규칙 (사용자 지시, 2026-12-11 밤):
A. 감시 (5 분마다; 내부 확인은 60 s 마다)
   - 비정상 종료 → 마지막 체크포인트에서 재개
   - 메모리 부족 (종료 코드 99) → num_envs 2048 로 재개
   - 보상 · 손실 NaN → 직전 정상 체크포인트에서 학습률 × 0.5 로 재개
   - 10 분 동안 iteration 진행 없음 → 그 학습 프로세스만 (PID) 종료 후 재개
   - 종류별 최대 2 회
B. 학습 (단계) 하나가 끝날 때마다: 평가 (eval_policy.py, 이번 정책 vs HF) → 판정 → NIGHT_LOG → push
   합격 = 마지막 100 iteration 평균 성공률 ≥ 0.85 AND 넘어짐 ≤ 0.15 AND terrain level ≥ 2.5
          AND 평가 성공률 (마지막 정책, 전체 평균) ≥ HF
   불합격이고 06:30 전이면 마지막 체크포인트에서 1000 iteration 추가 학습 (최대 2 회, 보상 · 하이퍼파라미터 그대로)
C. 06:30 이후 새 학습 · 추가 학습 · 재개 시작 안 함. 07:30 에 학습이 돌고 있으면 멈추고 (체크포인트 저장) 평가 · push.
   08:00 까지 마지막 평가 · NIGHT_LOG · push.
E. push: 워크트리 ~/ares-v1-push (브랜치 feature/ares-v1-training) 에 코드 · 문서 · 결과 요약 복사 → 커밋 → push.
   .pt · 체크포인트 · 로그는 넣지 않는다.

상태: ~/ares_train/night_state.json (다시 켜도 이어서). 로그: ~/ares_train/night_supervisor.log
실행: setsid nohup systemd-inhibit --what=sleep:handle-lid-switch ... python3 night_supervisor.py &
점검: python3 night_supervisor.py --render-only   (NIGHT_LOG 만 다시 만듦)
"""

import csv
import datetime as dt
import glob
import hashlib
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time

HOME = os.path.expanduser("~")
ROOT = os.path.join(HOME, "ares_train")
NIGHT = os.path.join(ROOT, "NIGHT_LOG.md")
STATE = os.path.join(ROOT, "night_state.json")
SLOG = os.path.join(ROOT, "night_supervisor.log")
CURVES = "ares_v1_curves.png"
TODO = os.path.join(ROOT, "night_todo.md")
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
PUSH_WT = os.path.join(HOME, "ares-v1-push")
BRANCH = "feature/ares-v1-training"
BRANCH_URL = "https://github.com/qownsdud/ares/tree/feature/ares-v1-training"
PY = os.path.join(HOME, "il", "bin", "python")
SESSION = "ares_train"
HF_POLICY = os.path.join(HOME, "hf_policy", "policy.pt")
TERRAINS = ("flat", "rough", "lowfric")
EVENTS_MARK = "## 시간순 기록"
CHECK_S = 60
STALL_S = 600
MAX_RETRY = 2
ADD_ITERS = 1000
MAX_ADD = 2


def now():
    return dt.datetime.now()


def cutoff(h, m):
    """오늘 밤 기준 다음 날 h:m (지금이 그 날 새벽이면 오늘)."""
    n = now()
    t = n.replace(hour=h, minute=m, second=0, microsecond=0)
    if n.hour >= 12:
        t += dt.timedelta(days=1)
    return t


NEW_START_LIMIT = cutoff(6, 30)
STOP_TRAIN_AT = cutoff(7, 30)
FINAL_DEADLINE = cutoff(8, 0)


def slog(msg):
    line = f"[{now():%m-%d %H:%M:%S}] {msg}"
    print(line, flush=True)
    with open(SLOG, "a", encoding="utf-8") as fh:
        fh.write(line + "\n")


# ------------------------------------------------------------------ 상태
def load_state():
    if os.path.exists(STATE):
        with open(STATE, encoding="utf-8") as fh:
            return json.load(fh)
    return {"stages": [], "retries": [], "pushes": [], "problems": [], "done": False}


def save_state(st):
    tmp = STATE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(st, fh, indent=1, ensure_ascii=False)
    os.replace(tmp, STATE)


# ------------------------------------------------------------------ NIGHT_LOG
def read_events():
    if not os.path.exists(NIGHT):
        return ""
    with open(NIGHT, encoding="utf-8") as fh:
        text = fh.read()
    if EVENTS_MARK in text:
        return text.split(EVENTS_MARK, 1)[1].lstrip("\n")
    return text


def event(msg):
    """시간순 기록에 한 줄 (렌더 없이 바로 끝에 붙임: run_train.sh 도 끝에 붙인다)."""
    line = f"- {now():%m-%d %H:%M} [감독] {msg}\n"
    with open(NIGHT, "a", encoding="utf-8") as fh:
        fh.write(line)
    slog(msg)


def f(x):
    try:
        v = float(x)
        return v
    except (TypeError, ValueError):
        return float("nan")


def stage_rows(stage):
    """단계의 train_log.csv 를 iteration 기준으로 합침 (재개 폴더 뒤것이 우선)."""
    rows = {}
    for d in stage["dirs"]:
        p = os.path.join(d, "train_log.csv")
        if not os.path.exists(p):
            continue
        with open(p, encoding="utf-8") as fh:
            for r in csv.DictReader(fh):
                rows[int(r["iteration"])] = r
    return [rows[k] for k in sorted(rows)]


def all_rows(st):
    rows = {}
    for s in st["stages"]:
        for r in stage_rows(s):
            rows[int(r["iteration"])] = r
    return [rows[k] for k in sorted(rows)]


def train_metrics(stage):
    rows = stage_rows(stage)[-100:]
    if not rows:
        return {}
    mean = lambda k: sum(f(r[k]) for r in rows if not math.isnan(f(r[k]))) / max(  # noqa: E731
        1, sum(1 for r in rows if not math.isnan(f(r[k]))))
    return {"last_it": int(rows[-1]["iteration"]), "success": mean("success_rate"), "fall": mean("fall_rate"),
            "terrain": mean("terrain_level"), "reward": mean("mean_reward"),
            "ep_len": mean("mean_episode_length_s"), "n": len(rows)}


def eval_rows(d):
    p = os.path.join(d, "eval", "results.csv")
    if not os.path.exists(p):
        return []
    with open(p, encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def eval_metrics(d):
    rows = eval_rows(d)
    if not rows:
        return {}
    pols = list(dict.fromkeys(r["policy"] for r in rows))
    ares = [p for p in pols if p.startswith("ares")]
    out = {"policies": pols}
    for p in pols:
        v = [f(r["scenario_success_rate"]) for r in rows if r["policy"] == p]
        out[p] = sum(v) / len(v) if v else float("nan")
    out["final"] = ares[0] if ares else None
    out["hf"] = out.get("hf_go2_rough", float("nan"))
    out["ares"] = out.get(ares[0], float("nan")) if ares else float("nan")
    return out


def judge(stage):
    tm, em = stage.get("train", {}), stage.get("eval", {})
    checks = {
        "success>=0.85": tm.get("success", 0) >= 0.85,
        "fall<=0.15": tm.get("fall", 1) <= 0.15,
        "terrain>=2.5": tm.get("terrain", 0) >= 2.5,
        "eval>=HF": (not math.isnan(em.get("ares", float("nan"))) and em.get("ares", -1) >= em.get("hf", 2)),
    }
    return all(checks.values()), checks


def sha256(p):
    h = hashlib.sha256()
    with open(p, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def best_policy(st):
    """평가 평균 성공률이 가장 높은 ares 정책 (단계 · 정책 이름 · 파일)."""
    best = None
    for s in st["stages"]:
        d = s["dirs"][-1] if s["dirs"] else None
        em = s.get("eval") or {}
        for p in em.get("policies", []):
            if not p.startswith("ares"):
                continue
            it = int(p.rsplit("it", 1)[1])
            path = os.path.join(d, "exported", f"model_{it}", "policy.pt")
            if os.path.exists(path) and (best is None or em[p] > best["score"]):
                best = {"stage": s["name"], "policy": p, "score": em[p], "hf": em.get("hf"), "path": path}
    if best:
        best["sha256"] = sha256(best["path"])
    return best


def plot_curves(st, out_png):
    rows = all_rows(st)
    if not rows:
        return False
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception as exc:  # noqa: BLE001
        slog(f"그림 실패: {exc}")
        return False
    it = [int(r["iteration"]) for r in rows]
    g = lambda k: [f(r[k]) for r in rows]  # noqa: E731
    fig, ax = plt.subplots(2, 2, figsize=(12, 7))
    ax[0, 0].plot(it, g("mean_reward"))
    ax[0, 0].set_title("mean reward")
    ax[0, 1].plot(it, g("mean_episode_length_s"))
    ax[0, 1].set_title("episode length [s]")
    ax[1, 0].plot(it, g("success_rate"), label="success (time_out / done)")
    ax[1, 0].plot(it, g("fall_rate"), label="fall (base contact / done)")
    ax[1, 0].axhline(0.85, color="g", ls=":", lw=0.8)
    ax[1, 0].axhline(0.15, color="r", ls=":", lw=0.8)
    ax[1, 0].legend()
    ax[1, 0].set_title("success / fall")
    ax[1, 1].plot(it, g("terrain_level"))
    ax[1, 1].axhline(2.5, color="g", ls=":", lw=0.8)
    ax[1, 1].set_title("terrain level")
    for s in st["stages"][1:]:
        if s.get("start_it") is not None:
            for a in ax.flat:
                a.axvline(s["start_it"], color="k", ls="--", lw=0.6)
    for a in ax.flat:
        a.set_xlabel("iteration")
    fig.suptitle("ares_v1 training (dashed = additional training start)")
    fig.tight_layout()
    fig.savefig(out_png, dpi=90)
    plt.close(fig)
    return True


def status_line(st):
    if st.get("status_line"):
        return st["status_line"]
    return "준비 중"


def render(st):
    events = read_events()
    L = ["# ares_v1 NIGHT_LOG (2026-12-11 밤 ~ 12-12 아침)", ""]
    L.append(f"**현재 상태:** {status_line(st)} (갱신 {now():%m-%d %H:%M})  ")
    bp = best_policy(st)
    if bp:
        L.append(f"**지금까지 가장 좋은 정책:** {bp['stage']} `{bp['policy']}` (평가 성공률 평균 {bp['score']:.2f}, "
                 f"HF {bp['hf']:.2f})  ")
    else:
        L.append("**지금까지 가장 좋은 정책:** 아직 평가 없음  ")
    L.append(f"**브랜치:** {BRANCH_URL}")
    L.append("")
    L.append("## 단계별 결과\n")
    L.append("| 단계 | 종료 시각 | iteration | 성공률 / 넘어짐 / terrain (마지막 100 평균) | 평가 성공률 ares vs HF | 합격 |")
    L.append("|---|---|---|---|---|---|")
    for s in st["stages"]:
        tm, em = s.get("train") or {}, s.get("eval") or {}
        tr = (f"{tm['success']:.2f} / {tm['fall']:.2f} / {tm['terrain']:.2f}" if tm else "-")
        ev = (f"{em['ares']:.2f} vs {em['hf']:.2f}" if em.get("policies") else "-")
        ok = {True: "합격", False: "불합격", None: "-"}[s.get("passed")]
        if s.get("passed") is False and s.get("checks"):
            ok += " (" + ", ".join(k for k, v in s["checks"].items() if not v) + " 미달)"
        L.append(f"| {s['name']} | {s.get('ended', '진행 중')} | {tm.get('last_it', '-')} | {tr} | {ev} | {ok} |")
    L.append("")
    # HF 대비 평가 (가장 최근 평가 단계)
    ev_stage = next((s for s in reversed(st["stages"]) if (s.get("eval") or {}).get("policies")), None)
    if ev_stage:
        d = ev_stage["dirs"][-1]
        rows = eval_rows(d)
        final = ev_stage["eval"]["final"]
        L.append(f"## HF 정책 대비 평가 ({ev_stage['name']}, `{final}` vs `hf_go2_rough`, 64 대)\n")
        L.append("지형: flat = 평지 마찰 0.8, rough = 거친 지형 중간 난이도 마찰 0.8, lowfric = 평지 마찰 0.4. "
                 "성공 = 안 넘어짐 AND 직선 오차 < 0.25 m/s AND 회전 오차 < 0.3 rad/s.\n")
        L.append("| 지형 (마찰) | 시나리오 | 성공률 ares / HF | 안 넘어짐 ares / HF | 직선 오차 ares / HF | 회전 오차 ares / HF | "
                 "S1 밀림 m ares / HF | 몸 높이 ares / HF |")
        L.append("|---|---|---|---|---|---|---|---|")
        idx = {(r["terrain"], r["policy"], r["scenario"]): r for r in rows}
        for t in TERRAINS:
            for sc in ("S1", "S2", "S3", "S4", "S5"):
                a, h = idx.get((t, final, sc)), idx.get((t, "hf_go2_rough", sc))
                if not a or not h:
                    continue
                pair = lambda k, fmt="{:.2f}": f"{fmt.format(f(a[k]))} / {fmt.format(f(h[k]))}"  # noqa: E731
                L.append(f"| {t} | {sc} {a['scenario_name']} | {pair('scenario_success_rate')} | {pair('not_fallen_rate')} | "
                         f"{pair('lin_vel_err', '{:.3f}')} | {pair('yaw_rate_err', '{:.3f}')} | "
                         f"{pair('drift_m', '{:.3f}') if sc == 'S1' else '-'} | {pair('body_height_m', '{:.3f}')} |")
        L.append("")
    L.append("## 가장 좋은 정책 파일\n")
    if bp:
        L.append(f"- 경로: `{bp['path']}`")
        L.append(f"- sha256: `{bp['sha256']}`")
        L.append(f"- 단계 {bp['stage']}, 평가 성공률 평균 {bp['score']:.2f} (HF {bp['hf']:.2f})")
    else:
        L.append("- 아직 없음")
    L.append(f"- 비교용 HF 정책: `{HF_POLICY}` (sha256 3ddb62bd…)")
    L.append("")
    L.append("## 재시도 내역\n")
    L.append("| 시각 | 이유 | 조치 | 결과 |\n|---|---|---|---|")
    for r in st["retries"]:
        L.append(f"| {r['time']} | {r['reason']} | {r['action']} | {r.get('result', '')} |")
    if not st["retries"]:
        L.append("| - | 없음 | - | - |")
    L.append("")
    L.append("## 학습 곡선\n")
    L.append(f"![ares_v1 학습 곡선]({CURVES})\n")
    L.append("## 발생한 문제와 내일 확인할 것\n")
    for p in st["problems"]:
        L.append(f"- {p}")
    if os.path.exists(TODO):
        with open(TODO, encoding="utf-8") as fh:
            L.append(fh.read().strip())
    L.append("")
    L.append(EVENTS_MARK)
    L.append("")
    text = "\n".join(L) + "\n" + events
    tmp = NIGHT + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        fh.write(text)
    os.replace(tmp, NIGHT)
    plot_curves(st, os.path.join(ROOT, CURVES))


# ------------------------------------------------------------------ 프로세스
def train_pid(d):
    out = subprocess.run(["pgrep", "-f", f"^{PY} .*train_ares.py --out-dir {d}( |$)"], capture_output=True, text=True)
    pids = [int(x) for x in out.stdout.split()]
    return pids[0] if pids else None


def other_isaac():
    out = subprocess.run(["pgrep", "-af", f"^{HOME}/isaacsim/kit/python/bin/python3|^{PY}"],
                         capture_output=True, text=True).stdout.strip()
    return out


def kill_session():
    subprocess.run(["tmux", "kill-session", "-t", SESSION], capture_output=True)


def last_ckpt(d, before=None):
    best = None
    for p in glob.glob(os.path.join(d, "model_*.pt")):
        m = re.search(r"model_(\d+)\.pt$", p)
        if m:
            it = int(m.group(1))
            if before is not None and it >= before:
                continue
            if best is None or it > best[0]:
                best = (it, p)
    return best


def stage_ckpt(stage, before=None):
    for d in reversed(stage["dirs"]):
        c = last_ckpt(d, before)
        if c:
            return c
    return None


def start_train(stage, ckpt, num_envs, lr_scale=1.0):
    """tmux 세션에서 train_ares.py (평가 없이). ckpt=(it, path) 이면 재개."""
    d = os.path.join(ROOT, f"ares_v1_{now():%Y%m%d_%H%M%S}")
    os.makedirs(d, exist_ok=True)
    remaining = stage["target_end"] - (ckpt[0] if ckpt else 0)
    cmd = [PY, os.path.join(HERE, "train_ares.py"), "--out-dir", d, "--task", "ARES-Velocity-Rough-Go2-v1",
           "--num_envs", str(num_envs), "--seed", "42", "--max_iterations", str(remaining)]
    if ckpt:
        cmd += ["--checkpoint", ckpt[1]]
    if lr_scale != 1.0:
        cmd += ["--lr-scale", str(lr_scale)]
    cmd += ["physics=isaacsim_physx"]
    shell = ("cd " + ROOT + " && export OMNI_KIT_ACCEPT_EULA=YES && unset PYTHONPATH && "
             + " ".join(cmd) + f" 2>&1 | tee {d}/train.log; echo '[감독] 학습 프로세스 끝'; sleep 86400")
    kill_session()
    subprocess.run(["tmux", "new-session", "-d", "-s", SESSION, shell], check=True)
    stage["dirs"].append(d)
    stage["num_envs"] = num_envs
    stage["running"] = True
    stage["last_progress"] = time.time()
    stage["last_it_seen"] = -1
    event(f"{stage['name']} 학습 시작: {d} (num_envs {num_envs}, iteration {remaining} 개"
          + (f", 재개 {os.path.basename(ckpt[1])}" if ckpt else "") + (f", 학습률 × {lr_scale}" if lr_scale != 1.0 else "")
          + f", 목표 마지막 iteration {stage['target_end'] - 1})")
    return d


def run_eval(d):
    event(f"평가 시작 {d}")
    env = dict(os.environ)
    env.pop("PYTHONPATH", None)
    env["OMNI_KIT_ACCEPT_EULA"] = "YES"
    for t in TERRAINS:
        with open(os.path.join(d, f"eval_{t}.log"), "w", encoding="utf-8") as fh:
            try:
                rc = subprocess.run([PY, os.path.join(HERE, "eval_policy.py"), "--run-dir", d, "--terrain", t],
                                    stdout=fh, stderr=subprocess.STDOUT, env=env, timeout=1800).returncode
            except subprocess.TimeoutExpired:
                rc = "timeout"
        event(f"평가 {t} 종료 코드 {rc}")
    subprocess.run([PY, os.path.join(HERE, "eval_policy.py"), "--run-dir", d, "--summarize"],
                   stdout=open(os.path.join(d, "eval_summary.log"), "w"), stderr=subprocess.STDOUT, env=env)
    event(f"평가 끝: {d}/eval/summary.md")


def classify_exit(d):
    """학습 프로세스가 끝난 뒤: ok / oom / nan / crash."""
    info = {}
    p = os.path.join(d, "run_info.json")
    if os.path.exists(p):
        try:
            with open(p, encoding="utf-8") as fh:
                info = json.load(fh)
        except json.JSONDecodeError:
            pass
    log = ""
    lp = os.path.join(d, "train.log")
    if os.path.exists(lp):
        with open(lp, encoding="utf-8", errors="replace") as fh:
            log = fh.read()[-200000:]
    if info.get("exit_code") == 99 or "OutOfMemoryError" in log or "CUDA out of memory" in log:
        return "oom", info
    if re.search(r"(?i)\bnan\b.*(detected|value)|NaN values", log) and info.get("exit_code") != 0:
        return "nan", info
    if info.get("exit_code") == 0 and "finished" in info:
        return "ok", info
    return "crash", info


def nan_in_rows(d):
    p = os.path.join(d, "train_log.csv")
    if not os.path.exists(p):
        return None
    with open(p, encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    for r in rows[30:]:
        if math.isnan(f(r["mean_reward"])) or math.isinf(f(r["mean_reward"])):
            return int(r["iteration"])
    return None


def nan_in_loss(d):
    lp = os.path.join(d, "train.log")
    if not os.path.exists(lp):
        return False
    with open(lp, encoding="utf-8", errors="replace") as fh:
        tail = fh.read()[-20000:]
    return bool(re.search(r"Mean (value|surrogate) loss:\s+nan", tail))


# ------------------------------------------------------------------ push
def push(st, stage_name, passed):
    if os.path.exists(os.path.join(PUSH_WT, ".git")) is False:
        st["problems"].append(f"push 워크트리 {PUSH_WT} 없음 → push 못함")
        return False
    src = os.path.join(REPO, "isaacpjt", "isaaclab_train")
    dst = os.path.join(PUSH_WT, "isaacpjt", "isaaclab_train")
    os.makedirs(os.path.join(dst, "ares_tasks"), exist_ok=True)
    for rel in ("README_train.md", "train_ares.py", "eval_policy.py", "run_train.sh", "night_supervisor.py",
                "ares_tasks/__init__.py", "ares_tasks/agents.py", "ares_tasks/events.py", "ares_tasks/ares_v1_env_cfg.py"):
        shutil.copy2(os.path.join(src, rel), os.path.join(dst, rel))
    docs = os.path.join(PUSH_WT, "docs", "training")
    os.makedirs(docs, exist_ok=True)
    render(st)
    shutil.copy2(NIGHT, os.path.join(docs, "ares_v1_NIGHT_LOG.md"))
    if os.path.exists(os.path.join(ROOT, CURVES)):
        shutil.copy2(os.path.join(ROOT, CURVES), os.path.join(docs, CURVES))
    for s in st["stages"]:
        if not s["dirs"]:
            continue
        d = s["dirs"][-1]
        sd = os.path.join(docs, s["key"])
        os.makedirs(sd, exist_ok=True)
        for name in ("summary.md", "results.csv", "learning_curves.png", "policy_compare.png"):
            p = os.path.join(d, "eval", name)
            if os.path.exists(p):
                shutil.copy2(p, os.path.join(sd, name))
        for name in ("run_info.json", "setup_report.json"):
            p = os.path.join(d, name)
            if os.path.exists(p):
                shutil.copy2(p, os.path.join(sd, name))
    g = lambda *a: subprocess.run(["git", "-C", PUSH_WT, *a], capture_output=True, text=True)  # noqa: E731
    # 커밋 대상 확인: git status + 크기. .pt/.pth/.onnx, 체크포인트, tensorboard, 1 MB 넘는 파일은 제외
    status = g("status", "--porcelain", "--untracked-files=all", "--", "isaacpjt/isaaclab_train", "docs/training").stdout
    take, skipped = [], []
    for line in status.splitlines():
        path = line[3:].strip()
        full = os.path.join(PUSH_WT, path)
        if not os.path.isfile(full):
            continue
        size = os.path.getsize(full)
        if (path.endswith((".pt", ".pth", ".onnx")) or "tfevents" in path or re.search(r"(^|/)model_\d+", path)
                or "__pycache__" in path or size > 1_000_000):
            skipped.append(f"{path} ({size} B)")
        else:
            take.append(path)
    if skipped:
        event(f"커밋에서 뺀 파일: {skipped}")
    if take:
        g("add", "--", *take)
    if g("diff", "--cached", "--name-only").stdout.strip():
        stage = next((s for s in st["stages"] if s["name"] == stage_name), {})
        succ = (stage.get("train") or {}).get("success", float("nan"))
        verdict = "합격" if passed else "불합격" if passed is False else "중간"
        msg = (f"ares_v1: {stage_name} 결과 ({verdict}, 성공률 {succ:.2f})\n\n"
               f"NIGHT_LOG, 평가 요약 (summary.md, results.csv), 학습 곡선. 정책 파일 (.pt) 은 커밋 안 함.\n\n"
               "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>")
        r = g("commit", "-q", "-m", msg)
        if r.returncode != 0:
            event(f"커밋 실패: {r.stderr.strip()[:200]}")
            return False
    if g("rev-parse", "--abbrev-ref", "HEAD").stdout.strip() != BRANCH:
        event(f"push 중단: 워크트리 브랜치가 {BRANCH} 가 아님")
        return False
    for attempt in (1, 2):                                 # 실패하면 1 회 재시도 (force 없음)
        r = g("push", "origin", f"{BRANCH}:{BRANCH}")
        if r.returncode == 0:
            break
        event(f"push 실패 ({attempt}/2): {r.stderr.strip()[:200]}")
        time.sleep(30)
    sha = g("rev-parse", "--short", "HEAD").stdout.strip()
    if r.returncode != 0:
        st["problems"].append(f"{now():%H:%M} push 실패 ({stage_name}, 2 회): {r.stderr.strip()[:200]} → 다음 단계에서 다시 시도")
        return False
    st["pushes"].append({"time": f"{now():%m-%d %H:%M}", "stage": stage_name, "commit": sha})
    event(f"push 완료 {sha} → {BRANCH}")
    return True


# ------------------------------------------------------------------ 메인 루프
def new_stage(st, kind):
    n_add = sum(1 for s in st["stages"] if s["kind"] == "add")
    if kind == "initial":
        name, key = "1차 학습", "stage1_initial"
    else:
        name, key = f"추가 학습 {n_add + 1}회차", f"stage{n_add + 2}_add{n_add + 1}"
    s = {"name": name, "key": key, "kind": kind, "dirs": [], "running": False, "passed": None,
         "retry_counts": {}, "num_envs": 4096}
    st["stages"].append(s)
    return s


def retry(st, stage, reason, kind_key, action_fn, action_desc):
    c = stage["retry_counts"].get(kind_key, 0)
    entry = {"time": f"{now():%m-%d %H:%M}", "reason": reason, "action": action_desc}
    if c >= MAX_RETRY:
        entry["result"] = f"재시도 한도 ({MAX_RETRY} 회) 초과 → 이 단계 종료"
        st["retries"].append(entry)
        st["problems"].append(f"{stage['name']}: {reason} 재시도 한도 초과")
        return False
    if now() >= NEW_START_LIMIT:
        entry["result"] = "06:30 이후라 재시작 안 함 → 이 단계 종료"
        st["retries"].append(entry)
        return False
    stage["retry_counts"][kind_key] = c + 1
    d = action_fn()
    entry["result"] = f"재시작 {os.path.basename(d)} ({kind_key} {c + 1}/{MAX_RETRY})"
    st["retries"].append(entry)
    return True


def finish_stage(st, stage, reason=""):
    stage["running"] = False
    stage["ended"] = f"{now():%m-%d %H:%M}"
    kill_session()
    d = stage["dirs"][-1]
    if not os.path.exists(os.path.join(d, "eval", "results.csv")):
        run_eval(d)
    stage["train"] = train_metrics(stage)
    stage["eval"] = eval_metrics(d)
    passed, checks = judge(stage)
    stage["passed"], stage["checks"] = passed, checks
    tm, em = stage["train"], stage["eval"]
    event(f"{stage['name']} 판정: {'합격' if passed else '불합격'} {checks} (성공률 {tm.get('success', float('nan')):.3f}, "
          f"넘어짐 {tm.get('fall', float('nan')):.3f}, terrain {tm.get('terrain', float('nan')):.2f}, 평가 ares "
          f"{em.get('ares', float('nan')):.3f} vs HF {em.get('hf', float('nan')):.3f}){' / ' + reason if reason else ''}")
    n_add = sum(1 for s in st["stages"] if s["kind"] == "add")
    if passed:
        st["status_line"] = f"{stage['name']} 완료 · 합격 → 종료"
        st["done"] = True
    elif now() >= NEW_START_LIMIT:
        st["status_line"] = f"{stage['name']} 완료 · 불합격, 06:30 이 지나 추가 학습 안 함 → 종료"
        st["done"] = True
    elif n_add >= MAX_ADD:
        st["status_line"] = f"{stage['name']} 완료 · 불합격, 추가 학습 {MAX_ADD} 회를 다 써서 종료"
        st["done"] = True
    else:
        st["status_line"] = f"{stage['name']} 완료 · 불합격, 추가 학습 {n_add + 1}회차 진행 중"
    save_state(st)
    render(st)
    push(st, stage["name"], passed)
    save_state(st)
    render(st)
    if not st["done"]:
        ckpt = stage_ckpt(stage)
        ns = new_stage(st, "add")
        ns["start_it"] = ckpt[0]
        ns["target_end"] = ckpt[0] + ADD_ITERS + 1      # model_X 에서 X..X+1000 (1000 iteration 더)
        ns["num_envs"] = stage.get("num_envs", 4096)
        event(f"불합격이라 {ns['name']} 시작 결정 (06:30 전, 추가 학습 {n_add + 1}/{MAX_ADD}, 보상 · 하이퍼파라미터 그대로, "
              f"{os.path.basename(ckpt[1])} 에서)")
        start_train(ns, ckpt, ns["num_envs"])
        save_state(st)
        render(st)


def adopt_initial(st):
    """이미 run_train.sh 로 돌고 있는 1차 학습을 단계로 등록."""
    s = new_stage(st, "initial")
    dirs = sorted(d for d in glob.glob(os.path.join(ROOT, "ares_v1_2*")) if os.path.isdir(d) and not d.endswith("_oom"))
    s["dirs"] = [dirs[-1]]
    s["target_end"] = 1500
    s["start_it"] = 0
    s["running"] = True
    s["external"] = True          # run_train.sh 가 학습 → 평가까지 함
    s["last_progress"] = time.time()
    s["last_it_seen"] = -1
    st["status_line"] = "1차 학습 진행 중"
    event(f"감독 시작: 1차 학습 {s['dirs'][0]} 감시 (run_train.sh 가 학습 · 평가)")
    return s


def last_iteration(d):
    p = os.path.join(d, "train_log.csv")
    if not os.path.exists(p):
        return -1
    with open(p, "rb") as fh:
        fh.seek(0, 2)
        size = fh.tell()
        fh.seek(max(0, size - 4096))
        tail = fh.read().decode("utf-8", errors="replace").strip().splitlines()
    for line in reversed(tail):
        head = line.split(",", 1)[0]
        if head.isdigit():
            return int(head)
    return -1


def run_train_status(d):
    """run_train.sh 가 NIGHT_LOG 에 남긴 줄로 1차 학습 상태."""
    ev = read_events()
    if f"평가 끝: {d}" in ev:
        return "evaluated"
    if "평가는 건너뜀" in ev and d in ev:
        return "failed"
    return "running"


def tick(st):
    stage = next((s for s in st["stages"] if s["running"]), None)
    if stage is None:
        return
    d = stage["dirs"][-1]
    it = last_iteration(d)
    if it != stage.get("last_it_seen"):
        stage["last_it_seen"] = it
        stage["last_progress"] = time.time()
    pid = train_pid(d)

    # 07:30: 학습을 멈추고 평가 · push
    if pid and now() >= STOP_TRAIN_AT:
        event(f"07:30 이 지나 학습을 멈춤 (PID {pid}, Ctrl-C → 체크포인트 저장)")
        subprocess.run(["tmux", "send-keys", "-t", SESSION, "C-c"], capture_output=True)
        for _ in range(120):
            if not train_pid(d):
                break
            time.sleep(1)
        if train_pid(d):
            os.kill(train_pid(d), signal.SIGKILL)
        st["problems"].append("07:30 시간 제한으로 마지막 학습을 중간에 멈춤 (마지막 체크포인트로 평가)")
        stage["external"] = False
        finish_stage(st, stage, "시간 제한으로 중단")
        return

    if pid:
        if nan_in_loss(d) or (nan_in_rows(d) is not None):
            bad_it = nan_in_rows(d) or it
            event(f"NaN 발견 (iteration {bad_it}) → PID {pid} 종료")
            os.kill(pid, signal.SIGTERM)
            time.sleep(20)
            if train_pid(d):
                os.kill(pid, signal.SIGKILL)
            handle_failure(st, stage, "nan", bad_it)
            return
        idle = time.time() - stage["last_progress"]
        if idle > STALL_S and it >= 0:
            event(f"{idle / 60:.0f} 분 동안 iteration 진행 없음 (마지막 {it}) → 학습 프로세스 PID {pid} 만 종료")
            os.kill(pid, signal.SIGTERM)
            time.sleep(30)
            if train_pid(d):
                os.kill(pid, signal.SIGKILL)
            handle_failure(st, stage, "stall", it)
        elif idle > STALL_S and it < 0 and idle > 2 * STALL_S:
            event(f"시작 후 {idle / 60:.0f} 분 동안 첫 iteration 없음 → PID {pid} 종료")
            os.kill(pid, signal.SIGKILL)
            handle_failure(st, stage, "stall", it)
        return

    # 프로세스 없음
    if stage.get("external"):
        s = run_train_status(d)
        if s == "evaluated":
            finish_stage(st, stage)
            return
        kind, info = classify_exit(d)
        if kind == "ok":
            # 학습은 끝났고 run_train.sh 가 평가 중일 수 있음: 평가 프로세스가 있으면 기다림
            if other_isaac():
                return
            if time.time() - stage["last_progress"] < 120:
                return
            finish_stage(st, stage)
            return
        # 이상 종료: run_train.sh 의 OOM 재시작이 있었는지 확인
        newer = sorted(x for x in glob.glob(os.path.join(ROOT, "ares_v1_2*")) if os.path.isdir(x) and x > d
                       and not x.endswith("_oom"))
        if newer and train_pid(newer[-1]):
            stage["dirs"].append(newer[-1])
            event(f"run_train.sh 가 새 폴더로 다시 시작함: {newer[-1]}")
            return
        if other_isaac():
            return
        stage["external"] = False
        handle_failure(st, stage, kind, it)
        return
    kind, info = classify_exit(d)
    if kind == "ok":
        finish_stage(st, stage)
    else:
        if time.time() - stage["last_progress"] < 30:
            return
        handle_failure(st, stage, kind, it)


def handle_failure(st, stage, kind, it):
    kill_session()
    d = stage["dirs"][-1]
    desc = {"oom": "GPU 메모리 부족", "nan": "보상 · 손실 NaN", "stall": "10 분 동안 진행 없음",
            "crash": "비정상 종료"}[kind]
    if kind == "nan":
        ck = stage_ckpt(stage, before=it)
        ok = retry(st, stage, f"{desc} (iteration {it})", "nan",
                   lambda: start_train(stage, ck, stage.get("num_envs", 4096), lr_scale=0.5),
                   f"직전 정상 체크포인트 {os.path.basename(ck[1]) if ck else '없음 (처음부터)'} 에서 학습률 × 0.5 로 재개")
    elif kind == "oom":
        ck = stage_ckpt(stage)
        ok = retry(st, stage, desc, "oom", lambda: start_train(stage, ck, 2048),
                   f"num_envs 2048 로 {os.path.basename(ck[1]) if ck else '처음'} 에서 재개")
    else:
        ck = stage_ckpt(stage)
        ok = retry(st, stage, f"{desc} (마지막 iteration {it}, {os.path.basename(d)})", kind,
                   lambda: start_train(stage, ck, stage.get("num_envs", 4096)),
                   f"마지막 체크포인트 {os.path.basename(ck[1]) if ck else '없음 (처음부터)'} 에서 재개")
    if not ok:
        event(f"{stage['name']}: {desc} 재시작 안 함 → 있는 체크포인트로 평가")
        if stage_ckpt(stage):
            finish_stage(st, stage, f"{desc} 후 재시작 불가")
        else:
            stage["running"] = False
            st["status_line"] = f"{stage['name']} 실패 (체크포인트 없음) → 종료"
            st["done"] = True
    save_state(st)
    render(st)


def main():
    if "--render-only" in sys.argv:
        render(load_state())
        return 0
    st = load_state()
    if not st["stages"]:
        adopt_initial(st)
        save_state(st)
        render(st)
    last_render = 0.0
    while not st.get("done"):
        try:
            tick(st)
        except Exception as exc:  # noqa: BLE001  (감독은 죽지 않게)
            import traceback
            slog(f"tick 오류: {exc}\n{traceback.format_exc()}")
        save_state(st)
        if time.time() - last_render > 300:            # 5 분마다 NIGHT_LOG 갱신 (감시 주기)
            try:
                for s in st["stages"]:
                    if s["running"]:
                        s["train"] = train_metrics(s)
                render(st)
            except Exception as exc:  # noqa: BLE001
                slog(f"render 오류: {exc}")
            last_render = time.time()
        if now() >= FINAL_DEADLINE:
            event("08:00 도달: 감독 종료")
            break
        time.sleep(CHECK_S)
    render(st)
    slog("감독 끝")
    return 0


if __name__ == "__main__":
    sys.exit(main())
