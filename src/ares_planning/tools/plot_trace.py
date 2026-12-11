"""지도 위에 Isaac Go2 가 실제로 지나간 길을 겹쳐 그린다 (지도 ↔ Isaac 좌표 정렬 확인용).

  python3 src/ares_planning/tools/plot_trace.py ~/ares_maps/hospital_fire_disaster.yaml \\
      ~/ares_logs/bridge_trace_20261211_130000.csv [--plan plan.yaml] [--out trace.png]

- trace CSV: isaacpjt/scripts/run_go2_ros_bridge.py 가 쓰는 t, x, y, yaw, vx_cmd, wz_cmd
- --plan (선택): `ros2 topic echo --once /robot1/plan > plan.yaml` 로 저장한 YAML, 또는 x,y 열이 있는 CSV
- 지나간 길의 점이 원래 지도의 벽 / 미지 칸 위에 있으면 빨간 점으로 표시하고 개수를 출력한다.
  Go2 몸 중심이 벽 안에 있을 수는 없으므로, 많으면 지도와 Isaac 좌표가 어긋난 것이다.
- 넘어져서 시작 위치로 돌아간 순간(1 m 넘게 순간이동)은 선을 끊는다.
"""
import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from ares_planning.grid_map import FREE, OCCUPIED, UNKNOWN, GridMap  # noqa: E402

FONT_CANDIDATES = ("NanumGothic", "Noto Sans CJK JP", "Noto Sans CJK KR")
JUMP_M = 1.0


def read_trace(path):
    cols = {"t": [], "x": [], "y": [], "yaw": [], "vx_cmd": [], "wz_cmd": []}
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            for k in cols:
                cols[k].append(float(row[k]))
    return {k: np.asarray(v, dtype=float) for k, v in cols.items()}


def read_plan(path):
    """ros2 topic echo 의 Path YAML (여러 문서 중 첫 번째) 또는 x,y CSV → (N, 2)."""
    if path.endswith((".yaml", ".yml")):
        import yaml
        with open(path, encoding="utf-8") as f:
            for doc in yaml.safe_load_all(f):
                if doc and "poses" in doc:
                    return np.asarray([[p["pose"]["position"]["x"], p["pose"]["position"]["y"]]
                                       for p in doc["poses"]], dtype=float).reshape(-1, 2)
        raise ValueError(f"{path}: nav_msgs/Path (poses) 를 찾지 못했습니다. /robot1/plan 은 다시 보내지 않으므로 "
                         f"목표를 보내기 *전에* `ros2 topic echo --once /robot1/plan > plan.yaml` 을 띄워 두세요")
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return np.asarray([[float(r["x"]), float(r["y"])] for r in rows], dtype=float).reshape(-1, 2)


def cell_states(grid, xs, ys):
    """각 점의 원래 지도 상태: FREE / OCCUPIED / UNKNOWN, 지도 밖은 2."""
    out = np.empty(len(xs), dtype=np.int8)
    for i, (x, y) in enumerate(zip(xs, ys)):
        r, c = grid.world_to_cell(float(x), float(y))
        out[i] = grid.cells[r, c] if grid.in_bounds(r, c) else 2
    return out


def segments(xs, ys, jump=JUMP_M):
    """순간이동(넘어짐 reset) 에서 끊은 [(xs, ys), ...]."""
    if len(xs) == 0:
        return []
    d = np.hypot(np.diff(xs), np.diff(ys))
    cuts = np.flatnonzero(d > jump) + 1
    return [(a, b) for a, b in zip(np.split(xs, cuts), np.split(ys, cuts))]


def summarize(grid, tr):
    st = cell_states(grid, tr["x"], tr["y"])
    n = len(st)
    segs = segments(tr["x"], tr["y"])
    dist = sum(float(np.hypot(np.diff(a), np.diff(b)).sum()) for a, b in segs)
    return {
        "points": n,
        "duration_s": float(tr["t"][-1] - tr["t"][0]) if n else 0.0,
        "distance_m": dist,
        "resets": max(0, len(segs) - 1),
        "in_wall": int((st == OCCUPIED).sum()),
        "in_unknown": int((st == UNKNOWN).sum()),
        "outside": int((st == 2).sum()),
        "states": st,
    }


def pick_font(plt):
    import matplotlib.font_manager as fm
    names = {f.name for f in fm.fontManager.ttflist}
    for f in FONT_CANDIDATES:
        if f in names:
            plt.rcParams["font.family"] = f
            plt.rcParams["axes.unicode_minus"] = False
            return f
    return None


def plot(grid, tr, summ, out, plan=None, margin=3.0, title=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    font = pick_font(plt)
    img = np.full(grid.cells.shape, 0.55)            # 미지: 회색
    img[grid.cells == FREE] = 1.0
    img[grid.cells == OCCUPIED] = 0.0
    xmin, ymin, xmax, ymax = grid.world_bounds()

    pts_x = list(tr["x"]) + ([] if plan is None else list(plan[:, 0]))
    pts_y = list(tr["y"]) + ([] if plan is None else list(plan[:, 1]))
    fig, ax = plt.subplots(figsize=(13, 8))
    ax.imshow(img, cmap="gray", vmin=0, vmax=1, extent=(xmin, xmax, ymin, ymax),
              origin="upper", interpolation="nearest")
    if plan is not None and len(plan):
        ax.plot(plan[:, 0], plan[:, 1], "--", color="#3e6fa8", lw=1.5, label="계획 경로 (plan)")
    for i, (sx, sy) in enumerate(segments(tr["x"], tr["y"])):
        ax.plot(sx, sy, color="#c8371e", lw=1.8, label="Isaac Go2 지나간 길" if i == 0 else None)
    if summ["points"]:
        ax.plot(tr["x"][0], tr["y"][0], "s", color="#2f7f67", ms=9, label="시작")
        ax.plot(tr["x"][-1], tr["y"][-1], "*", color="#b07d1e", ms=15, label="끝")
        bad = summ["states"] != FREE
        if bad.any():
            ax.plot(tr["x"][bad], tr["y"][bad], "o", color="red", ms=4, mfc="none",
                    label=f"벽·미지·지도 밖 위의 점 {int(bad.sum())}개")
    if pts_x:
        ax.set_xlim(max(xmin, min(pts_x) - margin), min(xmax, max(pts_x) + margin))
        ax.set_ylim(max(ymin, min(pts_y) - margin), min(ymax, max(pts_y) + margin))
    ax.set_aspect("equal")
    ax.set_xlabel("x [m] (map = Isaac world)")
    ax.set_ylabel("y [m]")
    ax.grid(alpha=0.3)
    ax.legend(loc="best", fontsize=9)
    ax.set_title(title or (
        f"지나간 길 {summ['distance_m']:.1f} m, {summ['duration_s']:.1f} s, 넘어짐 reset {summ['resets']}회 · "
        f"벽 {summ['in_wall']} / 미지 {summ['in_unknown']} / 지도 밖 {summ['outside']} 점"))
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)
    return font


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("map_yaml")
    ap.add_argument("trace_csv")
    ap.add_argument("--plan", help="ros2 topic echo --once /robot1/plan 결과 YAML 또는 x,y CSV")
    ap.add_argument("--out", help="그림 파일 (기본: trace 와 같은 이름 .png)")
    ap.add_argument("--margin", type=float, default=3.0, help="지나간 길 둘레 여백 [m]")
    a = ap.parse_args(argv)

    grid = GridMap.load(os.path.expanduser(a.map_yaml))
    tr = read_trace(os.path.expanduser(a.trace_csv))
    plan = read_plan(os.path.expanduser(a.plan)) if a.plan else None
    summ = summarize(grid, tr)
    out = a.out or os.path.splitext(os.path.expanduser(a.trace_csv))[0] + ".png"
    font = plot(grid, tr, summ, out, plan, a.margin)

    print(f"점 {summ['points']}개, {summ['duration_s']:.1f} s, {summ['distance_m']:.1f} m, "
          f"넘어짐 reset {summ['resets']}회")
    print(f"원래 지도 기준: 벽 위 {summ['in_wall']}개, 미지 칸 {summ['in_unknown']}개, 지도 밖 {summ['outside']}개")
    if summ["points"]:
        bad = summ["in_wall"] + summ["in_unknown"] + summ["outside"]
        verdict = ("정렬 OK (벽을 뚫고 지나간 점 없음)" if bad == 0 else
                   f"확인 필요: {bad}개 ({100.0 * bad / summ['points']:.1f} %) 가 빈칸이 아님 → 지도와 Isaac 좌표가 "
                   f"어긋났거나 벽에 붙어 지나감")
        print(verdict)
    print(f"그림: {out}" + ("" if font else " (한글 글꼴 없음: sudo apt install fonts-nanum)"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
