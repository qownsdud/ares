"""지도 → A* 경로 계획 → Pure Pursuit 추종을 ROS · Isaac 없이 한 번에 확인하는 시뮬레이터.

1. 테스트 지도 maps/test_hospital.yaml(+pgm) 을 코드로 만든다 (없으면 자동, --make-map 이면 다시).
2. 시작점에서 탐색 지점들을 차례로
     A* 계획 (ares_planning) → 다듬기 · 0.1 m 간격 → PurePursuit 추종 (ares_control)
   → '명령 속도를 조금 늦게 따라가는 점 로봇'으로 이동 (ares_control/tools/sim_follow.py 와 같은 모델)
3. sim_plan_follow.png 저장, 지점별 결과를 터미널에 출력.

실행 (레포 루트에서):
  python3 src/ares_planning/tools/sim_plan_follow.py
  python3 src/ares_planning/tools/sim_plan_follow.py --map <지도.yaml> --start 0,0 --goal 5,2 --goal 8,-3
"""
import argparse
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, "..")
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(PKG, "..", "ares_control"))   # 같은 레포의 경로 추종 패키지

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from ares_control.command_filter import CommandFilter  # noqa: E402
from ares_control.pure_pursuit import PurePursuit  # noqa: E402
from ares_planning import astar  # noqa: E402
from ares_planning.grid_map import FREE, OCCUPIED, GridMap  # noqa: E402
from ares_planning.path_utils import path_length, resample, simplify  # noqa: E402

# --------------------------------------------------------------------------- 시나리오 상수
TEST_MAP = os.path.join(PKG, "maps", "test_hospital.yaml")
START = (-13.5, 0.0, 0.0)                 # 시작 (x, y, yaw): 복도 서쪽 끝
TARGETS = [                               # 탐색 지점 (방문 순서)
    ("병실 C", (-6.0, -5.0)),
    ("대기실", (10.0, 4.5)),
    ("복도 끝", (13.5, 0.0)),
]
INFLATION = 0.35
DOWNSAMPLE = 2
RESAMPLE_STEP = 0.1
DT = 0.05
T_MAX_PER_GOAL = 120.0                    # 지점 하나에 주는 최대 시간 [s]
TAU = 0.3                                 # Go2 가 명령 속도를 따라가는 지연 (가정)

# --------------------------------------------------------------------------- 테스트 병원 지도
MAP_W, MAP_H, MAP_RES = 30.0, 15.0, 0.05
MAP_ORIGIN = (-15.0, -7.5, 0.0)
WALL = 0.2
CORRIDOR = 1.25                           # 복도 반폭 [m] (y = -1.25 ~ 1.25)
DOOR = 1.0
# (이름, x 범위, 위/아래, 문 중심 x, 문 폭)
ROOMS = [
    ("병실 A", (-15.0, -5.0), "up", -10.0, DOOR),
    ("병실 B", (-5.0, 5.0), "up", 0.0, DOOR),
    ("대기실", (5.0, 15.0), "up", 10.0, 2.0),
    ("병실 C", (-15.0, 0.0), "down", -7.5, DOOR),
    ("병실 D", (0.0, 15.0), "down", 7.5, DOOR),
]
DEBRIS = [(-2.5, 0.75, 0.5), (-9.0, -4.0, 0.6)]   # (x, y, 한 변) 복도에 하나, 병실 C 에 하나


def make_test_hospital():
    """30 m × 15 m, 0.05 m/칸 병원 지도 (랜덤 없음, 항상 같다)."""
    h, w = int(round(MAP_H / MAP_RES)), int(round(MAP_W / MAP_RES))
    cells = np.zeros((h, w), dtype=np.int8)
    g = GridMap(cells, MAP_RES, MAP_ORIGIN)
    # 칸 중심 좌표 (이미지 순서) — GridMap.cell_to_world 와 같은 규약
    xs = np.array([g.cell_to_world(0, c)[0] for c in range(w)])
    ys = np.array([g.cell_to_world(r, 0)[1] for r in range(h)])
    X, Y = np.meshgrid(xs, ys)

    def rect(x0, y0, x1, y1, v):
        cells[(X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)] = v

    x0, y0 = MAP_ORIGIN[0], MAP_ORIGIN[1]
    x1, y1 = x0 + MAP_W, y0 + MAP_H
    rect(x0, y0, x1, y0 + WALL, OCCUPIED)                 # 바깥벽
    rect(x0, y1 - WALL, x1, y1, OCCUPIED)
    rect(x0, y0, x0 + WALL, y1, OCCUPIED)
    rect(x1 - WALL, y0, x1, y1, OCCUPIED)
    rect(x0, CORRIDOR, x1, CORRIDOR + WALL, OCCUPIED)     # 복도 벽
    rect(x0, -CORRIDOR - WALL, x1, -CORRIDOR, OCCUPIED)
    for _, (rx0, rx1), side, door_x, door_w in ROOMS:
        for xd in (rx0, rx1):                              # 칸막이 (바깥벽과 겹쳐도 됨)
            if side == "up":
                rect(xd - WALL / 2, CORRIDOR, xd + WALL / 2, y1, OCCUPIED)
            else:
                rect(xd - WALL / 2, y0, xd + WALL / 2, -CORRIDOR, OCCUPIED)
        wy = (CORRIDOR, CORRIDOR + WALL) if side == "up" else (-CORRIDOR - WALL, -CORRIDOR)
        rect(door_x - door_w / 2, wy[0] - 0.01, door_x + door_w / 2, wy[1] + 0.01, FREE)
    for cx, cy, s in DEBRIS:
        rect(cx - s / 2, cy - s / 2, cx + s / 2, cy + s / 2, OCCUPIED)
    return GridMap(cells, MAP_RES, MAP_ORIGIN)


# --------------------------------------------------------------------------- 그림 글꼴
def setup_korean_font():
    names = {f.name for f in matplotlib.font_manager.fontManager.ttflist}
    for f in ["AppleGothic", "Apple SD Gothic Neo", "NanumGothic", "Noto Sans CJK KR",
              "Noto Sans KR", "Malgun Gothic"]:
        if f in names:
            plt.rcParams["font.family"] = f
            break
    else:
        print("경고: 한글 글꼴을 찾지 못했습니다 (그림의 한글이 깨질 수 있음). "
              "Ubuntu: sudo apt install fonts-noto-cjk")
    plt.rcParams["axes.unicode_minus"] = False


# --------------------------------------------------------------------------- 시뮬레이션
def follow(path, pose, follower, bridge, t0):
    """경로 하나를 따라간다. 반환: (마지막 자세, 지나간 점들, 상태, 걸린 시간)."""
    follower.set_path(path)
    x, y, yaw = pose
    vx_act = wz_act = 0.0
    trace = [(x, y)]
    t = t0
    status = "FOLLOWING"
    while t - t0 < T_MAX_PER_GOAL:
        r = follower.compute(x, y, yaw)                 # ① 경로 추종: 위치 → cmd_vel
        status = r.status
        if status == "ARRIVED":
            break
        bridge.on_cmd_vel(t, r.vx, 0.0, r.wz)           # ② cmd_vel 전송 (ROS 대신 함수 호출)
        cmd = bridge.step(t, DT)                        # ③ 브리지: 제한 · 부드럽게
        vx_act += (cmd[0] - vx_act) * DT / TAU          # ④ 로봇이 그 속도로 걷는다 (Go2 대신)
        wz_act += (cmd[2] - wz_act) * DT / TAU
        x += vx_act * math.cos(yaw) * DT
        y += vx_act * math.sin(yaw) * DT
        yaw += wz_act * DT
        trace.append((x, y))
        t += DT
    return (x, y, yaw), trace, status, t - t0


def run(grid, start, targets):
    cg = astar.CoarseGrid(grid, DOWNSAMPLE)
    follower = PurePursuit()
    bridge = CommandFilter()
    pose = start
    t = 0.0
    results = []
    for name, goal in targets:
        t_plan = time.perf_counter()
        raw = astar.plan(grid, pose[:2], goal, coarse=cg)
        plan_ms = (time.perf_counter() - t_plan) * 1000.0
        if raw is None:
            results.append(dict(name=name, goal=goal, plan_ms=plan_ms, path=None, trace=[],
                                status="NO_PATH", err=float("nan"), time=0.0, length=0.0, hits=0))
            continue
        path = resample(simplify(raw, grid), RESAMPLE_STEP)
        pose, trace, status, dt = follow(path, pose, follower, bridge, t)
        t += dt
        hits = sum(1 for p in trace if not _in_free_raw(grid, p))
        results.append(dict(name=name, goal=goal, plan_ms=plan_ms, path=path, trace=trace,
                            status=status, err=math.dist(goal, pose[:2]), time=dt,
                            length=path_length(path), hits=hits))
    return results


def _in_free_raw(grid, p):
    """원래 지도(부풀리기 전)에서 빈칸인지: 실제로 벽에 부딪혔는지 확인용."""
    r, c = grid.world_to_cell(*p)
    return grid.in_bounds(r, c) and grid.cells[r, c] == FREE and not grid.extra[r, c]


# --------------------------------------------------------------------------- 그림
def draw(grid, start, results, out):
    setup_korean_font()
    img = np.ones(grid.cells.shape + (3,))                # 빈칸 흰색
    img[grid.blocked] = (0.85, 0.85, 0.85)                # 부풀린 영역 연회색
    img[grid.cells != FREE] = (0.0, 0.0, 0.0)             # 벽 · 모름 검정
    xmin, ymin, xmax, ymax = grid.world_bounds()
    fig_w = 13.0
    fig, ax = plt.subplots(figsize=(fig_w, fig_w * (ymax - ymin) / (xmax - xmin) + 1.2))
    # 이미지 row 0 = 위쪽 → origin="upper" + extent 로 세상 좌표에 맞춘다 (yaw = 0 기준)
    ax.imshow(img, origin="upper", extent=(xmin, xmax, ymin, ymax), interpolation="nearest")
    if abs(grid.origin[2]) > 1e-6:
        ax.set_title("주의: origin yaw 가 있는 지도는 회전 없이 그렸습니다", color="#c8371e")

    first_plan = first_trace = True
    for i, r in enumerate(results, 1):
        if r["path"]:
            ax.plot(*zip(*r["path"]), "--", color="#3e6fa8", lw=1.4,
                    label="계획 경로 (A* → 다듬기 → 0.1 m)" if first_plan else None)
            first_plan = False
        if r["trace"]:
            ax.plot(*zip(*r["trace"]), color="#c8371e", lw=2.0,
                    label="실제 지나간 길 (Pure Pursuit)" if first_trace else None)
            first_trace = False
            end = r["trace"][-1]
            ax.plot([r["goal"][0], end[0]], [r["goal"][1], end[1]], color="#b07d1e", lw=1)
        gx, gy = r["goal"]
        ok = r["status"] == "ARRIVED"
        ax.plot(gx, gy, "o", ms=20, mfc="#ffffff", mec="#2f7f67" if ok else "#c8371e", mew=2)
        ax.text(gx, gy, str(i), ha="center", va="center", fontsize=11, fontweight="bold")
        msg = f"{r['name']}  오차 {r['err']:.2f} m" if ok else f"{r['name']}  {r['status']}"
        ax.annotate(msg, (gx, gy), xytext=(14, 12), textcoords="offset points", fontsize=9,
                    bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#999999", lw=0.6))
    ax.plot(start[0], start[1], "s", ms=10, color="#2f7f67", label="시작점")
    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ok_n = sum(r["status"] == "ARRIVED" for r in results)
    if abs(grid.origin[2]) <= 1e-6:
        ax.set_title(f"경로 계획 + 추종 시뮬레이션: {ok_n}/{len(results)} 도착 "
                     f"(벽 검정 · 부풀린 영역 연회색 {grid.inflation_radius} m)")
    ax.legend(loc="lower left", fontsize=9, framealpha=0.95)
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)


# --------------------------------------------------------------------------- main
def _xy(s):
    parts = [float(v) for v in s.split(",")]
    if len(parts) not in (2, 3):
        raise argparse.ArgumentTypeError("x,y 또는 x,y,yaw 형식")
    return tuple(parts)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--map", help="map_server 형식 yaml (기본: maps/test_hospital.yaml)")
    ap.add_argument("--make-map", action="store_true", help="테스트 지도를 다시 만든다")
    ap.add_argument("--start", type=_xy, help="시작 x,y[,yaw]")
    ap.add_argument("--goal", type=_xy, action="append", help="탐색 지점 x,y (여러 번)")
    ap.add_argument("--out", default=os.path.join(PKG, "sim_plan_follow.png"))
    args = ap.parse_args()

    if args.map is None:
        if args.make_map or not os.path.exists(TEST_MAP):
            make_test_hospital().save(TEST_MAP)
            print(f"테스트 지도 생성: {os.path.relpath(TEST_MAP)}")
        map_path = TEST_MAP
    else:
        map_path = args.map
        if not args.goal:
            print("경고: --map 을 줬는데 --goal 이 없어 테스트 지도용 지점을 씁니다")

    t = time.perf_counter()
    grid = GridMap.load(map_path).inflate(INFLATION)
    load_ms = (time.perf_counter() - t) * 1000.0
    start = args.start or START
    if len(start) == 2:
        start = (start[0], start[1], 0.0)
    targets = [(f"지점 {i}", g[:2]) for i, g in enumerate(args.goal, 1)] if args.goal else TARGETS

    print(f"지도: {os.path.relpath(map_path)}  {grid.width}×{grid.height}칸, {grid.resolution} m/칸, "
          f"origin {grid.origin}  (읽기 + 부풀리기 {load_ms:.0f} ms)")
    results = run(grid, start, targets)
    print(f"{'#':>2} {'지점':<8} {'계획':>8} {'경로':>8} {'이동':>7} {'결과':<9} {'오차':>7} {'벽 충돌':>6}")
    for i, r in enumerate(results, 1):
        print(f"{i:>2} {r['name']:<8} {r['plan_ms']:>6.0f}ms {r['length']:>7.2f}m "
              f"{r['time']:>6.1f}s {r['status']:<9} {r['err']:>6.2f}m {r['hits']:>6}")
    draw(grid, start, results, args.out)
    print(f"그림 저장: {os.path.relpath(args.out)}")
    return 0 if all(r["status"] == "ARRIVED" and r["hits"] == 0 for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
