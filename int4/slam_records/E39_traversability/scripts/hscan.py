"""병원 전체 높이 지도 (물리 진행 · 로봇 없음): 2.5 cm 칸마다 PhysX 광선
  top60: z=0.60 에서 아래로 → 0.60 m 아래에서 가장 높은 면 (딛는 층)
  top165: z=1.65 에서 아래로 → 매퍼 최대 높이 아래에서 가장 높은 면
  bot: z=0.003 에서 위로 → 바닥 위 첫 면 (떠 있는 막대 · 받침 아랫면)
사용: python.sh hscan.py <repo> <out.npz> [x0 x1 y0 y1]"""
import sys, time
from pathlib import Path
repo, out = Path(sys.argv[1]), sys.argv[2]; box = list(map(float, sys.argv[3:7])) if len(sys.argv) > 6 else [-52.0, 30.0, -8.0, 40.0]
sys.argv = sys.argv[:1] + ["--headless"]; sys.path.insert(0, str(repo / "isaacpjt/scripts"))
import run_go2_hospital_mapping as T1  # noqa
import numpy as np, omni.usd
from isaacsim.core.api import World
from omni.physx import get_physx_scene_query_interface
app = T1.simulation_app; ctx = omni.usd.get_context(); ctx.open_stage(T1.HOSPITAL_USD)
for _ in range(20): app.update()
st = ctx.get_stage(); far = (-1e4, 1e4); print("pruned", T1.prune_hospital_scene(st, far, far), flush=True)
w = World(stage_units_in_meters=1.0); w.reset()
for _ in range(60): app.update()
for _ in range(5): w.step(render=False)
q = get_physx_scene_query_interface(); R = 0.025
xs = np.arange(box[0] + R / 2, box[1], R); ys = np.arange(box[2] + R / 2, box[3], R)
top60 = np.full((len(ys), len(xs)), np.nan, np.float32); top165 = top60.copy(); bot = top60.copy()
t0 = time.time()
for i, y in enumerate(ys):
    y = float(y)
    for j, x in enumerate(xs):
        x = float(x)
        h = q.raycast_closest((x, y, 0.60), (0.0, 0.0, -1.0), 1.0)
        if h["hit"]: top60[i, j] = 0.60 - h["distance"]
        h = q.raycast_closest((x, y, 1.65), (0.0, 0.0, -1.0), 2.0)
        if h["hit"]: top165[i, j] = 1.65 - h["distance"]
        h = q.raycast_closest((x, y, 0.003), (0.0, 0.0, 1.0), 1.65)
        if h["hit"]: bot[i, j] = 0.003 + h["distance"]
    if i % 100 == 0: print(f"row {i}/{len(ys)} {time.time() - t0:.0f}s", flush=True)
np.savez_compressed(out, top60=top60, top165=top165, bot=bot, x0=box[0], y0=box[2], res=R)
print("done", time.time() - t0, flush=True); app.close()
