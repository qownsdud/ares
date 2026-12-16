"""병원 전체의 정답 지도: 5 cm 칸마다 로봇 높이 (0.15 ~ 0.6 m) 에 부딪히는 것이 있는지 물리 엔진에 묻는다 (Isaac 의 python.sh 로 실행, 화면 없음).
    ~/isaacsim/python.sh int4/tools/hospital_map.py <저장.npz>     칸 값: 0 = 빈칸, 100 = 막힘, 65 = 낮은 것 (0.05 ~ 0.15 m 에만 있음), -1 = 바닥이 없음"""
import sys, time
from pathlib import Path
out = sys.argv[1]; sys.argv = sys.argv[:1] + ["--headless"]; sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "isaacpjt/scripts"))
import run_go2_hospital_mapping as T1  # noqa: E402  (여기서 SimulationApp 이 켜진다)
import numpy as np, omni.usd  # noqa: E401,E402
from isaacsim.core.api import World  # noqa: E402
from omni.physx import get_physx_scene_query_interface  # noqa: E402
app = T1.simulation_app; ctx = omni.usd.get_context(); ctx.open_stage(T1.HOSPITAL_USD)
for _ in range(20): app.update()
far = (-1e4, 1e4); T1.prune_hospital_scene(ctx.get_stage(), far, far); w = World(stage_units_in_meters=1.0); w.reset()
for _ in range(5): w.step(render=False)
q = get_physx_scene_query_interface(); X0, X1, Y0, Y1, R = -52.0, 30.0, -8.0, 40.0, 0.05; W, H = round((X1 - X0) / R), round((Y1 - Y0) / R); g = np.zeros((H, W), np.int8); t = time.time(); I = (0.0, 0.0, 0.0, 1.0)
for i in range(H):
    for j in range(W):
        x, y = X0 + (j + .5) * R, Y0 + (i + .5) * R
        if q.overlap_box_any((R / 2, R / 2, 0.225), (x, y, 0.375), I): g[i, j] = 100
        elif q.overlap_box_any((R / 2, R / 2, 0.05), (x, y, 0.10), I): g[i, j] = 65
        elif not q.raycast_any((x, y, 0.3), (0.0, 0.0, -1.0), 0.6): g[i, j] = -1
    if i % 100 == 0: print(f"[MAP] {i}/{H} {time.time() - t:.0f}초", flush=True)
np.savez_compressed(out, g=g, ox=X0, oy=Y0, res=R, t=0.0); print("[MAP] 저장", {v: int((g == v).sum()) for v in (-1, 0, 65, 100)}, flush=True); app.close()
