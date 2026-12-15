"""병원 USD 에서 가구 (의자 · 책상 · 침대 · 카트 등) 이름과 월드 바운딩 박스를 뽑는다. ~/isaacsim/python.sh furniture.py <repo> <out.json>"""
import sys, json, re
from pathlib import Path
repo, out = Path(sys.argv[1]), sys.argv[2]; sys.argv = sys.argv[:1] + ["--headless"]; sys.path.insert(0, str(repo / "isaacpjt/scripts"))
import run_go2_hospital_mapping as T1  # noqa
import omni.usd
from pxr import Usd, UsdGeom
app = T1.simulation_app; ctx = omni.usd.get_context(); ctx.open_stage(T1.HOSPITAL_USD)
for _ in range(20): app.update()
st = ctx.get_stage(); far = (-1e4, 1e4); T1.prune_hospital_scene(st, far, far)
for _ in range(5): app.update()
cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
KEY = re.compile(r"chair|seat|stool|bench|sofa|couch|desk|table|bed|cart|trolley|cabinet|shelf|wheelchair|stretcher|gurney", re.I)
res = []; seen = set()
for p in st.Traverse():
    n = p.GetName()
    if not KEY.search(n) or not p.IsActive(): continue
    path = str(p.GetPath())
    if any(path.startswith(s + "/") for s in seen): continue          # 가장 바깥 것만
    if not p.IsA(UsdGeom.Imageable): continue
    b = cache.ComputeWorldBound(p).ComputeAlignedRange()
    if b.IsEmpty(): continue
    lo, hi = b.GetMin(), b.GetMax()
    seen.add(path); res.append(dict(path=path, name=n, lo=[round(v, 3) for v in lo], hi=[round(v, 3) for v in hi]))
json.dump(res, open(out, "w"), indent=0); print("가구", len(res)); app.close()
