#!/usr/bin/env python3
"""YOLO confidence 기준 고르기 (E37). E28 평가 그림 (gen_val.py) 에서 conf 0.05 ~ 0.90 마다 정밀도 · 재현율 · F1 · F2 · 사람 없는 그림 오탐 비율.

    eval_conf.py <val 폴더> <empty 폴더> <출력 폴더> [--weights a.pt,b.pt] [--imgsz 640]
한 번 conf 0.001 로 돌려 박스를 저장하고 (preds_<가중치>.json), 기준마다 다시 센다. 맞음 = IoU 0.5 이상, 점수 높은 박스부터 정답 하나에 하나.
자세 · 거리 · 밝기별은 그 조건의 사람만 정답으로 세는 재현율 (E28 과 같은 나눔). 밝기 = 정답 박스 안 회색 평균 (0 ~ 255)"""
import argparse, json
from pathlib import Path
import numpy as np

ap = argparse.ArgumentParser(); ap.add_argument("val"); ap.add_argument("empty"); ap.add_argument("out")
ap.add_argument("--weights", default=str(Path.home() / "ares_models/go2_person_yolo11n_recall.pt")); ap.add_argument("--imgsz", type=int, default=640)
A = ap.parse_args(); V, E, O = Path(A.val), Path(A.empty), Path(A.out); O.mkdir(parents=True, exist_ok=True)
TH = [round(x, 2) for x in np.arange(0.05, 0.901, 0.05)]


def iou(a, b):
    if not len(a) or not len(b): return np.zeros((len(a), len(b)))
    a, b = np.asarray(a, float)[:, None], np.asarray(b, float)[None]; w = (np.minimum(a[..., 2], b[..., 2]) - np.maximum(a[..., 0], b[..., 0])).clip(0); h = (np.minimum(a[..., 3], b[..., 3]) - np.maximum(a[..., 1], b[..., 1])).clip(0); i = w * h
    return i / ((a[..., 2] - a[..., 0]) * (a[..., 3] - a[..., 1]) + (b[..., 2] - b[..., 0]) * (b[..., 3] - b[..., 1]) - i + 1e-9)


def predict(w, D):
    f = O / f"preds_{Path(w).stem}_{D.name}_{A.imgsz}.json"
    if f.exists(): return json.loads(f.read_text())
    import cv2
    from ultralytics import YOLO
    m = YOLO(str(w)); P = []
    for q in json.loads((D / "meta.json").read_text()):
        im = cv2.imread(str(D / "images/val" / q["image"])); r = m.predict(im, device="cpu", imgsz=A.imgsz, classes=[0], conf=0.001, iou=0.7, max_det=100, verbose=False)[0].boxes
        g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
        for b in q["boxes"]: x0, y0, x1, y1 = (int(v) for v in b["box"]); b["lum"] = float(g[y0:y1 + 1, x0:x1 + 1].mean())
        P.append(dict(image=q["image"], spot=q.get("spot"), boxes=r.xyxy.tolist(), conf=r.conf.tolist(), gt=q["boxes"]))
    f.write_text(json.dumps(P)); return P


GROUP = {"전체": lambda g: True, "서기": lambda g: g.get("pose") == "stand", "옆으로 누움": lambda g: g.get("pose") == "side", "엎드림 · 바로 누움": lambda g: g.get("pose") == "prone",
         "5 m 넘음": lambda g: g.get("dist", 0) > 5, "거의 검정 (<10)": lambda g: g["lum"] < 10, "어두움 (10~25)": lambda g: 10 <= g["lum"] < 25,
         "박스 높이 10 px 이상": lambda g: g["box"][3] - g["box"][1] >= 10}


def count(P, t):
    """기준 t 에서: 맞은 정답 (조건별), 오탐 박스 수, 박스 수"""
    hit = {k: 0 for k in GROUP}; n = {k: 0 for k in GROUP}; fp = nb = 0
    for p in P:
        keep = [i for i, c in enumerate(p["conf"]) if c >= t]; B = [p["boxes"][i] for i in keep]; C = [p["conf"][i] for i in keep]; G = p["gt"]; nb += len(B)
        M = iou(B, [g["box"] for g in G]); used = set()
        for i in np.argsort(-np.asarray(C)) if C else []:
            j = max((j for j in range(len(G)) if j not in used and M[i, j] >= 0.5), key=lambda j: M[i, j], default=None)
            if j is None: fp += 1
            else: used.add(j)
        for j, g in enumerate(G):
            for k, f in GROUP.items():
                if f(g): n[k] += 1; hit[k] += j in used
    return hit, n, fp, nb


res = {}
for w in A.weights.split(","):
    P, Q = predict(w, V), predict(w, E); rows = []
    for t in TH:
        hit, n, fp, nb = count(P, t); tp = hit["전체"]; pr = tp / max(1, tp + fp); rc = tp / n["전체"]
        f1 = 2 * pr * rc / max(1e-9, pr + rc); f2 = 5 * pr * rc / max(1e-9, 4 * pr + rc)
        e_img = sum(any(c >= t for c in q["conf"]) for q in Q) / len(Q); e_box = sum(sum(c >= t for c in q["conf"]) for q in Q)
        rows.append(dict(conf=t, precision=pr, recall=rc, f1=f1, f2=f2, tp=tp, fp=fp, n=n["전체"], empty_img_rate=e_img, empty_boxes=e_box,
                         **{"recall_" + k: hit[k] / n[k] if n[k] else None for k in GROUP if k != "전체"}, **{"n_" + k: n[k] for k in GROUP}))
    # PR 곡선 (모든 점수)
    S = sorted({round(c, 3) for p in P for c in p["conf"]}); pr_curve = []
    for t in S[:: max(1, len(S) // 200)]:
        hit, n, fp, _ = count(P, t); tp = hit["전체"]; pr_curve.append((t, tp / max(1, tp + fp), tp / n["전체"]))
    res[Path(w).stem] = dict(rows=rows, pr_curve=pr_curve)
    ok = [r for r in rows if r["recall"] >= 0.90]; best_p = max(ok, key=lambda r: (r["precision"], r["conf"])) if ok else max(rows, key=lambda r: (r["recall"], r["precision"]))
    best_f2 = max(rows, key=lambda r: r["f2"]); res[Path(w).stem].update(pick_recall=best_p["conf"], pick_recall_ok=bool(ok), pick_f2=best_f2["conf"])
    print(f"\n## {Path(w).stem} (imgsz {A.imgsz}) 정답 {rows[0]['n']}명, 사람 없는 그림 {len(Q)}장")
    print("| conf | 정밀도 | 재현율 | F1 | F2 | 오탐 박스 | 빈 그림 오탐 비율 | 서기 | 옆으로 | 엎드림 | 5 m 넘음 | 거의 검정 | 어두움 | 10 px 이상 |\n|" + "---|" * 14)
    for r in rows:
        print(f"| {r['conf']:.2f} | {r['precision']:.3f} | {r['recall']:.3f} | {r['f1']:.3f} | {r['f2']:.3f} | {r['fp']} | {r['empty_img_rate']:.3f} | " + " | ".join(f"{r['recall_' + k]:.2f}" for k in GROUP if k != "전체") + " |")
    print(f"재현율 ≥ 0.90 에서 정밀도 최고: conf {best_p['conf']}" + ("" if ok else " (0.90 을 넘는 conf 없음 → 재현율이 가장 높은 쪽)") + f" / F2 최고: conf {best_f2['conf']}")
(O / f"conf_sweep_{A.imgsz}.json").write_text(json.dumps(res, ensure_ascii=False, indent=1, default=float))
