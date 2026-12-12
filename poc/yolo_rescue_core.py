"""YOLO11n Person-Only Detector, Gaze-Lock 3D Victim Estimator, Control UI Bridge & Off-Path Traffic Yield.

Implements:
  1. Genuine Ultralytics YOLO11n (TorchScript CUDA/CPU) filtered strictly to COCO class 0 ('person' ONLY),
     with dark-fire-scene gamma LUT + OpenCV bounding-box/reticle/telemetry overlay for RViz2 dual camera feeds.
  2. Synchronized Depth-to-3D Map Unprojection + Peer-Go2 False-Positive Rejection.
  3. Camera Gaze Lock-On & Hold State Machine:
     - Freezes head pan/tilt sweeping as soon as a person is detected so camera stays locked on target for
       multi-frame 3D position estimation and reporting, then releases once reported to resume exploration.
  4. Automatic Go2_2 Supply Dispatch Queue + Safe Standoff Goal Projection + Off-Path Bottleneck Yield
     (matching ares_mission/traffic.py YieldMonitor + int4/mission_bridge.py aside() & ares_ui / ui_web topics).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np
import torch

import room_explorer_core as rec

# Dark fire/smoke gamma brightening LUT (same principle as isaacpjt/scripts/person_detector_multi.py)
GAMMA_LUT = (((np.arange(256, dtype=np.float32) / 255.0) ** 0.62) * 255.0).clip(0, 255).astype(np.uint8)

# Named realistic disaster posture presets using Reallusion RL_BoneRoot UsdSkel joint rotations:
#   pose_key -> (z_offset_m, (roll_deg, pitch_deg, extra_yaw_deg), collider_radius_m, {joint_short_name: (rx_deg, ry_deg, rz_deg)})
SURVIVOR_POSE_PRESETS: Dict[str, Tuple[float, Tuple[float, float, float], float, Dict[str, Tuple[float, float, float]]]] = {
    # 1. 벽에 기대어 바닥에 주저앉은 자세 (Seated on floor leaning against wall, knees bent, arms resting down toward lap)
    "wall_slumped": (
        -0.35,
        (0.0, -8.0, 0.0),
        0.28,
        {
            "L_Thigh": (82.0, 0.0, -6.0),
            "R_Thigh": (76.0, 0.0, 6.0),
            "L_Calf": (-55.0, 0.0, 0.0),
            "R_Calf": (-62.0, 0.0, 0.0),
            "Spine01": (12.0, 0.0, 4.0),
            "Head": (10.0, 6.0, 0.0),
            "L_Upperarm": (14.0, 0.0, -56.0),
            "R_Upperarm": (14.0, 0.0, 56.0),
            "L_Forearm": (32.0, 0.0, 0.0),
            "R_Forearm": (32.0, 0.0, 0.0),
        },
    ),
    # 2. 대기 공간 바닥에 한쪽 무릎을 꿇고 몸을 낮춰 연기를 피하는 자세 (Asymmetric kneeling/crouching low below smoke)
    "kneel_crouch": (
        -0.34,
        (0.0, 0.0, 0.0),
        0.28,
        {
            "L_Thigh": (82.0, 0.0, 0.0),
            "L_Calf": (-96.0, 0.0, 0.0),
            "R_Thigh": (48.0, 0.0, 0.0),
            "R_Calf": (-108.0, 0.0, 0.0),
            "Spine01": (18.0, 0.0, 0.0),
            "Spine02": (10.0, 0.0, 0.0),
            "Head": (-12.0, 0.0, 0.0),
            "L_Upperarm": (18.0, 0.0, -56.0),
            "R_Upperarm": (18.0, 0.0, 56.0),
            "L_Forearm": (42.0, 0.0, 0.0),
            "R_Forearm": (42.0, 0.0, 0.0),
        },
    ),
    # 3. 열린 병실 문을 향해 한 손을 들어 구조를 요청하는 부상 자세 (Standing favouring one leg, right arm raised waving for rescue)
    "waving_help": (
        -0.02,
        (0.0, 0.0, 0.0),
        0.26,
        {
            "L_Thigh": (12.0, 0.0, 0.0),
            "L_Calf": (-18.0, 0.0, 0.0),
            "L_Upperarm": (8.0, 0.0, -60.0),
            "L_Forearm": (20.0, 0.0, 0.0),
            "R_Upperarm": (-15.0, 0.0, 55.0),
            "R_Forearm": (35.0, 0.0, 25.0),
            "Spine01": (4.0, 0.0, -5.0),
            "Head": (-4.0, 0.0, 0.0),
        },
    ),
    # 4. 바닥에 옆으로 쓰러진 중상자 자세 (Collapsed on side on floor in bent-knee recovery posture)
    "collapsed_side": (
        0.02,
        (72.0, -10.0, 15.0),
        0.34,
        {
            "L_Thigh": (52.0, 0.0, 0.0),
            "L_Calf": (-58.0, 0.0, 0.0),
            "R_Thigh": (28.0, 0.0, 0.0),
            "R_Calf": (-35.0, 0.0, 0.0),
            "Spine01": (12.0, 0.0, 8.0),
            "Head": (-8.0, 10.0, 0.0),
            "L_Upperarm": (20.0, 0.0, -52.0),
            "R_Upperarm": (16.0, 0.0, 50.0),
            "L_Forearm": (42.0, 0.0, 0.0),
            "R_Forearm": (32.0, 0.0, 0.0),
        },
    ),
    # 5. 연기 속에서 상체를 앞으로 숙이고 가슴/팔을 부여잡은 부상 의료진 자세 (Hunched forward holding injured chest/arm)
    "hunched_injured": (
        -0.05,
        (0.0, 0.0, 0.0),
        0.26,
        {
            "L_Thigh": (24.0, 0.0, 0.0),
            "R_Thigh": (20.0, 0.0, 0.0),
            "L_Calf": (-32.0, 0.0, 0.0),
            "R_Calf": (-28.0, 0.0, 0.0),
            "Spine01": (22.0, 0.0, 5.0),
            "Spine02": (14.0, 0.0, 4.0),
            "Head": (-14.0, -8.0, 0.0),
            "L_Upperarm": (26.0, 15.0, -55.0),
            "R_Upperarm": (24.0, -15.0, 55.0),
            "L_Forearm": (62.0, 0.0, 0.0),
            "R_Forearm": (54.0, 0.0, 0.0),
        },
    ),
}

# 5 Survivors distributed across 5 distinct hospital zones (all occluded from Lobby spawn so Scout Go2_1 patrols first!):
# (name, character_rel_usd, x, y, yaw_deg, pose_key)
DEFAULT_MEDICAL_STAFF_SPAWNS: List[Tuple[str, str, float, float, float, str]] = [
    # 1. Central-North Ward Room_CN8 — 여성 의료진, 북측 벽에 기대어 바닥에 주저앉은 자세
    ("Survivor_1_CN8",    "Isaac/People/Characters/F_Medical_01/F_Medical_01.usd",   2.65, 14.58, -92.0, "wall_slumped"),
    # 2. South Main Waiting Lounge — 내원객/행정직원, 대기석 옆 바닥에 무릎을 꿇고 연기를 피해 웅크린 자세
    ("Survivor_2_Lounge", "Isaac/People/Characters/F_Business_02/F_Business_02.usd", -2.52,  1.22,   5.0, "kneel_crouch"),
    # 3. East Wing Patient Room_EW1 — 여성 의료진, 열린 병실 문을 향해 한 손을 들어 구조를 요청하는 자세
    ("Survivor_3_EW1",    "Isaac/People/Characters/F_Medical_01/F_Medical_01.usd",  14.05, 11.85,   6.0, "waving_help"),
    # 4. Central-South Exam Room_CS5 — 남성 의료진, 검사실 바닥에 옆으로 쓰러진 중상자 자세
    ("Survivor_4_CS5",    "Isaac/People/Characters/M_Medical_01/M_Medical_01.usd", -11.80,  6.78, 112.0, "collapsed_side"),
    # 5. Far West Ward Room_CN1 — 남성 의료진, 상체를 숙이고 팔·가슴을 감싼 부상 대기 자세
    ("Survivor_5_CN1",    "Isaac/People/Characters/M_Medical_01/M_Medical_01.usd", -21.95, 14.30, -52.0, "hunched_injured"),
]


def _euler_xyz_to_quatf(Gf_mod, rx_deg: float, ry_deg: float, rz_deg: float):
    hx, hy, hz = math.radians(rx_deg) * 0.5, math.radians(ry_deg) * 0.5, math.radians(rz_deg) * 0.5
    qx = Gf_mod.Quatf(math.cos(hx), Gf_mod.Vec3f(math.sin(hx), 0.0, 0.0))
    qy = Gf_mod.Quatf(math.cos(hy), Gf_mod.Vec3f(0.0, math.sin(hy), 0.0))
    qz = Gf_mod.Quatf(math.cos(hz), Gf_mod.Vec3f(0.0, 0.0, math.sin(hz)))
    return qz * qy * qx


def spawn_hospital_medical_staff(
    stage,
    assets_root: str,
    custom_spec: str = "",
) -> List[Tuple[str, float, float, str]]:
    """Spawn 5 hospital disaster survivors in realistic articulated UsdSkel postures with invisible PhysX safety colliders."""
    from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdSkel, Vt

    specs: List[Tuple[str, str, float, float, float, str]] = []
    pose_keys = list(SURVIVOR_POSE_PRESETS.keys())
    if custom_spec.strip():
        med_cycle = [
            "Isaac/People/Characters/F_Medical_01/F_Medical_01.usd",
            "Isaac/People/Characters/F_Business_02/F_Business_02.usd",
            "Isaac/People/Characters/M_Medical_01/M_Medical_01.usd",
        ]
        for idx, item in enumerate(custom_spec.split(";")):
            item = item.strip()
            if not item:
                continue
            raw_parts = [p.strip() for p in item.split(",")]
            px, py = float(raw_parts[0]), float(raw_parts[1])
            yaw_d = float(raw_parts[2]) if len(raw_parts) >= 3 else 0.0
            pkey = raw_parts[3] if (len(raw_parts) >= 4 and raw_parts[3] in SURVIVOR_POSE_PRESETS) else pose_keys[idx % len(pose_keys)]
            specs.append((f"Survivor_{idx + 1}", med_cycle[idx % len(med_cycle)], px, py, yaw_d, pkey))
    else:
        specs = list(DEFAULT_MEDICAL_STAFF_SPAWNS)

    UsdGeom.Xform.Define(stage, "/World/HospitalPeople")
    spawned: List[Tuple[str, float, float, str]] = []
    base_root = (assets_root or "").rstrip("/")
    for name, rel_usd, px, py, yaw_deg, pose_key in specs:
        pz_off, (roll_d, pitch_d, extra_yaw_d), col_rad, joint_eulers = SURVIVOR_POSE_PRESETS.get(
            pose_key, SURVIVOR_POSE_PRESETS["wall_slumped"]
        )
        mount_path = f"/World/HospitalPeople/{name}"
        mount = UsdGeom.Xform.Define(stage, mount_path)
        m_xf = UsdGeom.XformCommonAPI(mount)
        m_xf.SetTranslate(Gf.Vec3d(float(px), float(py), 0.0))
        m_xf.SetRotate(Gf.Vec3f(0.0, 0.0, float(yaw_deg)))

        pose_root_path = f"{mount_path}/PoseRoot"
        pose_root = UsdGeom.Xform.Define(stage, pose_root_path)
        pr_xf = UsdGeom.XformCommonAPI(pose_root)
        pr_xf.SetTranslate(Gf.Vec3d(0.0, 0.0, float(pz_off)))
        pr_xf.SetRotate(Gf.Vec3f(float(roll_d), float(pitch_d), float(extra_yaw_d)))

        char_prim = stage.DefinePrim(f"{pose_root_path}/Character")
        url = f"{base_root}/{rel_usd}"
        if char_prim.GetReferences().AddReference(url):
            # Apply articulated UsdSkel posture across SkelRoot, Skeleton, and all skinned character Meshes
            skel_prim = next((p for p in Usd.PrimRange(char_prim) if p.GetTypeName() == "Skeleton"), None)
            if skel_prim is not None and joint_eulers:
                sk = UsdSkel.Skeleton(skel_prim)
                joints = list(sk.GetJointsAttr().Get() or [])
                rest = sk.GetRestTransformsAttr().Get()
                if joints and rest:
                    tr, rot, sc = UsdSkel.DecomposeTransforms(rest)
                    rot_list = list(rot)
                    for j_short, (ex, ey, ez) in joint_eulers.items():
                        q_delta = _euler_xyz_to_quatf(Gf, ex, ey, ez)
                        for i, jfull in enumerate(joints):
                            if jfull.endswith("/" + j_short):
                                rot_list[i] = rot_list[i] * q_delta
                    anim = UsdSkel.Animation.Define(stage, f"{mount_path}/PoseAnim")
                    anim.CreateJointsAttr().Set(joints)
                    anim.CreateTranslationsAttr().Set(tr)
                    anim.CreateRotationsAttr().Set(Vt.QuatfArray(rot_list))
                    anim.CreateScalesAttr().Set(sc)
                    apath = anim.GetPrim().GetPath()
                    for p in Usd.PrimRange(char_prim):
                        if p.GetTypeName() in ("SkelRoot", "Skeleton", "Mesh"):
                            UsdSkel.BindingAPI.Apply(p).CreateAnimationSourceRel().SetTargets([apath])

            # Invisible ('guide' purpose -> 100% invisible to RGB & Depth cameras!) PhysX collider so neither Go2 steps on survivor!
            guard = UsdGeom.Cylinder.Define(stage, f"{mount_path}/SafetyCollider")
            guard.CreateRadiusAttr(float(col_rad))
            guard.CreateHeightAttr(1.05)
            guard.CreateAxisAttr("Z")
            guard.CreatePurposeAttr(UsdGeom.Tokens.guide)
            UsdGeom.XformCommonAPI(guard).SetTranslate(Gf.Vec3d(0.0, 0.0, 0.53))
            UsdPhysics.CollisionAPI.Apply(guard.GetPrim())

            # Soft emergency visibility light so survivors remain visible to camera in blackout smoke
            light = UsdLux.SphereLight.Define(stage, f"{mount_path}/SurvivorLight")
            light.CreateRadiusAttr(0.16)
            light.CreateIntensityAttr(3600.0)
            light.CreateColorAttr(Gf.Vec3f(0.95, 0.96, 1.0))
            UsdGeom.XformCommonAPI(light).SetTranslate(Gf.Vec3d(0.0, 0.0, 2.05))
            spawned.append((name, float(px), float(py), pose_key))
    return spawned


@dataclass
class PersonDetection3D:
    bbox_xyxy: Tuple[int, int, int, int]
    conf: float
    depth_m: float
    world_xyz: Optional[Tuple[float, float, float]]
    status_tag: str = "DETECT"   # "LOCK 2/4" | "REPORTED #1" | "PEER_IGNORED"
    victim_id: int = 0


class Yolo11PersonDetector:
    """Pure COCO class-0 ('person' ONLY) YOLO11n TorchScript detector with OpenCV HUD/box renderer."""

    def __init__(
        self,
        weights_path: Path,
        imgsz: int = 416,
        conf_thresh: float = 0.38,
        nms_iou: float = 0.45,
        use_cuda: bool = True,
    ) -> None:
        self.imgsz = int(imgsz)
        self.conf_thresh = float(conf_thresh)
        self.nms_iou = float(nms_iou)
        self.device = torch.device("cuda" if (use_cuda and torch.cuda.is_available()) else "cpu")
        self.model = torch.jit.load(str(weights_path), map_location=self.device).eval()
        # Warmup 1 pass so first live camera frame has zero JIT stall
        with torch.no_grad():
            dummy = torch.zeros((1, 3, self.imgsz, self.imgsz), dtype=torch.float32, device=self.device)
            _ = self.model(dummy)

    def _infer_single_rgb(self, rgb_bright: np.ndarray, conf_min: float) -> List[Tuple[List[float], float]]:
        h, w = rgb_bright.shape[:2]
        scale = min(self.imgsz / float(w), self.imgsz / float(h))
        nw, nh = int(round(w * scale)), int(round(h * scale))
        resized = cv2.resize(rgb_bright, (nw, nh), interpolation=cv2.INTER_LINEAR)

        canvas = np.full((self.imgsz, self.imgsz, 3), 114, dtype=np.uint8)
        dw = (self.imgsz - nw) // 2
        dh = (self.imgsz - nh) // 2
        canvas[dh:dh + nh, dw:dw + nw] = resized

        chw = np.ascontiguousarray(canvas.transpose(2, 0, 1), dtype=np.float32) / 255.0
        inp = torch.from_numpy(chw).unsqueeze(0).to(self.device)
        with torch.no_grad():
            pred = self.model(inp)
        out = pred[0] if isinstance(pred, (tuple, list)) else pred
        arr = out[0].detach().cpu().numpy()  # (84, N)

        # STRICTLY COCO CLASS 0 = 'person' ONLY (row index 4 = 4 box coords + class 0)!
        person_scores = arr[4, :]
        keep = np.nonzero(person_scores >= conf_min)[0]
        if len(keep) == 0:
            return []

        boxes_xywh = []
        boxes_xyxy = []
        scores = []
        for k in keep:
            cx, cy, bw, bh = float(arr[0, k]), float(arr[1, k]), float(arr[2, k]), float(arr[3, k])
            x0 = max(0.0, min(float(w - 1), (cx - 0.5 * bw - dw) / scale))
            y0 = max(0.0, min(float(h - 1), (cy - 0.5 * bh - dh) / scale))
            x1 = max(0.0, min(float(w - 1), (cx + 0.5 * bw - dw) / scale))
            y1 = max(0.0, min(float(h - 1), (cy + 0.5 * bh - dh) / scale))
            if (x1 - x0) < 10.0 or (y1 - y0) < 12.0:
                continue
            boxes_xywh.append([x0, y0, x1 - x0, y1 - y0])
            boxes_xyxy.append([x0, y0, x1, y1])
            scores.append(float(person_scores[k]))

        if not boxes_xywh:
            return []
        idxs = cv2.dnn.NMSBoxes(boxes_xywh, scores, conf_min, self.nms_iou)
        if idxs is None or len(idxs) == 0:
            return []
        flat_idxs = np.asarray(idxs).ravel().tolist()
        return [(boxes_xyxy[i], scores[i]) for i in flat_idxs]

    def detect_persons_with_3d(
        self,
        rgb_img: np.ndarray,
        depth_img: Optional[np.ndarray],
        cam_eye_w: np.ndarray,
        cam_right_w: np.ndarray,
        cam_up_w: np.ndarray,
        cam_fwd_w: np.ndarray,
        focal_mm: float,
        horiz_aperture_mm: float,
        peer_xy: Optional[Sequence[float]] = None,
        check_fallen_90deg: bool = True,
    ) -> List[PersonDetection3D]:
        """Run YOLO11n person-only detection + 3D depth unprojection + peer-Go2 rejection."""
        h, w = rgb_img.shape[:2]
        bright = cv2.LUT(rgb_img, GAMMA_LUT)
        raw_dets = self._infer_single_rgb(bright, self.conf_thresh)

        # If upright check found nobody, optionally check +-90 deg rotated views (high threshold 0.56)
        # so completely horizontal fallen medical staff/patients on the floor are also detected cleanly!
        if (not raw_dets) and check_fallen_90deg:
            for rot_code, unrot in (
                (cv2.ROTATE_90_CLOCKWISE, lambda b: [b[1], h - b[2], b[3], h - b[0]]),
                (cv2.ROTATE_90_COUNTERCLOCKWISE, lambda b: [w - b[3], b[0], w - b[1], b[2]]),
            ):
                r_img = cv2.rotate(bright, rot_code)
                for bx, sc in self._infer_single_rgb(r_img, max(0.56, self.conf_thresh + 0.16)):
                    ub = unrot(bx)
                    # Horizontal fallen person box is wider than tall
                    if (ub[2] - ub[0]) > 1.05 * (ub[3] - ub[1]):
                        raw_dets.append((ub, sc))
                if raw_dets:
                    break

        if not raw_dets:
            return []

        fx = float(w) * float(focal_mm) / float(horiz_aperture_mm)
        fy = fx
        cx_i = float(w) * 0.5
        cy_i = float(h) * 0.5

        out_dets: List[PersonDetection3D] = []
        for (x0f, y0f, x1f, y1f), conf in raw_dets:
            x0, y0, x1, y1 = int(round(x0f)), int(round(y0f)), int(round(x1f)), int(round(y1f))
            bw = max(1, x1 - x0)
            bh = max(1, y1 - y0)
            depth_m = -1.0
            world_xyz = None

            if depth_img is not None and getattr(depth_img, "ndim", 0) >= 2 and depth_img.shape[0] == h:
                d_2d = depth_img[:, :, 0] if depth_img.ndim == 3 else depth_img
                cx0 = max(0, int(round(x0 + 0.28 * bw)))
                cx1 = min(w, max(cx0 + 1, int(round(x1 - 0.28 * bw))))
                cy0 = max(0, int(round(y0 + 0.22 * bh)))
                cy1 = min(h, max(cy0 + 1, int(round(y1 - 0.22 * bh))))
                patch = d_2d[cy0:cy1, cx0:cx1]
                valid = patch[np.isfinite(patch) & (patch > 0.30) & (patch < 7.20)]
                if len(valid) >= 4:
                    depth_m = float(np.percentile(valid, 32))
                    u_px = 0.5 * (x0f + x1f)
                    v_px = 0.5 * (y0f + y1f)
                    x_cam = ((u_px - cx_i) / fx) * depth_m
                    y_cam_up = ((cy_i - v_px) / fy) * depth_m
                    pt_w = (
                        np.asarray(cam_eye_w, dtype=np.float64)
                        + depth_m * np.asarray(cam_fwd_w, dtype=np.float64)
                        + x_cam * np.asarray(cam_right_w, dtype=np.float64)
                        + y_cam_up * np.asarray(cam_up_w, dtype=np.float64)
                    )
                    # Reject false detections on the peer Go2 quadruped robot!
                    if peer_xy is not None:
                        if math.hypot(float(pt_w[0]) - float(peer_xy[0]), float(pt_w[1]) - float(peer_xy[1])) < 0.85:
                            continue
                    # Human torso/body in indoor 1st-floor hospital must lie within reasonable floor-to-head Z
                    if -0.15 <= float(pt_w[2]) <= 2.10:
                        world_xyz = (float(pt_w[0]), float(pt_w[1]), float(pt_w[2]))

            out_dets.append(
                PersonDetection3D(
                    bbox_xyxy=(x0, y0, x1, y1),
                    conf=float(conf),
                    depth_m=float(depth_m),
                    world_xyz=world_xyz,
                )
            )
        return out_dets


def annotate_person_detections_opencv(
    rgb_img: np.ndarray,
    detections: Sequence[PersonDetection3D],
) -> np.ndarray:
    """Render crisp OpenCV YOLO person boxes, corner reticles, confidence, 3D range & lock status onto RGB image."""
    for det in detections:
        x0, y0, x1, y1 = det.bbox_xyxy
        if det.status_tag.startswith("REPORTED") or det.status_tag.startswith("DELIVER"):
            color = (255, 196, 36)   # Gold-amber in RGB8
        else:
            color = (55, 255, 115)   # Bright lime-green in RGB8

        cv2.rectangle(rgb_img, (x0, y0), (x1, y1), color, 2)
        # Corner target brackets
        clen = max(5, min(12, (x1 - x0) // 4, (y1 - y0) // 4))
        for px, py, sx, sy in ((x0, y0, 1, 1), (x1, y0, -1, 1), (x0, y1, 1, -1), (x1, y1, -1, -1)):
            cv2.line(rgb_img, (px, py), (px + sx * clen, py), color, 2)
            cv2.line(rgb_img, (px, py), (px, py + sy * clen), color, 2)

        dist_str = f" {det.depth_m:.1f}m" if det.depth_m > 0.0 else ""
        tag_str = f" [{det.status_tag}]" if det.status_tag else ""
        label = f"PERSON {det.conf:.2f}{dist_str}{tag_str}"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.37, 1)
        lx0 = max(2, min(x0, rgb_img.shape[1] - tw - 8))
        ty_top = max(23, y0 - th - 6)
        cv2.rectangle(rgb_img, (lx0, ty_top), (min(rgb_img.shape[1] - 1, lx0 + tw + 6), ty_top + th + 5), (18, 22, 26), -1)
        cv2.putText(
            rgb_img,
            label,
            (lx0 + 3, ty_top + th + 2),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.37,
            color,
            1,
            cv2.LINE_AA,
        )
    return rgb_img


@dataclass
class VictimCluster:
    cid: int
    xs: List[float] = field(default_factory=list)
    ys: List[float] = field(default_factory=list)
    zs: List[float] = field(default_factory=list)
    confs: List[float] = field(default_factory=list)
    first_seen_t: float = 0.0
    last_seen_t: float = 0.0
    reported: bool = False
    reported_at_t: float = 0.0
    delivered: bool = False
    path_distance_m: float = 0.0
    standoff_xy: Tuple[float, float] = (0.0, 0.0)
    best_jpeg: bytes = b""

    @property
    def hits(self) -> int:
        return len(self.xs)

    @property
    def x(self) -> float:
        return float(np.median(self.xs)) if self.xs else 0.0

    @property
    def y(self) -> float:
        return float(np.median(self.ys)) if self.ys else 0.0

    @property
    def z(self) -> float:
        return float(np.median(self.zs)) if self.zs else 0.4

    @property
    def max_conf(self) -> float:
        return float(max(self.confs)) if self.confs else 0.0


class GazeLockVictimManager:
    """Manages multi-frame YOLO person confirmation, camera gaze-lock hold, UI reporting & Go2_2 dispatch queue.

    Camera Gaze Lock Rule (Item 3):
      - When an unreported person is detected within 6.2m, locks the detecting robot's camera gaze onto the
        person's 3D world position (stopping all sweeping/rotation!) for multi-frame estimation & reporting.
      - Keeps gaze steady for `post_report_hold_s` (1.0 s) after reporting, then unlocks and never re-locks
        onto already-reported victims so exploration continues smoothly!
    """

    def __init__(
        self,
        merge_radius_m: float = 1.85,
        confirm_hits: int = 4,
        min_lock_s: float = 1.0,
        lock_timeout_s: float = 1.1,
        post_report_hold_s: float = 1.0,
    ) -> None:
        self.merge_radius_m = float(merge_radius_m)
        self.confirm_hits = int(confirm_hits)
        self.min_lock_s = float(min_lock_s)
        self.lock_timeout_s = float(lock_timeout_s)
        self.post_report_hold_s = float(post_report_hold_s)

        self.clusters: List[VictimCluster] = []
        self._next_id = 1
        # Per-robot active camera lock target: robot_idx -> {"cid": int, "until_t": float, "hold_body": bool}
        self.active_locks: Dict[int, Optional[dict]] = {0: None, 1: None}
        self.dispatch_queue: deque[VictimCluster] = deque()
        self.active_delivery: Optional[VictimCluster] = None

    def reported_victims(self) -> List[VictimCluster]:
        return [c for c in self.clusters if c.reported]

    def _find_or_create_cluster(self, wx: float, wy: float, sim_t: float) -> VictimCluster:
        best_c = None
        best_d = self.merge_radius_m
        for c in self.clusters:
            d = math.hypot(c.x - wx, c.y - wy)
            if d <= best_d:
                best_d = d
                best_c = c
        if best_c is not None:
            return best_c
        c_new = VictimCluster(cid=self._next_id, first_seen_t=sim_t, last_seen_t=sim_t)
        self._next_id += 1
        self.clusters.append(c_new)
        return c_new

    def process_detections(
        self,
        robot_idx: int,
        robot_pos: np.ndarray,
        detections: List[PersonDetection3D],
        sim_t: float,
        pgrid_for_go2_2: Optional[dict],
        home_xy: Tuple[float, float],
        pgrid_for_go2_1: Optional[dict],
        allow_new_discovery: bool = True,
    ) -> List[VictimCluster]:
        """Update clusters, set camera gaze-lock state, and return any NEWLY confirmed/reported victims.

        Strict Scout-First Rule:
          - Only Scout Robot (Go2_1, allow_new_discovery=True) discovers, gaze-locks, and reports NEW survivors
            to trigger Supply Robot (Go2_2) dispatch!
          - Supply Robot (Go2_2, allow_new_discovery=False) still annotates reported/supplied survivors live in RViz2!
        """
        newly_reported: List[VictimCluster] = []
        rx, ry = float(robot_pos[0]), float(robot_pos[1])

        for det in detections:
            if det.world_xyz is None:
                det.status_tag = "2D_ONLY"
                continue
            wx, wy, wz = det.world_xyz
            dist_r = math.hypot(wx - rx, wy - ry)
            if dist_r > 6.4:
                det.status_tag = "FAR"
                continue

            if not allow_new_discovery:
                rep_cl = next(
                    (c for c in self.clusters if c.reported and math.hypot(c.x - wx, c.y - wy) <= self.merge_radius_m + 0.35),
                    None,
                )
                if rep_cl is not None:
                    det.victim_id = rep_cl.cid
                    if rep_cl.delivered:
                        det.status_tag = f"DELIVERED #{rep_cl.cid}"
                    elif self.active_delivery is not None and self.active_delivery.cid == rep_cl.cid:
                        det.status_tag = f"SUPPLY #{rep_cl.cid}"
                    else:
                        det.status_tag = f"REPORTED #{rep_cl.cid}"
                else:
                    det.status_tag = "AWAIT_SCOUT"
                continue

            cl = self._find_or_create_cluster(wx, wy, sim_t)
            cl.last_seen_t = sim_t
            if not cl.reported:
                cl.xs.append(wx)
                cl.ys.append(wy)
                cl.zs.append(wz)
                cl.confs.append(det.conf)

            if cl.reported:
                det.victim_id = cl.cid
                det.status_tag = f"DELIVERED #{cl.cid}" if cl.delivered else f"REPORTED #{cl.cid}"
                continue

            # Lock camera onto this unreported person so camera stops sweeping while estimating & reporting!
            self.active_locks[robot_idx] = {
                "cid": cl.cid,
                "last_seen_t": sim_t,
                "release_at_t": sim_t + self.lock_timeout_s,
                "hold_body": (robot_idx == 0 and cl.hits >= 2),
            }
            det.victim_id = cl.cid
            det.status_tag = f"LOCK {min(cl.hits, self.confirm_hits)}/{self.confirm_hits}"

            # Check multi-frame + minimum steady-gaze duration confirmation!
            if cl.hits >= self.confirm_hits and (sim_t - cl.first_seen_t) >= self.min_lock_s and cl.max_conf >= 0.40:
                cl.reported = True
                cl.reported_at_t = sim_t
                # Compute duplicate-removed shortest-path distance from Go2_1 start position!
                if pgrid_for_go2_1 is not None:
                    pts_d, _, ok_d = rec.plan_astar_doorway_aware(
                        pgrid_for_go2_1, home_xy, (cl.x, cl.y), snap_to_reachable=True, use_static_only=True
                    )
                    if ok_d and len(pts_d) >= 2:
                        cl.path_distance_m = sum(
                            math.hypot(pts_d[i + 1][0] - pts_d[i][0], pts_d[i + 1][1] - pts_d[i][1])
                            for i in range(len(pts_d) - 1)
                        )
                    else:
                        cl.path_distance_m = math.hypot(cl.x - home_xy[0], cl.y - home_xy[1])
                else:
                    cl.path_distance_m = math.hypot(cl.x - home_xy[0], cl.y - home_xy[1])

                cl.standoff_xy = compute_safe_victim_standoff_goal(
                    pgrid_for_go2_2 if pgrid_for_go2_2 is not None else pgrid_for_go2_1,
                    (cl.x, cl.y),
                    (rx, ry),
                    standoff_m=0.85,
                )
                det.status_tag = f"REPORTED #{cl.cid}"
                # Hold gaze steady for 1.0s post-report, then release automatically!
                self.active_locks[robot_idx] = {
                    "cid": cl.cid,
                    "last_seen_t": sim_t,
                    "release_at_t": sim_t + self.post_report_hold_s,
                    "hold_body": True,
                    "post_report": True,
                }
                self.dispatch_queue.append(cl)
                newly_reported.append(cl)

        return newly_reported

    def get_locked_target_for_robot(
        self, robot_idx: int, sim_t: float
    ) -> Tuple[Optional[Tuple[float, float, float]], str, bool]:
        """Return (target_xyz_or_None, gaze_label, should_hold_body) if robot's camera is currently locked on a person."""
        # During Go2_2 final delivery pause, keep Go2_2 looking steadily at the victim receiving supplies!
        if robot_idx == 1 and self.active_delivery is not None:
            vc = self.active_delivery
            z_aim = max(0.76, vc.z + 0.18) if vc.z >= 0.38 else max(0.25, vc.z)
            return (vc.x, vc.y, z_aim), f"SUPPLY:#{vc.cid}", False

        lk = self.active_locks.get(robot_idx)
        if lk is None:
            return None, "", False
        if sim_t > float(lk["release_at_t"]):
            self.active_locks[robot_idx] = None
            return None, "", False

        cid = int(lk["cid"])
        cl = next((c for c in self.clusters if c.cid == cid), None)
        if cl is None:
            self.active_locks[robot_idx] = None
            return None, "", False

        label = f"REPORTED:#{cid}" if cl.reported else f"LOCK_PERSON:#{cid}"
        z_aim = max(0.76, cl.z + 0.18) if cl.z >= 0.38 else max(0.25, cl.z)
        return (cl.x, cl.y, z_aim), label, bool(lk.get("hold_body", False))


def compute_safe_victim_standoff_goal(
    pgrid: Optional[dict],
    victim_xy: Tuple[float, float],
    observer_xy: Tuple[float, float],
    standoff_m: float = 0.85,
) -> Tuple[float, float]:
    """Compute a safe, spacious standoff point ~0.85m from victim (never on top of the victim or inside furniture)."""
    vx, vy = float(victim_xy[0]), float(victim_xy[1])
    ox, oy = float(observer_xy[0]), float(observer_xy[1])
    dx, dy = ox - vx, oy - vy
    d = math.hypot(dx, dy)
    if d > 0.15:
        cand = (vx + (dx / d) * standoff_m, vy + (dy / d) * standoff_m)
    else:
        cand = (vx - standoff_m, vy)

    if pgrid is None:
        return cand

    # Search annular ring [0.65m .. 1.65m] around victim on reachable free cells with comfortable clearance >= 0.40m
    ch, cw, cres = pgrid["ch"], pgrid["cw"], pgrid["cres"]
    vr, vc = rec.xy_to_cell(pgrid, (vx, vy))
    rad = int(math.ceil(1.75 / cres))
    edt = pgrid["edt_10"]
    blocked = pgrid["blocked_static"]
    free_10 = pgrid["free_10"]

    best_xy = None
    best_sc = 1e9
    for rr in range(max(0, vr - rad), min(ch, vr + rad + 1)):
        for cc in range(max(0, vc - rad), min(cw, vc + rad + 1)):
            if blocked[rr, cc] or (not free_10[rr, cc]):
                continue
            ev = float(edt[rr, cc])
            if ev < rec.GO2_INSCRIBED_CLEARANCE_M + 0.04:
                continue
            wx, wy = rec.cell_to_centered_xy(pgrid, rr, cc)
            dv = math.hypot(wx - vx, wy - vy)
            if dv < 0.58 or dv > 1.75:
                continue
            # Prefer ~0.85m standoff in the direction of observer with generous wall clearance
            d_cand = math.hypot(wx - cand[0], wy - cand[1])
            sc = abs(dv - standoff_m) * 2.0 + 0.45 * d_cand - 0.8 * min(ev, 0.9)
            if sc < best_sc:
                best_sc = sc
                best_xy = (wx, wy)

    if best_xy is not None:
        return best_xy
    return rec.project_goal_to_safe_cell(pgrid, cand, max_snap_radius_m=1.8, min_edt_m=0.38)


def compute_off_path_yield_pocket(
    pgrid: dict,
    scout_xy: Sequence[float],
    supply_xy: Sequence[float],
    supply_path: Sequence[Tuple[float, float]],
    supply_path_idx: int,
) -> Optional[Tuple[float, float]]:
    """Find closest safe pocket >= 1.05m OFF Go2_2's planned supply path (without crossing Go2_2!).

    Directly implements the Control UI / int4 `aside()` + `ares_mission/traffic.py` side-spot bottleneck
    prevention so Go2_1 steps cleanly out of doorways & corridors when Go2_2 approaches a reported victim.
    """
    sx, sy = float(scout_xy[0]), float(scout_xy[1])
    p2x, p2y = float(supply_xy[0]), float(supply_xy[1])
    sep = math.hypot(sx - p2x, sy - p2y)
    if sep > 4.0:
        return None

    rem_path = [(p2x, p2y)] + list(supply_path[max(0, supply_path_idx):max(0, supply_path_idx) + 45])
    if len(rem_path) < 2:
        return None

    # Check if Go2_1 is currently within 0.95m of Go2_2's upcoming path
    min_d_path = min(
        rec.point_to_segment_dist(sx, sy, rem_path[i][0], rem_path[i][1], rem_path[i + 1][0], rem_path[i + 1][1])
        for i in range(len(rem_path) - 1)
    )
    if min_d_path > 0.95 and sep > 1.85:
        return None

    ch, cw, cres = pgrid["ch"], pgrid["cw"], pgrid["cres"]
    edt = pgrid["edt_10"]
    blocked = pgrid["blocked_static"]
    sr, sc = rec.xy_to_cell(pgrid, (sx, sy))

    # Local BFS within 3.6m around Go2_1 that avoids stepping within 0.75m of Go2_2
    max_rad = int(math.ceil(3.6 / cres))
    visited = set([(sr, sc)])
    q = deque([(sr, sc)])
    while q:
        cr, cc = q.popleft()
        wx, wy = rec.cell_to_centered_xy(pgrid, cr, cc)
        if float(edt[cr, cc]) >= 0.42 and math.hypot(wx - p2x, wy - p2y) >= 1.15:
            d_p = min(
                rec.point_to_segment_dist(wx, wy, rem_path[i][0], rem_path[i][1], rem_path[i + 1][0], rem_path[i + 1][1])
                for i in range(len(rem_path) - 1)
            )
            if d_p >= 1.05:
                return (wx, wy)
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = cr + dr, cc + dc
            if (nr, nc) in visited or abs(nr - sr) > max_rad or abs(nc - sc) > max_rad:
                continue
            if not (0 <= nr < ch and 0 <= nc < cw):
                continue
            if blocked[nr, nc]:
                continue
            nwx, nwy = rec.cell_to_centered_xy(pgrid, nr, nc)
            # Never cross closer than 0.75m to Go2_2 while retreating!
            if math.hypot(nwx - p2x, nwy - p2y) < 0.75 and math.hypot(nwx - sx, nwy - sy) > 0.30:
                continue
            visited.add((nr, nc))
            q.append((nr, nc))
    return None


def compute_corridor_staging_pocket(
    pgrid: Optional[dict],
    pos_xy: Sequence[float],
    peer_xy: Optional[Sequence[float]] = None,
    min_edt_m: float = 1.02,
) -> Optional[Tuple[float, float]]:
    """After Go2_2 finishes delivering supplies inside a narrow room/doorway (EDT < 0.88m), find a nearby
    spacious hallway/lobby staging spot (EDT >= 1.02m) so Go2_2 vacates the room doorway cleanly!
    """
    if pgrid is None:
        return None
    px, py = float(pos_xy[0]), float(pos_xy[1])
    ch, cw, cres = pgrid["ch"], pgrid["cw"], pgrid["cres"]
    edt = pgrid["edt_10"]
    blocked = pgrid["blocked_static"]
    free_10 = pgrid["free_10"]
    sr, sc = rec.xy_to_cell(pgrid, (px, py))
    if float(edt[sr, sc]) >= 0.90:
        return None

    max_rad = int(math.ceil(5.2 / cres))
    visited = set([(sr, sc)])
    q = deque([(sr, sc)])
    while q:
        cr, cc = q.popleft()
        wx, wy = rec.cell_to_centered_xy(pgrid, cr, cc)
        if free_10[cr, cc] and float(edt[cr, cc]) >= min_edt_m:
            if peer_xy is None or math.hypot(wx - float(peer_xy[0]), wy - float(peer_xy[1])) >= 1.25:
                if math.hypot(wx - px, wy - py) >= 1.20:
                    return (wx, wy)
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = cr + dr, cc + dc
            if (nr, nc) in visited or abs(nr - sr) > max_rad or abs(nc - sc) > max_rad:
                continue
            if not (0 <= nr < ch and 0 <= nc < cw):
                continue
            if blocked[nr, nc]:
                continue
            visited.add((nr, nc))
            q.append((nr, nc))
    return None
