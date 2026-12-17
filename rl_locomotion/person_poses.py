"""Static UsdSkel pose baker for NVIDIA hospital survivor characters (F_Business_02.usd).

Applies anatomical poses ("stand" = relaxed standing with lowered arms, "sit" = sitting on
the floor with knees bent and arms resting naturally) by:
  1. Composing character-frame rotations (+X=Left, +Y=Up, +Z=Forward in rest Hip space)
     onto the skeleton's rest transforms.
  2. Computing exact Linear Blend Skinning (LBS) via UsdSkel.Cache / SkinningQuery.
  3. Baking the deformed points & recomputed smooth vertex normals directly into each
     UsdGeom.Mesh and detaching live skinning so BOTH RTX rendering AND thermal_flow.py's
     static USD mesh sampler see the exact posed survivor (no T-pose ghost in thermal).
  4. Grounding the baked character so its lowest vertex touches z = 0.0 cleanly.
"""
from __future__ import annotations

import math
from typing import Dict, List, Sequence, Tuple

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdSkel, Vt


# Character-frame axis definitions (in Hip rest frame: +X=Left, +Y=Up, +Z=Forward)
_AXES = {
    "x": Gf.Vec3d(1.0, 0.0, 0.0),
    "y": Gf.Vec3d(0.0, 1.0, 0.0),
    "z": Gf.Vec3d(0.0, 0.0, 1.0),
}

# Pose presets: joint short name -> list of (axis_in_char_frame, degrees) applied in order.
# Right-hand rule in character frame (+X=Left, +Y=Up, +Z=Forward):
#   +X rotates +Y (Up) -> +Z (Forward), and -Y (Down) -> -Z (Back)
#   -X rotates -Y (Down) -> +Z (Forward) [thigh flexion forward]
#   +Y rotates +Z (Forward) -> +X (Left) [turn/splay left]
#   +Z rotates +X (Left) -> +Y (Up), and -X (Right) -> -Y (Down) [lower right arm]
#   -Z rotates +X (Left) -> -Y (Down) [lower left arm]
POSE_PRESETS: Dict[str, Dict[str, List[Tuple[str, float]]]] = {
    "stand": {
        # Natural relaxed standing: arms resting comfortably along sides, subtle elbow curve
        "Spine01": [("x", 2.0)],
        "Head": [("x", 2.0)],
        "L_Clavicle": [("z", -10.0)],
        "L_Upperarm": [("z", -73.0), ("y", -5.0)],
        "L_Forearm": [("y", -14.0)],
        "L_Hand": [("z", -6.0)],
        "R_Clavicle": [("z", 10.0)],
        "R_Upperarm": [("z", 73.0), ("y", 5.0)],
        "R_Forearm": [("y", 14.0)],
        "R_Hand": [("z", 6.0)],
        # Slight relaxed stance width & knee softness
        "L_Thigh": [("z", 2.5), ("x", -2.0)],
        "L_Calf": [("x", 3.0)],
        "R_Thigh": [("z", -2.5), ("x", -2.0)],
        "R_Calf": [("x", 3.0)],
    },
    "sit": {
        # Sitting directly on the floor: buttocks AND heels both rest cleanly on z=0,
        # knees comfortably bent, head looking forward (clearly visible to camera/YOLO),
        # forearms/hands resting naturally forward near knees/thighs.
        "Pelvis": [("x", -10.0)],
        "L_Thigh": [("x", -126.0), ("y", 18.0), ("z", 8.0)],
        "L_Calf": [("x", 76.0)],
        "L_Foot": [("x", 18.0)],
        "R_Thigh": [("x", -126.0), ("y", -18.0), ("z", -8.0)],
        "R_Calf": [("x", 76.0)],
        "R_Foot": [("x", 18.0)],
        "Waist": [("x", 5.0)],
        "Spine01": [("x", 6.0)],
        "Spine02": [("x", 4.0)],
        "NeckTwist01": [("x", -4.0)],
        "Head": [("x", -8.0)],
        "L_Clavicle": [("z", -8.0), ("y", -6.0)],
        "L_Upperarm": [("z", -52.0), ("y", -28.0)],
        "L_Forearm": [("y", -52.0)],
        "L_Hand": [("z", -6.0)],
        "R_Clavicle": [("z", 8.0), ("y", 6.0)],
        "R_Upperarm": [("z", 52.0), ("y", 28.0)],
        "R_Forearm": [("y", 52.0)],
        "R_Hand": [("z", 6.0)],
    },
    "sit_wall": {
        # Seated on floor leaning back slightly against a corridor wall, legs resting flat on floor
        "Pelvis": [("x", -14.0)],
        "L_Thigh": [("x", -78.0), ("y", 14.0), ("z", 4.0)],
        "L_Calf": [("x", 8.0)],
        "L_Foot": [("x", 22.0)],
        "R_Thigh": [("x", -78.0), ("y", -14.0), ("z", -4.0)],
        "R_Calf": [("x", 8.0)],
        "R_Foot": [("x", 22.0)],
        "Waist": [("x", -2.0)],
        "Spine01": [("x", -3.0)],
        "Spine02": [("x", -2.0)],
        "NeckTwist01": [("x", 4.0)],
        "Head": [("x", 6.0)],
        "L_Clavicle": [("z", -10.0)],
        "L_Upperarm": [("z", -62.0), ("y", -16.0)],
        "L_Forearm": [("y", -44.0)],
        "L_Hand": [("z", -8.0)],
        "R_Clavicle": [("z", 10.0)],
        "R_Upperarm": [("z", 62.0), ("y", 16.0)],
        "R_Forearm": [("y", 44.0)],
        "R_Hand": [("z", 8.0)],
    },
    "crouch": {
        # Smoke-avoidance / injured one-knee-down crouch: left knee on floor, right foot planted,
        # torso leaning slightly forward, head up looking toward approaching rescuer
        "Pelvis": [("x", 4.0)],
        "L_Thigh": [("x", -10.0), ("y", 8.0), ("z", 4.0)],
        "L_Calf": [("x", 102.0)],
        "L_Foot": [("x", 50.0)],
        "R_Thigh": [("x", -98.0), ("y", -12.0), ("z", -4.0)],
        "R_Calf": [("x", 94.0)],
        "R_Foot": [("x", 4.0)],
        "Waist": [("x", 6.0)],
        "Spine01": [("x", 8.0)],
        "Spine02": [("x", 6.0)],
        "NeckTwist01": [("x", -8.0)],
        "Head": [("x", -12.0)],
        "L_Clavicle": [("z", -10.0)],
        "L_Upperarm": [("z", -62.0), ("y", -18.0)],
        "L_Forearm": [("y", -36.0)],
        "L_Hand": [("z", -8.0)],
        "R_Clavicle": [("z", 8.0), ("y", 6.0)],
        "R_Upperarm": [("z", 54.0), ("y", 26.0)],
        "R_Forearm": [("y", 52.0)],
        "R_Hand": [("z", 6.0)],
    },
    "stand_wave": {
        # Natural standing posture with right arm raised signaling/waving for rescue
        "Spine01": [("x", 1.0)],
        "Head": [("x", 1.0)],
        "L_Clavicle": [("z", -10.0)],
        "L_Upperarm": [("z", -73.0), ("y", -5.0)],
        "L_Forearm": [("y", -14.0)],
        "L_Hand": [("z", -6.0)],
        "R_Clavicle": [("z", -12.0)],
        "R_Upperarm": [("z", -22.0), ("y", 18.0)],
        "R_Forearm": [("z", -62.0), ("y", 18.0)],
        "R_Hand": [("z", -8.0)],
        "L_Thigh": [("z", 3.0), ("x", -2.0)],
        "L_Calf": [("x", 3.0)],
        "R_Thigh": [("z", -3.0), ("x", -2.0)],
        "R_Calf": [("x", 3.0)],
    },
}


def _find_skel_root_and_skeleton(root_prim: Usd.Prim):
    skel_root = None
    skeleton = None
    for prim in Usd.PrimRange(root_prim):
        if skel_root is None and prim.IsA(UsdSkel.Root):
            skel_root = UsdSkel.Root(prim)
        if skeleton is None and prim.IsA(UsdSkel.Skeleton):
            skeleton = UsdSkel.Skeleton(prim)
        if skel_root and skeleton:
            break
    return skel_root, skeleton


def _recompute_vertex_normals(points_np: np.ndarray, counts_np: np.ndarray, indices_np: np.ndarray) -> np.ndarray:
    """Fast area-weighted smooth vertex normals for triangle/quad meshes."""
    n_pts = len(points_np)
    vnorm = np.zeros((n_pts, 3), dtype=np.float64)
    if len(counts_np) == 0 or len(indices_np) == 0:
        return np.tile(np.array([0.0, 0.0, 1.0], dtype=np.float32), (n_pts, 1))

    # Fan-triangulate faces (handles tris and quads cleanly)
    starts = np.cumsum(counts_np) - counts_np
    tri_list = []
    max_c = int(counts_np.max())
    for k in range(1, max_c - 1):
        mask = counts_np > (k + 1)
        s = starts[mask]
        tri_list.append(np.stack([indices_np[s], indices_np[s + k], indices_np[s + k + 1]], axis=1))
    if not tri_list:
        return np.tile(np.array([0.0, 0.0, 1.0], dtype=np.float32), (n_pts, 1))
    tris = np.concatenate(tri_list, axis=0)

    p0 = points_np[tris[:, 0]]
    p1 = points_np[tris[:, 1]]
    p2 = points_np[tris[:, 2]]
    fn = np.cross(p1 - p0, p2 - p0)
    np.add.at(vnorm, tris[:, 0], fn)
    np.add.at(vnorm, tris[:, 1], fn)
    np.add.at(vnorm, tris[:, 2], fn)

    lens = np.linalg.norm(vnorm, axis=1, keepdims=True)
    vnorm = np.divide(vnorm, np.where(lens > 1e-9, lens, 1.0))
    return vnorm.astype(np.float32)


def _compute_posed_skinning_xforms(
    skel: UsdSkel.Skeleton,
    joint_rotations: Dict[str, Sequence[Tuple[str, float]]],
) -> Tuple[Vt.Matrix4dArray, Gf.Matrix4d]:
    """Compute UsdSkel skinning transforms (in skeleton space) for given character-frame joint deltas."""
    joints = list(skel.GetJointsAttr().Get() or [])
    topo = UsdSkel.Topology(joints)
    rest_local = list(skel.GetRestTransformsAttr().Get() or [])
    bind_world = list(skel.GetBindTransformsAttr().Get() or [])
    n = len(joints)
    if n == 0 or len(rest_local) != n or len(bind_world) != n:
        raise RuntimeError(f"Invalid skeleton data on {skel.GetPath()}: n={n}")

    # Compute rest world transforms in skeleton space (row-vector convention: child_world = child_local * parent_world)
    rest_world: List[Gf.Matrix4d] = [Gf.Matrix4d(1.0)] * n
    for i in range(n):
        p = topo.GetParent(i)
        rest_world[i] = rest_local[i] if p < 0 else (rest_local[i] * rest_world[p])

    # Identify Hip rest rotation to define canonical character frame (+X=Left, +Y=Up, +Z=Forward)
    hip_idx = next((i for i, j in enumerate(joints) if j.split("/")[-1] == "Hip"), 1 if n > 1 else 0)
    hip_rot = rest_world[hip_idx].ExtractRotationMatrix()  # maps Hip-frame vectors -> Skel-space vectors

    # Build posed local transforms
    posed_local = list(rest_local)
    for i, jpath in enumerate(joints):
        short = jpath.split("/")[-1]
        ops = joint_rotations.get(short)
        if not ops:
            continue

        # Build total rotation in skeleton space from canonical character-frame axis-angle ops.
        # In row-vector Gf convention, v_new = v * R_skel.
        r_skel = Gf.Matrix3d(1.0)
        for axis_name, deg in ops:
            axis_char = _AXES[axis_name.lower()]
            # Transform canonical char-frame axis into skeleton space (row-vector: v * M)
            axis_skel = axis_char * hip_rot
            r_op = Gf.Matrix3d(Gf.Rotation(axis_skel, float(deg)))
            r_skel = r_skel * r_op

        # Conjugate r_skel into joint i's rest orientation frame so the joint rotates in-place around its origin.
        # For a point p in joint local coords: p_skel_rel = p * R_joint_rest -> rotated = p * R_joint_rest * r_skel
        # -> back to local = p * (R_joint_rest * r_skel * R_joint_rest^T) = p * delta_local
        # And new local transform M_posed = delta_local * M_rest_local (pure rotation applied before rest translation).
        r_j = rest_world[i].ExtractRotationMatrix()
        delta_rot3 = r_j * r_skel * r_j.GetTranspose()
        delta_mat4 = Gf.Matrix4d(1.0)
        delta_mat4.SetRotateOnly(delta_rot3.ExtractRotation())
        posed_local[i] = delta_mat4 * rest_local[i]

    # Forward kinematics in skeleton space
    posed_world: List[Gf.Matrix4d] = [Gf.Matrix4d(1.0)] * n
    for i in range(n):
        p = topo.GetParent(i)
        posed_world[i] = posed_local[i] if p < 0 else (posed_local[i] * posed_world[p])

    # Skinning matrix S_i = inv(bind_world[i]) * posed_world[i]
    skin_xforms = Vt.Matrix4dArray(n)
    for i in range(n):
        skin_xforms[i] = bind_world[i].GetInverse() * posed_world[i]

    return skin_xforms, posed_world[hip_idx]


def apply_person_pose(stage: Usd.Stage, char_prim_path: str, pose: str = "stand", ground_z: float = 0.0) -> bool:
    """Apply and bake a named pose ('stand' or 'sit') onto a spawned survivor Character prim.

    Returns True if applied successfully, False if pose is unknown or skeleton not found.
    """
    pose_key = pose.strip().lower()
    if pose_key not in POSE_PRESETS:
        return False

    char_prim = stage.GetPrimAtPath(char_prim_path)
    if not char_prim or not char_prim.IsValid():
        return False

    skel_root, skeleton = _find_skel_root_and_skeleton(char_prim)
    if skel_root is None or skeleton is None:
        return False

    skel_cache = UsdSkel.Cache()
    skel_cache.Populate(skel_root, Usd.TraverseInstanceProxies())
    skel_query = skel_cache.GetSkelQuery(skeleton)
    if not skel_query:
        return False

    skin_xforms, _ = _compute_posed_skinning_xforms(skeleton, POSE_PRESETS[pose_key])

    # Collect all skinned meshes under SkelRoot, compute baked points, and find lowest world Z
    xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    baked_meshes = []
    min_world_z = float("inf")

    for prim in Usd.PrimRange(skel_root.GetPrim()):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(prim)
        pts_attr = mesh.GetPointsAttr()
        raw_pts = pts_attr.Get()
        if not raw_pts:
            continue

        sq = skel_cache.GetSkinningQuery(prim)
        if sq and sq.HasJointInfluences():
            # Map skeleton-order skinning transforms to mesh's joint order if needed
            mapper = sq.GetMapper()
            if mapper:
                mesh_xforms = mapper.RemapTransforms(skin_xforms, Vt.Matrix4dArray())
            else:
                mesh_xforms = skin_xforms
            geom_bind = sq.GetGeomBindTransform()
            joint_indices, joint_weights = sq.ComputeVaryingJointInfluences(len(raw_pts))
            # Perform exact Linear Blend Skinning in numpy (avoids pxr VtArray by-value copy bug)
            n_inf = int(sq.GetNumInfluencesPerComponent())
            pts_raw = np.asarray(raw_pts, dtype=np.float64)
            gb = np.asarray(geom_bind, dtype=np.float64)
            # Apply geomBindTransform first (row-vector convention: p_bind = p_raw @ gb[:3,:3] + gb[3,:3])
            p_bind = pts_raw @ gb[:3, :3] + gb[3, :3]
            p_bind_h = np.concatenate([p_bind, np.ones((len(p_bind), 1), dtype=np.float64)], axis=1)
            xforms_np = np.asarray(mesh_xforms, dtype=np.float64)  # (J, 4, 4)
            idx_np = np.asarray(joint_indices, dtype=np.int64).reshape(len(pts_raw), n_inf)
            w_np = np.asarray(joint_weights, dtype=np.float64).reshape(len(pts_raw), n_inf)
            # Normalize weights defensively
            w_sum = w_np.sum(axis=1, keepdims=True)
            w_np = np.divide(w_np, np.where(w_sum > 1e-8, w_sum, 1.0))
            # Blended transform per vertex: sum_k w_k * M[idx_k]
            out_h = np.zeros((len(pts_raw), 4), dtype=np.float64)
            for k in range(n_inf):
                mk = xforms_np[idx_np[:, k]]  # (V, 4, 4)
                wk = w_np[:, k : k + 1]       # (V, 1)
                out_h += wk * np.einsum("vi,vij->vj", p_bind_h, mk)
            # Map back to mesh local space via inv(geomBindTransform)
            gb_inv = np.linalg.inv(gb)
            pts_np = (out_h @ gb_inv)[:, :3]
        else:
            pts_np = np.asarray(raw_pts, dtype=np.float64)

        l2w = np.asarray(xform_cache.GetLocalToWorldTransform(prim), dtype=np.float64)
        world_pts = pts_np @ l2w[:3, :3] + l2w[3, :3]
        if len(world_pts) > 0:
            # Use 0.2nd percentile to ignore isolated eyelash/stray vertices if any, or pure min
            z_lo = float(np.percentile(world_pts[:, 2], 0.1))
            if z_lo < min_world_z:
                min_world_z = z_lo

        baked_meshes.append((prim, mesh, pts_np))

    if not baked_meshes:
        return False

    # Write baked points + smooth recomputed normals, and detach UsdSkelBinding so Hydra doesn't re-skin
    for prim, mesh, pts_np in baked_meshes:
        mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(pts_np.astype(np.float32)))

        # Update extent so frustum culling & bounding boxes match the seated/standing silhouette
        bmin = pts_np.min(axis=0).tolist()
        bmax = pts_np.max(axis=0).tolist()
        mesh.GetExtentAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*bmin), Gf.Vec3f(*bmax)]))

        # Recompute smooth normals if vertex-interpolated, otherwise clear stale T-pose normals
        norm_attr = mesh.GetNormalsAttr()
        if norm_attr and norm_attr.HasAuthoredValue():
            interp = mesh.GetNormalsInterpolation()
            counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get() or [], dtype=np.int64)
            indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get() or [], dtype=np.int64)
            if interp == UsdGeom.Tokens.vertex and len(counts) > 0:
                vnorm = _recompute_vertex_normals(pts_np, counts, indices)
                norm_attr.Set(Vt.Vec3fArray.FromNumpy(vnorm))
            elif interp == UsdGeom.Tokens.faceVarying and len(counts) > 0:
                vnorm = _recompute_vertex_normals(pts_np, counts, indices)
                norm_attr.Set(Vt.Vec3fArray.FromNumpy(vnorm[indices]))

        # Detach skinning relationship on this mesh so RTX renders baked points directly without double-skinning
        binding = UsdSkel.BindingAPI(prim)
        skel_rel = binding.GetSkeletonRel()
        if skel_rel:
            skel_rel.SetTargets([])
        anim_rel = binding.GetAnimationSourceRel()
        if anim_rel:
            anim_rel.SetTargets([])

    # Also detach animation/skeleton on SkelRoot / Skeleton if authored
    skel_binding = UsdSkel.BindingAPI(skeleton.GetPrim())
    if skel_binding.GetAnimationSourceRel():
        skel_binding.GetAnimationSourceRel().SetTargets([])

    # Ground the Character prim cleanly onto z = ground_z
    if math.isfinite(min_world_z):
        dz = float(ground_z) - min_world_z
        if abs(dz) > 1e-4:
            ch_xf = UsdGeom.Xformable(char_prim)
            old_ops = list(ch_xf.GetOrderedXformOps())
            t_op = ch_xf.AddTranslateOp(opSuffix="poseGround")
            t_op.Set(Gf.Vec3d(0.0, 0.0, dz))
            ch_xf.SetXformOpOrder([t_op, *old_ops])

    return True
