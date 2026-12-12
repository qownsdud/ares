"""PoC-01: Patched hospital.usd + 200Hz Physics / 50Hz Batched RL + Dual Go2 (/go2_1, /go2_2) ROS 2 Jazzy Bridge.

Launched via:
  ARES_BRIDGE_SCRIPT=/home/qownsdud/ares/poc/poc_01_sim_dual_go2.py \
  ARES_ROS_DOMAIN_ID=151 \
  /home/qownsdud/ares/isaacpjt/scripts/run_bridge.sh --headless
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

POC_DIR = Path(__file__).resolve().parent
REPO_DIR = POC_DIR.parent
SCRIPTS_DIR = REPO_DIR / "isaacpjt" / "scripts"
sys.path.insert(0, str(POC_DIR))
sys.path.insert(0, str(SCRIPTS_DIR))

ap = argparse.ArgumentParser()
ap.add_argument("--headless", action="store_true")
ap.add_argument("--max-sim-s", type=float, default=75.0)
ap.add_argument("--policy", default=str(POC_DIR / "policies" / "nvidia_rough.pt"))
ap.add_argument("--spawns", default="-2.5,3.65,3.14159;-24.0,9.90,0.0")
ap.add_argument("--out-sim-json", default=str(POC_DIR / "results" / "poc_01_sim_side.json"))
ARGS, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": ARGS.headless})

import carb.settings  # noqa: E402
import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
import omni.usd  # noqa: E402
import torch  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.rotations import quat_to_rot_matrix  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from pxr import Usd, UsdGeom, UsdPhysics  # noqa: E402

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import rclpy  # noqa: E402
from geometry_msgs.msg import TransformStamped, Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402
from std_msgs.msg import Empty  # noqa: E402
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster  # noqa: E402

import friction_utils  # noqa: E402
import hospital_patch  # noqa: E402
import physx_match  # noqa: E402
from go2_bridge_core import CmdVelHolder  # noqa: E402
from go2_multi_core import (  # noqa: E402
    TRAIN_DAMPING,
    TRAIN_EFFORT_LIMIT,
    TRAIN_SATURATION_EFFORT,
    TRAIN_STIFFNESS,
    TRAIN_VELOCITY_LIMIT,
    dc_motor_effort,
    is_own_body,
    parse_spawns,
    per_joint,
    sim_stamp,
)

POLICY_JOINT_ORDER = [
    "FL_hip_joint", "FR_hip_joint", "RL_hip_joint", "RR_hip_joint",
    "FL_thigh_joint", "FR_thigh_joint", "RL_thigh_joint", "RR_thigh_joint",
    "FL_calf_joint", "FR_calf_joint", "RL_calf_joint", "RR_calf_joint",
]
DEFAULT_POS_BY_NAME = {
    "FL_hip_joint": 0.1, "RL_hip_joint": 0.1, "FR_hip_joint": -0.1, "RR_hip_joint": -0.1,
    "FL_thigh_joint": 0.8, "FR_thigh_joint": 0.8, "RL_thigh_joint": 1.0, "RR_thigh_joint": 1.0,
    "FL_calf_joint": -1.5, "FR_calf_joint": -1.5, "RL_calf_joint": -1.5, "RR_calf_joint": -1.5,
}
ACTION_SCALE = 0.25
GX = np.round(np.arange(-0.8, 0.8001, 0.1), 4)
GY = np.round(np.arange(-0.5, 0.5001, 0.1), 4)


def raycast_height_scan(scene_query, pos, yaw, own_prim: str) -> np.ndarray:
    cy, sy = math.cos(yaw), math.sin(yaw)
    bx, by, bz = float(pos[0]), float(pos[1]), float(pos[2])
    out = np.empty(187, dtype=np.float32)
    idx = 0
    start_z = bz + 0.24
    for dy in GY:
        for dx in GX:
            wx = bx + cy * dx - sy * dy
            wy = by + sy * dx + cy * dy
            z_cur = start_z
            hit_z = 0.0
            for _ in range(4):
                hit = scene_query.raycast_closest((wx, wy, z_cur), (0.0, 0.0, -1.0), 2.5)
                if not hit["hit"]:
                    hit_z = 0.0
                    break
                if is_own_body(hit.get("collision", ""), own_prim):
                    z_cur = float(hit["position"][2]) - 0.02
                    continue
                hit_z = float(hit["position"][2])
                break
            out[idx] = float(np.clip(bz - hit_z - 0.5, -1.0, 1.0))
            idx += 1
    return out


def clear_near_spawns(stage, spawn_xy, radius: float = 1.4):
    xf = UsdGeom.XformCache()
    to_rm = []
    for root_p in ("/World/Disaster/OverturnedProps", "/World/Disaster/Collapse", "/World/Disaster/Chunks"):
        root = stage.GetPrimAtPath(root_p)
        if not root:
            continue
        for ch in list(root.GetChildren()):
            t = xf.GetLocalToWorldTransform(ch).ExtractTranslation()
            if any(math.hypot(float(t[0]) - sx, float(t[1]) - sy) < radius for sx, sy in spawn_xy):
                to_rm.append(ch.GetPath())
    for p in to_rm:
        stage.RemovePrim(p)
    return len(to_rm)


def main():
    torch.set_num_threads(2)
    carb.settings.get_settings().set("/rtx/flow/enabled", False)

    hospital_usd = str(REPO_DIR / "isaacpjt" / "scenes" / "hospital_fire_disaster.usd")
    ctx = omni.usd.get_context()
    ctx.open_stage(hospital_usd)
    for _ in range(5):
        simulation_app.update()
    carb.settings.get_settings().set("/rtx/flow/enabled", False)
    stage = ctx.get_stage()

    patch_info = hospital_patch.apply_all_hospital_patches(stage, floor_z=0.0, fix_spine=True)
    spawns = parse_spawns(ARGS.spawns, 2)
    cleared = clear_near_spawns(stage, [(s[0], s[1]) for s in spawns])
    print(f"[PoC-01] Cleared {cleared} debris prims around spawn zones", flush=True)

    physics_dt = 1.0 / 200.0
    rendering_dt = 1.0 / 50.0
    world = World(stage_units_in_meters=1.0, physics_dt=physics_dt, rendering_dt=rendering_dt)

    go2_usd = (
        "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
        "Assets/Isaac/6.1/Isaac/IsaacLab/Robots/Unitree/Go2/go2.usd"
    )
    print(f"[PoC-01] Go2 asset: {go2_usd}", flush=True)

    names = ["go2_1", "go2_2"]
    units = []
    for i, (ns, sp) in enumerate(zip(names, spawns)):
        prim_path = f"/World/Go2_{i+1}"
        add_reference_to_stage(go2_usd, prim_path)
        pos = np.array([sp[0], sp[1], 0.44], dtype=np.float32)
        quat = np.array([math.cos(sp[2] * 0.5), 0.0, 0.0, math.sin(sp[2] * 0.5)], dtype=np.float32)
        art = SingleArticulation(prim_path=prim_path, name=ns, position=pos, orientation=quat)
        world.scene.add(art)
        units.append({
            "ns": ns,
            "prim": prim_path,
            "robot": art,
            "spawn_pos": pos,
            "spawn_quat": quat,
            "holder": CmdVelHolder(limit=1.0, timeout=0.5),
            "last_action": np.zeros(12, dtype=np.float32),
            "falls": 0,
            "min_z": 99.0,
        })

    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.RevoluteJoint) and any(is_own_body(str(prim.GetPath()), u["prim"]) for u in units):
            drv = UsdPhysics.DriveAPI.Get(prim, "angular")
            if drv:
                drv.CreateTypeAttr("force")

    for u in units:
        friction_utils.apply_train_friction(
            stage, u["prim"], static=0.8, dynamic=0.6,
            material_path=f"/World/PhysicsMaterials/foot_{u['ns']}", foot_only=True
        )

    scene_path = world.get_physics_context().prim_path
    match_items = physx_match.parse_items("ext_forces,damping,depenetration,solver")
    physx_match.apply_scene(stage, scene_path, match_items)
    for u in units:
        physx_match.apply_robot(stage, u["prim"], match_items)

    world.reset()

    for u in units:
        art = u["robot"]
        dofs = list(art.dof_names)
        u["sim_to_pol"] = np.array([dofs.index(n) for n in POLICY_JOINT_ORDER], dtype=np.int64)
        u["pol_to_sim"] = np.array([POLICY_JOINT_ORDER.index(n) for n in dofs], dtype=np.int64)
        u["default_pol"] = np.array([DEFAULT_POS_BY_NAME[n] for n in POLICY_JOINT_ORDER], dtype=np.float32)
        u["default_sim"] = u["default_pol"][u["pol_to_sim"]]
        u["effort_sim"] = np.array(per_joint(TRAIN_EFFORT_LIMIT, dofs), dtype=np.float32)
        u["sat_sim"] = np.array(per_joint(TRAIN_SATURATION_EFFORT, dofs), dtype=np.float64)
        u["vlim_sim"] = np.array(per_joint(TRAIN_VELOCITY_LIMIT, dofs), dtype=np.float64)
        u["target_sim"] = u["default_sim"].copy()

    def init_unit_pose_and_gains(u):
        art = u["robot"]
        ctrl = art.get_articulation_controller()
        ctrl.set_gains(kps=np.zeros(12, dtype=np.float32), kds=np.zeros(12, dtype=np.float32))
        ctrl.set_max_efforts(u["effort_sim"])
        art.set_world_pose(position=u["spawn_pos"], orientation=u["spawn_quat"])
        art.set_linear_velocity(np.zeros(3, dtype=np.float32))
        art.set_angular_velocity(np.zeros(3, dtype=np.float32))
        art.set_joint_positions(u["default_sim"])
        art.set_joint_velocities(np.zeros(12, dtype=np.float32))
        u["last_action"].fill(0.0)
        u["target_sim"] = u["default_sim"].copy()

    policy = torch.jit.load(ARGS.policy, map_location="cpu")
    policy.eval()
    scene_query = omni.physx.get_physx_scene_query_interface()

    # ROS 2 setup
    rclpy.init()
    node = rclpy.create_node("ares_poc01_sim_bridge")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    clock_pub = node.create_publisher(Clock, "/clock", 10)
    tf_pub = TransformBroadcaster(node)
    tf_static_pub = StaticTransformBroadcaster(node)

    static_tfs = []
    odom_pubs = {}
    imu_pubs = {}
    sim_state = {"time": 0.0, "step": 0, "shutdown": False, "first": True}

    for u in units:
        ns = u["ns"]
        odom_pubs[ns] = node.create_publisher(Odometry, f"/{ns}/odom", 10)
        imu_pubs[ns] = node.create_publisher(Imu, f"/{ns}/imu", 10)

        def make_cmd_cb(unit):
            def _cb(msg: Twist):
                unit["holder"].on_cmd(sim_state["time"], msg.linear.x, msg.linear.y, msg.angular.z)
            return _cb

        node.create_subscription(Twist, f"/{ns}/cmd_vel", make_cmd_cb(u), 10)

        st = TransformStamped()
        st.header.frame_id = "map"
        st.child_frame_id = f"{ns}/odom"
        st.transform.rotation.w = 1.0
        static_tfs.append(st)

    tf_static_pub.sendTransform(static_tfs)
    node.create_subscription(Empty, "/poc_01/shutdown", lambda _: sim_state.__setitem__("shutdown", True), 10)

    def on_physics_step(dt: float):
        if sim_state["first"]:
            for u in units:
                init_unit_pose_and_gains(u)
            sim_state["first"] = False
        for u in units:
            q = u["robot"].get_joint_positions()
            qd = u["robot"].get_joint_velocities()
            tau = dc_motor_effort(
                u["target_sim"], q, qd, TRAIN_STIFFNESS, TRAIN_DAMPING,
                u["sat_sim"], u["vlim_sim"], u["effort_sim"]
            )
            u["robot"].set_joint_efforts(tau.astype(np.float32))

    world.add_physics_callback("dcmotor_200hz", on_physics_step)

    wall_start = time.perf_counter()
    sim_start_after_warmup = None
    wall_start_after_warmup = None
    policy_steps = 0

    print("[PoC-01] Simulation loop running (200Hz physics / 50Hz policy)...", flush=True)
    while simulation_app.is_running() and not sim_state["shutdown"] and sim_state["time"] < ARGS.max_sim_s:
        world.step(render=not ARGS.headless)
        sim_state["time"] += rendering_dt
        t_now = sim_state["time"]
        policy_steps += 1
        if policy_steps == 25:
            sim_start_after_warmup = t_now
            wall_start_after_warmup = time.perf_counter()

        for _ in range(4):
            executor.spin_once(timeout_sec=0.0)

        obs_batch = np.zeros((len(units), 235), dtype=np.float32)
        states_for_pub = []
        for idx, u in enumerate(units):
            art = u["robot"]
            pos, quat = art.get_world_pose()
            R = quat_to_rot_matrix(quat)
            lin_b = R.T @ art.get_linear_velocity()
            ang_b = R.T @ art.get_angular_velocity()
            grav_b = R.T @ np.array([0.0, 0.0, -1.0], dtype=np.float32)
            yaw = math.atan2(float(R[1, 0]), float(R[0, 0]))
            cmd = np.asarray(u["holder"].get(t_now), dtype=np.float32)
            q_pol = art.get_joint_positions()[u["sim_to_pol"]] - u["default_pol"]
            qd_pol = art.get_joint_velocities()[u["sim_to_pol"]]
            hscan = raycast_height_scan(scene_query, pos, yaw, u["prim"])

            obs_batch[idx] = np.concatenate([lin_b, ang_b, grav_b, cmd, q_pol, qd_pol, u["last_action"], hscan])
            u["min_z"] = min(u["min_z"], float(pos[2]))
            if policy_steps > 5 and (float(grav_b[2]) > -0.55 or float(pos[2]) < 0.18):
                u["falls"] += 1
                init_unit_pose_and_gains(u)

            states_for_pub.append((u, pos, quat, lin_b, ang_b))

        with torch.no_grad():
            acts = policy(torch.from_numpy(obs_batch)).numpy()

        for idx, u in enumerate(units):
            act = np.clip(acts[idx].astype(np.float32), -10.0, 10.0)
            u["last_action"] = act
            target_pol = u["default_pol"] + ACTION_SCALE * act
            u["target_sim"] = target_pol[u["pol_to_sim"]]

        # Publish /clock, /odom, /imu, /tf
        sec, nsec = sim_stamp(t_now)
        clk = Clock()
        clk.clock.sec, clk.clock.nanosec = sec, nsec
        clock_pub.publish(clk)

        tfs = []
        for u, pos, quat, lin_b, ang_b in states_for_pub:
            ns = u["ns"]
            w, x, y, z = (float(v) for v in quat)

            od = Odometry()
            od.header.stamp = clk.clock
            od.header.frame_id = f"{ns}/odom"
            od.child_frame_id = f"{ns}/base_link"
            od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = (
                float(pos[0]), float(pos[1]), float(pos[2])
            )
            od.pose.pose.orientation.x, od.pose.pose.orientation.y = x, y
            od.pose.pose.orientation.z, od.pose.pose.orientation.w = z, w
            od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.linear.z = (
                float(lin_b[0]), float(lin_b[1]), float(lin_b[2])
            )
            od.twist.twist.angular.x, od.twist.twist.angular.y, od.twist.twist.angular.z = (
                float(ang_b[0]), float(ang_b[1]), float(ang_b[2])
            )
            odom_pubs[ns].publish(od)

            imu = Imu()
            imu.header.stamp = clk.clock
            imu.header.frame_id = f"{ns}/base_link"
            imu.orientation = od.pose.pose.orientation
            imu.angular_velocity = od.twist.twist.angular
            imu_pubs[ns].publish(imu)

            tf_msg = TransformStamped()
            tf_msg.header.stamp = clk.clock
            tf_msg.header.frame_id = f"{ns}/odom"
            tf_msg.child_frame_id = f"{ns}/base_link"
            tf_msg.transform.translation.x = float(pos[0])
            tf_msg.transform.translation.y = float(pos[1])
            tf_msg.transform.translation.z = float(pos[2])
            tf_msg.transform.rotation = od.pose.pose.orientation
            tfs.append(tf_msg)

        tf_pub.sendTransform(tfs)

    wall_elapsed = time.perf_counter() - (wall_start_after_warmup or wall_start)
    sim_elapsed = sim_state["time"] - (sim_start_after_warmup or 0.0)
    mean_rtf = sim_elapsed / max(wall_elapsed, 1e-6)

    sim_summary = {
        "sim_elapsed_s": round(sim_state["time"], 3),
        "mean_rtf": round(mean_rtf, 3),
        "patch_info": patch_info,
        "cleared_near_spawn": cleared,
        "robots": {
            u["ns"]: {"falls": u["falls"], "min_z_m": round(u["min_z"], 4)}
            for u in units
        },
    }
    Path(ARGS.out_sim_json).parent.mkdir(parents=True, exist_ok=True)
    with open(ARGS.out_sim_json, "w", encoding="utf-8") as f:
        json.dump(sim_summary, f, indent=2, ensure_ascii=False)
    print(f"[PoC-01] Sim finished: {sim_summary}", flush=True)

    node.destroy_node()
    rclpy.shutdown()
    simulation_app.close()


if __name__ == "__main__":
    main()
