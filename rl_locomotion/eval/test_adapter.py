"""Unit tests for rl_locomotion.adapter (no Isaac Sim required)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from rl_locomotion.adapter import (
    ACTION_SCALE,
    DEFAULT_POS_BY_NAME,
    POLICY_JOINT_ORDER,
    DualSwitchConfig,
    PolicyRunner,
    StandStillGate,
    dc_motor_effort,
    quat_to_rot_matrix_np,
)

# Simulated per-leg DOF order (as in mixed_74k / some URDFs) to verify remapping
SIM_DOFS_PER_LEG = [
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
]


def test_quat_rotation():
    R = quat_to_rot_matrix_np([1.0, 0.0, 0.0, 0.0])
    assert np.allclose(R, np.eye(3), atol=1e-6)
    yaw = math.pi / 2.0
    R90 = quat_to_rot_matrix_np([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])
    assert np.allclose(R90 @ np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), atol=1e-5)


def test_dc_motor_speed_clipping():
    q = np.zeros(12, dtype=np.float32)
    q_target = np.full(12, 2.0, dtype=np.float32)  # huge positive torque demand
    elim = np.full(12, 23.7, dtype=np.float32)
    vlim = np.full(12, 30.1, dtype=np.float32)

    # At rest -> full positive effort
    tau0 = dc_motor_effort(q_target, q, np.zeros(12, dtype=np.float32), 25.0, 0.5, elim, vlim, elim)
    assert np.allclose(tau0, 23.7, atol=1e-4)

    # At half max speed -> positive effort clipped to half saturation
    tau_half = dc_motor_effort(q_target, q, np.full(12, 15.05, dtype=np.float32), 25.0, 0.5, elim, vlim, elim)
    assert np.allclose(tau_half, 11.85, atol=1e-3)

    # At max speed -> positive effort clipped to 0
    tau_max = dc_motor_effort(q_target, q, vlim, 25.0, 0.5, elim, vlim, elim)
    assert np.allclose(tau_max, 0.0, atol=1e-4)


def test_stand_still_gate():
    gate = StandStillGate(calm_steps=3)
    gate.reset(start_standing=False)
    # Moving -> should not hold
    assert not gate.should_hold_stand(np.array([0.5, 0.0, 0.0]), np.array([0.4, 0.0, 0.0]), np.zeros(3))
    # Command 0 while still moving fast -> should keep policy running to brake
    assert not gate.should_hold_stand(np.zeros(3), np.array([0.4, 0.0, 0.0]), np.zeros(3))
    # Command 0 and nearly stopped for 3 ticks -> holds stand on 3rd tick
    assert not gate.should_hold_stand(np.zeros(3), np.array([0.05, 0.0, 0.0]), np.zeros(3))
    assert not gate.should_hold_stand(np.zeros(3), np.array([0.02, 0.0, 0.0]), np.zeros(3))
    assert gate.should_hold_stand(np.zeros(3), np.array([0.01, 0.0, 0.0]), np.zeros(3))


def test_policy_runner_modes_and_dual_switch():
    for mode in ("flat_sprint", "rough_fast", "dual", "v3_matched"):
        runner = PolicyRunner(mode=mode, dof_names=SIM_DOFS_PER_LEG)
        # Check default pose remapping matches per-leg order
        for idx, name in enumerate(SIM_DOFS_PER_LEG):
            assert math.isclose(float(runner.default_sim[idx]), DEFAULT_POS_BY_NAME[name], abs_tol=1e-6)
        runner.reset(start_standing=False)
        target = runner.compute_target(
            pos=np.array([0.0, 0.0, 0.38]),
            quat_wxyz=np.array([1.0, 0.0, 0.0, 0.0]),
            lin_vel_world=np.zeros(3),
            ang_vel_world=np.zeros(3),
            q_sim=runner.default_sim,
            qd_sim=np.zeros(12),
            cmd=np.array([0.5, 0.0, 0.0]),
            scene_query=None,
        )
        assert target.shape == (12,)
        assert np.all(np.isfinite(target))
        tau = runner.compute_effort(runner.default_sim, np.zeros(12))
        assert tau.shape == (12,)
        assert np.all(np.isfinite(tau))

    # Test dual switching & 5-step cross-fade + 2s recovery
    cfg = DualSwitchConfig(recover_hold_steps=10, crossfade_steps=5)
    runner = PolicyRunner(mode="dual", dof_names=SIM_DOFS_PER_LEG, dual_cfg=cfg)
    runner.reset(start_standing=False)
    assert runner.active_policy == "flat"

    # Trigger rough via probe >= 0.035 m
    probe_val = [0.05]
    for step in range(5):
        runner.compute_target(
            pos=np.array([0.0, 0.0, 0.38]),
            quat_wxyz=np.array([1.0, 0.0, 0.0, 0.0]),
            lin_vel_world=np.zeros(3),
            ang_vel_world=np.zeros(3),
            q_sim=runner.default_sim,
            qd_sim=np.zeros(12),
            cmd=np.array([0.5, 0.0, 0.0]),
            probe_fn=lambda *_: probe_val[0],
        )
    assert runner.active_policy == "rough"
    assert runner.switch_count == 1

    # Flat again -> should wait recover_hold_steps (10) then fade (5) back to flat
    probe_val[0] = 0.0
    for _ in range(9):
        runner.compute_target(
            pos=np.array([0.0, 0.0, 0.38]),
            quat_wxyz=np.array([1.0, 0.0, 0.0, 0.0]),
            lin_vel_world=np.zeros(3),
            ang_vel_world=np.zeros(3),
            q_sim=runner.default_sim,
            qd_sim=np.zeros(12),
            cmd=np.array([0.5, 0.0, 0.0]),
            probe_fn=lambda *_: probe_val[0],
        )
    assert runner.active_policy == "rough"
    for _ in range(6):
        runner.compute_target(
            pos=np.array([0.0, 0.0, 0.38]),
            quat_wxyz=np.array([1.0, 0.0, 0.0, 0.0]),
            lin_vel_world=np.zeros(3),
            ang_vel_world=np.zeros(3),
            q_sim=runner.default_sim,
            qd_sim=np.zeros(12),
            cmd=np.array([0.5, 0.0, 0.0]),
            probe_fn=lambda *_: probe_val[0],
        )
    assert runner.active_policy == "flat"
    assert runner.switch_count == 2


if __name__ == "__main__":
    test_quat_rotation()
    test_dc_motor_speed_clipping()
    test_stand_still_gate()
    test_policy_runner_modes_and_dual_switch()
    print("[PASS] All rl_locomotion.adapter unit tests passed!")
