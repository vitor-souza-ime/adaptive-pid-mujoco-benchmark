"""Verification checks for kinematics, control units and deterministic trials."""

import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from model import robot_xml
from study import (GEAR, TORQUE_LIMIT, INTEGRAL_LIMIT, KI0, KP0, KD0,
                   ADAPTATION_DEFAULTS, HEURISTIC_SENSITIVITY_LEVELS,
                   JointPID, PAYLOAD_MISMATCH_TORQUE_NM, desired_ee_xyz, simulate)


def test_forward_kinematics_against_mujoco():
    model = mujoco.MjModel.from_xml_string(robot_xml())
    data = mujoco.MjData(model)
    q = np.array([0.2, -0.12, 0.18])
    data.qpos[:3] = q
    mujoco.mj_forward(model, data)
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
    np.testing.assert_allclose(data.site_xpos[site], desired_ee_xyz(q), atol=1e-8)


def test_gears_convert_controls_to_joint_torque():
    model = mujoco.MjModel.from_xml_string(robot_xml())
    data = mujoco.MjData(model)
    tau = np.array([1.0, -2.0, 0.8])
    data.ctrl[:] = tau / GEAR
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.qfrc_actuator[:3], tau, rtol=1e-10, atol=1e-10)


def test_paired_replicates_are_deterministic_and_bounded():
    row1, trace1 = simulate("combined", "adaptive_gravity", 3, 12.0, True)
    row2, trace2 = simulate("combined", "adaptive_gravity", 3, 12.0, True)
    assert row1 == row2
    for key in trace1:
        np.testing.assert_array_equal(trace1[key], trace2[key])
    assert np.max(np.abs(trace1["torque"]), axis=0).shape == (3,)
    assert np.all(np.abs(trace1["torque"]) <= TORQUE_LIMIT + 1e-10)
    assert row1["finite"] == 1



def test_integral_bounds_cover_payload_gravity_mismatch():
    available_integral_torque = INTEGRAL_LIMIT[1:] * KI0[1:]
    required_torque_with_margin = 1.10 * np.abs(PAYLOAD_MISMATCH_TORQUE_NM[1:])
    assert np.all(available_integral_torque >= required_torque_with_margin - 1e-10)


def test_fixed_equivalent_gain_baseline_remains_fixed():
    kp = 2.5 * KP0
    kd = 1.5 * np.array([2.0, 2.3, 1.2])
    row, _ = simulate(
        "payload", "fixed_equivalent_gain", 5, 12.0,
        fixed_gains=(kp, kd))
    assert row["adaptation_events"] == 0
    np.testing.assert_allclose(
        [row["final_kp_j1"], row["final_kp_j2"], row["final_kp_j3"]], kp)
    np.testing.assert_allclose(
        [row["final_kd_j1"], row["final_kd_j2"], row["final_kd_j3"]], kd)


def test_adaptive_kp_respects_sensitivity_cap():
    row, _ = simulate(
        "payload", "adaptive_gravity", 6, 12.0,
        kp_cap_multiplier=1.5)
    final_kp = np.array([
        row["final_kp_j1"], row["final_kp_j2"], row["final_kp_j3"]])
    assert np.all(final_kp <= 1.5 * KP0 + 1e-10)


def test_heuristic_sensitivity_levels_bracket_baseline():
    assert set(HEURISTIC_SENSITIVITY_LEVELS) == set(ADAPTATION_DEFAULTS)
    for name, levels in HEURISTIC_SENSITIVITY_LEVELS.items():
        baseline = ADAPTATION_DEFAULTS[name]
        assert len(levels) == 2
        assert levels[0] < baseline < levels[1]


def test_error_threshold_override_changes_proportional_update():
    model = mujoco.MjModel.from_xml_string(robot_xml())
    low_threshold = JointPID(
        model, adaptive=True, gravity=True,
        adaptation_parameters={"error_threshold_rad": 0.012})
    high_threshold = JointPID(
        model, adaptive=True, gravity=True,
        adaptation_parameters={"error_threshold_rad": 0.018})
    for _ in range(100):
        sample = np.array([0.02, 0.02, 0.02])
        low_threshold.history.append(sample.copy())
        high_threshold.history.append(sample.copy())
    low_threshold.adapt()
    high_threshold.adapt()
    assert np.all(low_threshold.kp > high_threshold.kp)
    assert np.all(low_threshold.kp <= 2.5 * KP0)
    assert np.all(low_threshold.kd <= ADAPTATION_DEFAULTS["kd_cap_multiplier"] * KD0)


def test_window_and_update_interval_overrides_are_accepted():
    row, _ = simulate(
        "payload", "adaptive_gravity", 2, 12.0,
        adaptation_parameters={"window_length_steps": 25,
                              "adaptation_interval_steps": 100})
    assert row["finite"] == 1
    assert row["adaptation_events"] > 0
