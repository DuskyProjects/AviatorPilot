"""Regression tests for Dec 25-27 874-mile road trip & GitHub Issues #39, #40, #41 fixes."""
from __future__ import annotations

import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np


class TestDec27RoadTripAndIssues(unittest.TestCase):
  def test_cd6_lookahead_saturation_and_100hz_step_chatter_reduction(self):
    from opendbc.car.ford.values import CAR
    from openpilot.starpilot.car.ford.stratosphere_controller import (
      MODEL_CD6_100HZ,
      _CD6_STEP_KNEE_SLOPE,
      _CD6_STEP_KNEE_V_BP,
      _CD6_STEP_KNEE_VALS,
      _interp_1d,
      platform_model_for,
    )

    pm = platform_model_for(CAR.LINCOLN_AVIATOR_MK2)
    self.assertIs(pm, MODEL_CD6_100HZ)
    # Matches 874-mile 100 Hz empirical M_yaw(v) within +-4.5% across 19-79 mph (never over-gained above 72 mph)
    for v_mph, k, meas_m in (
      (18.7, 0.0050, 24.36),
      (27.1, 0.0040, 22.74),
      (35.2, 0.0025, 20.86),
      (46.1, 0.0020, 24.54),
      (53.0, 0.0020, 26.81),
      (60.7, 0.0020, 31.61),
      (72.4, 0.0014, 32.77),
      (79.2, 0.0014, 33.56),
      (78.3, 0.0002, 30.31),
    ):
      v = v_mph * 0.44704
      est_m, _, _, _ = pm.lookahead_m(v, k)
      self.assertLess(abs(est_m / meas_m - 1.0), 0.045, f"{v_mph} mph: est={est_m:.2f} vs meas={meas_m:.2f}")

    # 100 Hz CD6 soft-knee spreads 20 Hz 3.5 mrad staircase curve steps smoothly across 10 ms ticks
    knee_45 = _interp_1d(20.0, _CD6_STEP_KNEE_V_BP, _CD6_STEP_KNEE_VALS)
    self.assertLessEqual(knee_45, 0.00065)
    self.assertLessEqual(_CD6_STEP_KNEE_SLOPE, 0.25)
    last = 0.0
    deltas = []
    for tick in range(50):
      target = -0.0035 * (tick // 5)
      d = target - last
      nxt = last + math.copysign(knee_45 + _CD6_STEP_KNEE_SLOPE * (abs(d) - knee_45), d) if abs(d) > knee_45 else target
      deltas.append(abs(nxt - last))
      last = nxt
    self.assertLess(max(deltas), 0.0014)  # down from 0.00234 rad (47% lower peak 10 ms jump!)

  def test_curve_weave_damper_catches_highway_0p67hz_sawtooth_and_autotune_caps_cd6(self):
    from openpilot.starpilot.car.ford.aviator_autotune import (
      CD6_CURVE_AUTO_MAX,
      CD6_CURVE_AUTO_MIN,
      KEY_HIGH_DAMPENING,
      KEY_HIGH_SPEED,
      KEY_LOW_SPEED,
      AviatorAngleAutoTuner,
    )
    from openpilot.starpilot.car.ford.aviator_nextgen_control import AviatorPingPongDamper

    # Bookmark 7b--159: 75 mph (-1.1 /km curve) with +-0.14 /km 0.67 Hz corner sawtooth
    damper = AviatorPingPongDamper(dt=0.01)
    outs = []
    for step in range(700):
      t = step * 0.01
      k_in = -0.0011 + 0.00014 * math.sin(2.0 * math.pi * 0.67 * t)
      k_out = damper.update(k_in, 33.5, road_kappa_max=0.0011, enabled=True)
      if step >= 400:
        outs.append(k_out)
    self.assertGreater(damper.curve_hunt_intensity, 0.5)
    self.assertAlmostEqual(sum(outs) / len(outs), -0.0011, delta=0.00004)
    self.assertLess(max(outs) - min(outs), 2.0 * 0.00014 * 0.85)

    # CD6 AutoTune caps curve factors inside [0.88, 1.12] and walks legacy 1.17x down on oversteer
    self.assertAlmostEqual(CD6_CURVE_AUTO_MIN, 0.88, places=4)
    self.assertAlmostEqual(CD6_CURVE_AUTO_MAX, 1.12, places=4)
    tuner_cap = AviatorAngleAutoTuner({KEY_HIGH_SPEED: 1.12}, is_cd6=True)
    for _ in range(160):
      tuner_cap.observe(
        dt=0.05, lat_active=True, v_ego=28.0, a_ego=0.0, kappa_cmd=0.0020, measured_curvature=0.0014,
        lateral_delay_s=0.25, steering_pressed=False, steering_torque=0.0, human_turn=False,
        stall_blip=False, pscm_lim=0, hard_sat=False, angle_rate_limited=False, deviation_limited=False,
        lane_change=False, eps_current_amps=5.0, chassis_drive_mode=1,
      )
    self.assertEqual(tuner_cap.get_targets()[KEY_HIGH_SPEED], 1.12)

    tuner_walk = AviatorAngleAutoTuner({KEY_HIGH_SPEED: 1.17, KEY_LOW_SPEED: 1.12}, is_cd6=True)
    for _ in range(160):
      tuner_walk.observe(
        dt=0.05, lat_active=True, v_ego=32.0, a_ego=0.0, kappa_cmd=0.0015, measured_curvature=0.0019,
        lateral_delay_s=0.25, steering_pressed=False, steering_torque=0.0, human_turn=False,
        stall_blip=False, pscm_lim=0, hard_sat=False, angle_rate_limited=False, deviation_limited=False,
        lane_change=False, eps_current_amps=5.0, chassis_drive_mode=1,
      )
    self.assertEqual(tuner_walk.get_targets()[KEY_HIGH_SPEED], 1.16)

    # Single noisy 5 s straightaway window (gain_ratio=0.72 -> 28% < 35% fast threshold) must NOT yo-yo dampening
    tuner_yoyo = AviatorAngleAutoTuner({KEY_HIGH_DAMPENING: 0.95}, is_cd6=True)
    for i in range(145):  # 1.5 s settle + 5.75 s (1 window only)
      t = i * 0.05
      tuner_yoyo.observe(
        dt=0.05, lat_active=True, v_ego=31.0, a_ego=0.0,
        kappa_cmd=0.00030 * math.sin(2.0 * math.pi * 0.20 * t),
        measured_curvature=0.72 * 0.00030 * math.sin(2.0 * math.pi * 0.20 * max(0.0, t - 0.35)),
        lateral_delay_s=0.20, steering_pressed=False, steering_torque=0.0, human_turn=False,
        stall_blip=False, pscm_lim=0, hard_sat=False, angle_rate_limited=False, deviation_limited=False,
        lane_change=False, eps_current_amps=5.0, chassis_drive_mode=1, road_straight=True,
      )
    self.assertEqual(tuner_yoyo.get_targets()[KEY_HIGH_DAMPENING], 0.95)

  def test_curve_speed_controller_censored_learning_and_no_false_highway_braking(self):
    from openpilot.starpilot.curve_speed.learning import LearnedCurve, prior_scale_for_mass
    from openpilot.starpilot.curve_speed.runtime import Frame, Runtime
    from openpilot.starpilot.curve_speed.target import CurveProfile, evaluate

    # 1. Highway sweepers (75-78 mph, 1.1-1.6 /km) and 55 mph 3.3 /km curve (74--63) pass with ZERO false braking
    curve = LearnedCurve(prior_scale=prior_scale_for_mass(2230.0))
    for k, dist, mph in ((0.0011, 50.0, 78.0), (0.0014, 50.0, 75.0), (0.0016, 50.0, 75.0), (0.0033, 40.0, 55.0)):
      v_cr = mph * 0.44704
      env = evaluate(CurveProfile((k,), (dist,), 100), curve, v_cr)
      self.assertAlmostEqual(env.speed_mps, v_cr, places=4, msg=f"False braking at {mph} mph, k={k}")

    # 2. Passive manual speed-limit cruising at 1.40 m/s^2 (brake_pressed=False) NEVER poisons comfort downward!
    rt = Runtime(enabled=True, prior_scale=prior_scale_for_mass(2230.0))
    before = rt.curve.comfort(0.0015)
    base_ns = 10_000_000_000
    for n in range(1, 260):
      now = base_ns + n * 50_000_000
      rt.step(Frame(
        now_ns=now, model_ns=now, inputs_fresh=True, profile=CurveProfile((0.0015,), (0.0,), now),
        system_longitudinal=True, long_active=False, enabled=True, force_decel=False,
        cruise_mps=33.5, ego_mps=30.5, measured_curvature=0.0015, tracking_lead=False,
        blinker=False, gas_pressed=False, brake_pressed=False, drive_id=1, following_lead=False,
      ))
    self.assertGreater(rt.curve.revision, 0)  # still logs samples for calibration progress
    self.assertGreaterEqual(rt.curve.comfort(0.0015), before - 1e-6)  # NEVER dragged down to 1.40!

    # Active manual braking at 1.40 m/s^2 (brake_pressed=True) DOES lower comfort cleanly
    for n in range(260, 420):
      now = base_ns + n * 50_000_000
      rt.step(Frame(
        now_ns=now, model_ns=now, inputs_fresh=True, profile=CurveProfile((0.0015,), (0.0,), now),
        system_longitudinal=True, long_active=False, enabled=True, force_decel=False,
        cruise_mps=33.5, ego_mps=30.5, measured_curvature=0.0015, tracking_lead=False,
        blinker=False, gas_pressed=False, brake_pressed=True, drive_id=1, following_lead=False,
      ))
    self.assertLess(rt.curve.comfort(0.0015), before - 0.05)

  def test_dec27_migration_resets_drifted_cd6_factors_and_cleans_poisoned_curve_comfort(self):
    from openpilot.common.params import Params
    from openpilot.starpilot.aviator_defaults import AUTOTUNE_HISTORY_FILENAME, enroll_aviator_defaults

    with tempfile.TemporaryDirectory() as root_str:
      root = Path(root_str)
      params_dir = root / "params"
      storage_dir = root / "storage"
      params_dir.mkdir()
      params = Params(str(params_dir))

      self.assertTrue(enroll_aviator_defaults(params, storage_dir))
      for mf in (storage_dir / "aviator-dec27-cd6-curve-reset-once").glob("*.json"):
        mf.unlink()

      params.put("FordHighSpeedFactor_ang", 1.17, block=True)
      params.put("FordLowSpeedFactor_ang", 1.12, block=True)
      params.put("FordHighSpeedDampening_ang", 0.95, block=True)
      params.put("lane_change_factor_high_ang", 1.20, block=True)  # manual below -> must preserve!
      hist = storage_dir / AUTOTUNE_HISTORY_FILENAME
      hist.write_text("\n".join([
        json.dumps({"ts": 100.0, "key": "FordHighSpeedFactor_ang", "old": 1.0, "new": 1.17, "source": "auto"}),
        json.dumps({"ts": 101.0, "key": "FordLowSpeedFactor_ang", "old": 1.0, "new": 1.12, "source": "auto"}),
        json.dumps({"ts": 102.0, "key": "FordHighSpeedDampening_ang", "old": 1.0, "new": 0.95, "source": "auto"}),
        json.dumps({"ts": 103.0, "key": "lane_change_factor_high_ang", "old": 1.0, "new": 1.20, "source": "manual"}),
      ]) + "\n", encoding="utf-8")
      poisoned_csc = {
        "version": 1,
        "buckets": {
          "0.001115": {"average": 1.37, "count": 154},
          "0.001537": {"average": 1.52, "count": 859},
          "0.01053": {"average": 2.13, "count": 1158},
        },
      }
      params.put("CurveComfortData", json.dumps(poisoned_csc), block=True)

      self.assertTrue(enroll_aviator_defaults(params, storage_dir))
      self.assertAlmostEqual(params.get("FordHighSpeedFactor_ang"), 1.0, places=4)
      self.assertAlmostEqual(params.get("FordLowSpeedFactor_ang"), 1.0, places=4)
      self.assertAlmostEqual(params.get("FordHighSpeedDampening_ang"), 1.0, places=4)
      self.assertAlmostEqual(params.get("lane_change_factor_high_ang"), 1.20, places=4)  # manual preserved!

      cleaned = json.loads(Path(params.get_param_path("CurveComfortData")).read_text(encoding="utf-8"))
      self.assertNotIn("0.001115", cleaned["buckets"])
      self.assertNotIn("0.001537", cleaned["buckets"])
      self.assertIn("0.01053", cleaned["buckets"])  # healthy >= 1.95 m/s^2 bucket preserved!

      # Idempotent on second boot
      self.assertFalse(enroll_aviator_defaults(params, storage_dir))

  def test_issues_39_40_locationd_gyro_bias_deadlock_recovery_and_counter_cap(self):
    import ast

    # 1. Verify main() caps observation_input_invalid at input_invalid_limit[which] + 1 (eliminates 38-68 min lockout)
    loc_path = Path(__file__).resolve().parents[2] / "selfdrive" / "locationd" / "locationd.py"
    src = loc_path.read_text(encoding="utf-8")
    self.assertIn("min(observation_input_invalid[which] + 1, input_invalid_limit[which] + 1)", src)
    self.assertIn("GYRO_CROSS_CHECK_RESET_COUNT = 150", src)
    ast.parse(src, filename=str(loc_path))

    # 2. Direct unit verification of LocationEstimator deadlock recovery logic with a lightweight stub KF
    import sys, types
    from openpilot.selfdrive.locationd.models.constants import ObservationKind
    try:
      from openpilot.selfdrive.locationd.models.pose_kf import States
    except ImportError:
      # Windows unit-test host without compiled rednose Cython extension: provide minimal PoseKalman/States stub
      _pkf_mod = types.ModuleType("openpilot.selfdrive.locationd.models.pose_kf")
      class States:
        NED_ORIENTATION = slice(0, 3)
        DEVICE_VELOCITY = slice(3, 6)
        ANGULAR_VELOCITY = slice(6, 9)
        ACCELERATION = slice(9, 12)
        GYRO_BIAS = slice(12, 15)
      class _DummyPKF:
        initial_x = np.zeros(24)
        initial_P = np.eye(24)
      _pkf_mod.States = States
      _pkf_mod.PoseKalman = _DummyPKF
      sys.modules["openpilot.selfdrive.locationd.models.pose_kf"] = _pkf_mod
    import openpilot.selfdrive.locationd.locationd as loc_mod

    class _StubKF:
      initial_x = np.zeros(24)
      initial_P = np.eye(24)
      def __init__(self):
        self.x = np.zeros(24)
        self.P = np.eye(24)
        self.t = 0.0
        self.resets = 0
      def init_state(self, x, covs, filter_time):
        self.x = np.array(x, dtype=float)
        self.P = np.array(covs, dtype=float)
        self.t = float(filter_time) if filter_time is not None else math.nan
        self.resets += 1
      def predict_and_observe(self, t, kind, meas, *a):
        self.t = t
        return (None, self.x, None, self.P, None, None, (np.zeros(3),), None, None)

    est = loc_mod.LocationEstimator.__new__(loc_mod.LocationEstimator)
    est.kf = _StubKF()
    est.debug = False
    est.posenet_stds = np.ones(40)
    est.car_speed = 10.0
    est.camodo_yawrate_distribution = np.array([0.0, 0.005])  # confident straight cameraOdometry (thresh = 0.15 rad/s)
    est.device_from_calib = np.eye(3)
    est.gyro_cross_check_failures = 0
    est.last_gyro_reset_t = -math.inf
    est.observations = {k: np.zeros(3, dtype=np.float32) for k in (
      ObservationKind.PHONE_ACCEL, ObservationKind.PHONE_GYRO,
      ObservationKind.CAMERA_ODO_ROTATION, ObservationKind.CAMERA_ODO_TRANSLATION,
    )}
    est.observation_errors = {k: np.zeros(3, dtype=np.float32) for k in est.observations}

    def mk_gyro(ts_s, v0):
      return SimpleNamespace(
        which=lambda: "gyroUncalibrated",
        timestamp=int(ts_s * 1e9),
        source=loc_mod.log.SensorEventData.SensorSource.lsm6ds3,
        gyroUncalibrated=SimpleNamespace(v=[v0, 0.0, 0.0]),
      )

    # Stale warm GYRO_BIAS = +0.50 rad/s vs physically sane cold gyro 0.0 rad/s -> Catch-22 deadlock!
    est.kf.x[States.GYRO_BIAS] = np.array([0.0, 0.0, 0.50])
    # First 52 ticks (0.5 s): fails cleanly without resetting (preserves test_consistent_gyro_spikes!)
    for i in range(52):
      t = 100.0 + i * 0.01
      res = est.handle_log(t, "gyroscope", mk_gyro(t, 0.0))
      self.assertEqual(res, loc_mod.HandleLogResult.INPUT_INVALID)
    self.assertEqual(est.kf.resets, 0)

    # Sustained 150 ticks (1.5 s): automatically breaks Catch-22 deadlock by resetting KF!
    for i in range(52, 150):
      t = 100.0 + i * 0.01
      est.handle_log(t, "gyroscope", mk_gyro(t, 0.0))
    self.assertEqual(est.kf.resets, 1)
    # Next tick succeeds immediately because stale GYRO_BIAS is cleared!
    res_ok = est.handle_log(101.51, "gyroscope", mk_gyro(101.51, 0.0))
    self.assertEqual(res_ok, loc_mod.HandleLogResult.SUCCESS)

    # Real hardware gyro spike (>= 10 rad/s) NEVER increments deadlock counter or triggers reset
    est.kf.x[States.GYRO_BIAS] = np.array([0.0, 0.0, 0.50])
    for i in range(200):
      t = 120.0 + i * 0.01
      res = est.handle_log(t, "gyroscope", mk_gyro(t, 12.0))
      self.assertEqual(res, loc_mod.HandleLogResult.INPUT_INVALID)
    self.assertEqual(est.kf.resets, 1)

  def test_full_week_2000mi_lane_strength_crown_anti_yoyo(self):
    """Full 2,000-mile week audit (Dec 20-27): mild +17 cm interstate crown must NOT ratchet
    LaneCenteringStrength upward, and genuine >=20 cm drift respects the 180 s upward cooldown."""
    from openpilot.starpilot.car.ford.aviator_autotune import AviatorAngleAutoTuner, KEY_LANE_STRENGTH
    from openpilot.starpilot.lateral.lane_strength_autotune import UniversalLaneStrengthAutoTuner

    # 1. Mild +17 cm road crown for 30 s must NOT push LaneCenteringStrength upward (Ford + Universal)
    ft = AviatorAngleAutoTuner({KEY_LANE_STRENGTH: 1.50})
    ut = UniversalLaneStrengthAutoTuner(1.50)
    for _ in range(600):  # 30 s @ 20 Hz
      ft.observe(
        dt=0.05, lat_active=True, v_ego=31.0, a_ego=0.0, kappa_cmd=0.0001, measured_curvature=0.0001,
        lateral_delay_s=0.35, steering_pressed=False, steering_torque=0.1, human_turn=False,
        stall_blip=False, pscm_lim=0, hard_sat=False, angle_rate_limited=False,
        deviation_limited=False, lane_change=False, eps_current_amps=2.0, chassis_drive_mode=1,
        lane_centering_enabled=True, lane_error_m=0.17,
      )
      ut.observe(
        dt=0.05, lat_active=True, lane_centering_enabled=True, v_ego=31.0,
        desired_curvature=0.0001, steering_pressed=False, lane_change=False, lane_error_m=0.17,
      )
    self.assertEqual(ft.get_targets()[KEY_LANE_STRENGTH], 1.50)
    self.assertEqual(ut.target, 1.50)

    # 2. Genuine +23 cm drift held for 120 s boosts ONLY ONCE (180 s upward cooldown stops 24-min 85%->115% climb)
    for _ in range(2400):  # 120 s @ 20 Hz
      ft.observe(
        dt=0.05, lat_active=True, v_ego=31.0, a_ego=0.0, kappa_cmd=0.0001, measured_curvature=0.0001,
        lateral_delay_s=0.35, steering_pressed=False, steering_torque=0.1, human_turn=False,
        stall_blip=False, pscm_lim=0, hard_sat=False, angle_rate_limited=False,
        deviation_limited=False, lane_change=False, eps_current_amps=2.0, chassis_drive_mode=1,
        lane_centering_enabled=True, lane_error_m=0.23,
      )
      ut.observe(
        dt=0.05, lat_active=True, lane_centering_enabled=True, v_ego=31.0,
        desired_curvature=0.0001, steering_pressed=False, lane_change=False, lane_error_m=0.23,
      )
    self.assertEqual(ft.get_targets()[KEY_LANE_STRENGTH], 1.545)
    self.assertEqual(ut.target, 1.545)


if __name__ == "__main__":
  unittest.main()
