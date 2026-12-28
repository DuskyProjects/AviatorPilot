"""Regression tests for full-repo safety & correctness deep-dive audit fixes (Batches A-D)."""
from __future__ import annotations

import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest


class TestDeepAuditBatchA(unittest.TestCase):
  def test_ford_brake_rate_limit_fcw_immediate_and_no_positive_hang(self):
    from opendbc.car.ford.carcontroller import apply_brake_rate_limit
    from opendbc.car.ford.values import CAR

    # Emergency FCW/AEB: zero rate limiting even from +3.0 m/s^2 acceleration
    a_fcw, g_fcw = apply_brake_rate_limit(-3.5, -3.5, 3.0, 25.0, CAR.LINCOLN_AVIATOR_MK2,
                                          stopping=False, standstill=False, fcw=True)
    self.assertAlmostEqual(a_fcw, -3.5, places=4)
    self.assertAlmostEqual(g_fcw, -3.5, places=4)

    # Hard urgent non-FCW braking from +2.5 m/s^2 acceleration: opens progressively (~8.29 m/s^3 -> -0.1657), no 1.0 s hang!
    a_hard, _ = apply_brake_rate_limit(-2.0, -2.0, 2.5, 25.0, CAR.LINCOLN_AVIATOR_MK2,
                                       stopping=False, standstill=False, fcw=False)
    self.assertAlmostEqual(a_hard, -0.1657, places=3)

    # Full urgent braking (-3.0 m/s^2): ramps at 14.0 m/s^3 (-0.28 per 20 ms tick) to preserve stopped-lead gap
    a_urg, _ = apply_brake_rate_limit(-3.0, -3.0, 2.5, 25.0, CAR.LINCOLN_AVIATOR_MK2,
                                      stopping=False, standstill=False, fcw=False)
    self.assertAlmostEqual(a_urg, -0.28, places=4)

    # Stopping from +1.5 m/s^2 acceleration at moderate -1.0 m/s^2: jumps immediately negative at -3.5 m/s^3!
    a_stop, _ = apply_brake_rate_limit(-1.0, -1.0, 1.5, 4.0, CAR.LINCOLN_AVIATOR_MK2,
                                       stopping=True, standstill=False, fcw=False)
    self.assertAlmostEqual(a_stop, -0.07, places=4)

  def test_ford_standstill_breakaway_fails_closed_without_radar_and_guards_leads(self):
    from opendbc.car.ford.carcontroller import apply_ford_standstill_breakaway_gas
    from opendbc.car.ford.values import CAR

    common = dict(
      gas=0.6, accel=0.6, raw_accel=0.6, car_fingerprint=CAR.LINCOLN_AVIATOR_MK2,
      long_active=True, stopping=False, standstill=True,
      brake_pressed=False, gas_pressed=False, fcw_active=False,
    )
    # Stale/missing radarState MUST fail closed (no 1.6 m/s^2 blind surge!)
    g_stale, a_stale = apply_ford_standstill_breakaway_gas(**common, radar_valid=False, lead_one=None)
    self.assertAlmostEqual(g_stale, 0.6, places=4)
    self.assertAlmostEqual(a_stale, 0.6, places=4)

    # Stopped leadOne within 5.5 m fails closed
    g_stop, _ = apply_ford_standstill_breakaway_gas(**common, radar_valid=True, lead_one=(4.8, 0.0, 0.0))
    self.assertAlmostEqual(g_stop, 0.6, places=4)

    # Close leadTwo within 3.5 m fails closed
    g_l2, _ = apply_ford_standstill_breakaway_gas(**common, radar_valid=True, lead_one=(20.0, 0.0, 5.0),
                                                  lead_two=(3.0, 0.0, 0.0))
    self.assertAlmostEqual(g_l2, 0.6, places=4)

    # Clear path with fresh radar launches gas to gentle breakaway (0.55-0.85) without lunging or poisoning self.accel!
    g_ok, a_ok = apply_ford_standstill_breakaway_gas(**common, radar_valid=True, lead_one=None)
    self.assertGreaterEqual(g_ok, 0.62)
    self.assertLessEqual(g_ok, 0.85)
    self.assertAlmostEqual(a_ok, 0.6, places=4)  # max(0.6, 0.05) = 0.6, NOT breakaway!

  def test_ford_ice_launch_slew_and_chill_curve_coast_brake(self):
    from opendbc.car.ford.carcontroller import apply_ford_ice_launch_slew
    from opendbc.car.ford.values import CAR
    from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, lat_accel_limit_for_mass

    # 1. Ford 10-speed ICE launch slew: standstill seeds <= 0.60, then ramps smoothly at 1.8-2.4 m/s^3 (zero +2.0 slam!)
    _, last = apply_ford_ice_launch_slew(
      1.1, 0.0, 0.0, CAR.LINCOLN_AVIATOR_MK2,
      long_active=True, stopping=False, standstill=True, gas_pressed=False, brake_pressed=False,
    )
    self.assertAlmostEqual(last, 0.60, places=4)
    g1, last = apply_ford_ice_launch_slew(
      2.0, last, 0.5, CAR.LINCOLN_AVIATOR_MK2,
      long_active=True, stopping=False, standstill=False, gas_pressed=False, brake_pressed=False, dt=0.02,
    )
    self.assertLess(g1, 0.66)
    # Braking passes through immediately with zero lag and resets launch baseline
    gb, last_b = apply_ford_ice_launch_slew(
      -1.5, last, 1.5, CAR.LINCOLN_AVIATOR_MK2,
      long_active=True, stopping=False, standstill=False, gas_pressed=False, brake_pressed=False, dt=0.02,
    )
    self.assertEqual((gb, last_b), (-1.5, 0.0))
    # EVs pass untouched
    g_ev, _ = apply_ford_ice_launch_slew(
      2.0, 0.0, 0.5, CAR.FORD_MUSTANG_MACH_E_MK1,
      long_active=True, stopping=False, standstill=False, gas_pressed=False, brake_pressed=False, dt=0.02,
    )
    self.assertAlmostEqual(g_ev, 2.0, places=4)

    # 2. CurveSpeed Chill Mode cruise_accel_cap: untouched on 70 mph sweeper & 10 mph turns,
    #    coasts gently on moderate 35 mph bend, coasts firmer on harsh 43 mph curve, gently brakes on extreme bend
    cs = CurveSpeed(dt=0.05, max_lat_accel=lat_accel_limit_for_mass(2300.0))
    t_idx = [0.0, 0.5, 1.0, 1.5, 2.0]
    def make_m(v, curv):
      return SimpleNamespace(
        position=SimpleNamespace(x=[v * t for t in t_idx], t=t_idx),
        velocity=SimpleNamespace(x=[v] * len(t_idx)),
        orientationRate=SimpleNamespace(z=[v * curv] * len(t_idx)),
      )
    # Gentle 70 mph highway sweeper (1.1 /km -> 1.07 m/s^2): None (untouched!)
    self.assertIsNone(cs.cruise_accel_cap(make_m(31.2, 0.0011), 0.0, 31.2, 0.2))
    # Route 2a Seg 4/5/8/13 gentle 38 mph left sweeper (3.3 /km -> 0.96 m/s^2) even with +0.055 rad
    # windshield-mount roll bias: 100% symmetric and untouched (None, zero false throttle cut!)
    self.assertIsNone(cs.cruise_accel_cap(make_m(17.0, -0.0033), 0.055, 17.0, 1.05))
    self.assertIsNone(cs.cruise_accel_cap(make_m(17.0, +0.0033), 0.055, 17.0, 1.05))
    # Low-speed 10 mph street/parking turn (below CRUISE_MIN_SPEED = 5.5 m/s): None (zero panic brake!)
    self.assertIsNone(cs.cruise_accel_cap(make_m(4.5, 0.080), 0.0, 4.5, 0.2))
    # Moderate 45 mph curve (4.5 /km -> 1.86 m/s^2, Dec 27 Bookmark 74--63): untouched (None, zero false braking!)
    self.assertIsNone(cs.cruise_accel_cap(make_m(20.3, 0.0045), 0.0, 20.3, 0.4))
    # Brisk 49 mph curve (4.5 /km -> 2.16 m/s^2): lifts throttle gently; harsh 53 mph (2.52 m/s^2) coasts (-0.50..-0.10)
    cs.reset()
    cap_lift = None
    for _ in range(25):
      cap_lift = cs.cruise_accel_cap(make_m(21.9, 0.0045), 0.0, 21.9, 0.4)
    assert cap_lift is not None
    self.assertLessEqual(cap_lift, 0.25)
    self.assertGreaterEqual(cap_lift, -0.20)
    cs.reset()
    cap_harsh = None
    for _ in range(25):
      cap_harsh = cs.cruise_accel_cap(make_m(23.7, 0.0045), 0.0, 23.7, 0.4)
    assert cap_harsh is not None
    self.assertLessEqual(cap_harsh, -0.10)
    self.assertGreaterEqual(cap_harsh, -0.52)
    # Route 2a Seg 4/9/13 smooth entry from high accel (+1.10 m/s^2): NO one-frame cliff to 0.35 or -0.17!
    cs.reset()
    first_cap = cs.cruise_accel_cap(make_m(13.5, 0.018), 0.0, 13.5, 1.10)
    assert first_cap is not None
    self.assertGreater(first_cap, 0.95)  # ramped smoothly at <= 1.6 m/s^3 (0.08 m/s^2 per 50 ms)
    # Extreme sharp curve (18.0 /km @ 30 mph -> 3.28 m/s^2): smooth bounded braking (-1.15..-0.65, never -1.8!)
    cs.reset()
    cap_ext = None
    for _ in range(45):
      cap_ext = cs.cruise_accel_cap(make_m(13.5, 0.018), 0.0, 13.5, 0.2)
    assert cap_ext is not None
    self.assertLess(cap_ext, -0.65)
    self.assertGreaterEqual(cap_ext, -1.16)
    # Low-speed turn fade right above CRUISE_MIN_SPEED (5.7 m/s = 12.8 mph): no abrupt negative brake step!
    cs.reset()
    cap_lowv = cs.cruise_accel_cap(make_m(5.7, 0.045), 0.0, 5.7, 0.0)
    assert cap_lowv is not None
    self.assertGreater(cap_lowv, -0.06)

    # 3. Road roughness detection: ignores normal suburban roads (0.45 m/s^2 MAD) & single potholes,
    #    engages gentle coast only on genuinely severe broken/washboard/gravel pavement (>= 0.85 m/s^2 MAD)
    cs_r = CurveSpeed(dt=0.05, max_lat_accel=lat_accel_limit_for_mass(2300.0))
    for i in range(120):
      az = 9.81 + (4.5 if i in (20, 21) else (0.42 if i % 2 == 0 else -0.42))
      cs_r.observe_vertical_accel(az)
    self.assertEqual(cs_r.roughness_fraction, 0.0)
    self.assertIsNone(cs_r.cruise_accel_cap(make_m(18.0, 0.0002), 0.0, 18.0, 0.0))

    # Sustained severe washboard/broken pavement (0.95 m/s^2 MAD)
    for i in range(200):
      cs_r.observe_vertical_accel(9.81 + (0.95 if i % 2 == 0 else -0.95))
    self.assertGreater(cs_r.roughness_fraction, 0.60)
    cap_rough_str = None
    for _ in range(15):
      cap_rough_str = cs_r.cruise_accel_cap(make_m(18.0, 0.0002), 0.0, 18.0, 0.0)
    assert cap_rough_str is not None
    self.assertLess(cap_rough_str, -0.04)
    self.assertGreaterEqual(cap_rough_str, -0.23)
    # E2E CurveSpeed.update() also responds earlier to rough curves (2.30 m/s^2 < 2.45 smooth, > 2.21 rough)
    self.assertLess(cs_r.update(make_m(18.0, 0.0071), 0.0), 0.0)
    # Low speed (< 11 m/s) straight rough road never coasts/stalls
    cs_r_lo = CurveSpeed(dt=0.05, max_lat_accel=lat_accel_limit_for_mass(2300.0))
    for i in range(200):
      cs_r_lo.observe_vertical_accel(9.81 + (0.95 if i % 2 == 0 else -0.95))
    self.assertIsNone(cs_r_lo.cruise_accel_cap(make_m(9.0, 0.0002), 0.0, 9.0, 0.0))

  def test_ford_ice_natural_non_wot_envelope_and_turn_launch_guard(self):
    from opendbc.car import gen_empty_fingerprint
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner, get_cruise_accel, get_max_accel
    from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import Frame, NOW, DRIVE

    # 1. Default takeoff_bp=(5, 10) unchanged for all non-Ford callers
    self.assertAlmostEqual(get_max_accel(8.0, True), get_max_accel(8.0, True, takeoff_bp=(5.0, 10.0)), places=6)
    self.assertAlmostEqual(get_max_accel(10.0, True), get_max_accel(10.0, False), places=6)

    # 2. Route 2a Seg 9 manual-turn accel guard: turning wheel 45-145 deg at 5 m/s (~11 mph) must smoothly
    #    taper cruise accel down (<= 1.05 at 45 deg, <= 0.65 at 90 deg, <= 0.35 at 150 deg) instead of flooring it!
    fp_av = gen_empty_fingerprint()
    fp_av[0][0x5A] = 8
    cp_av = FordInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp_av, [], True, False, False)
    for deg, cap_hi in ((45.0, 1.06), (90.0, 0.66), (150.0, 0.36)):
      a_turn = 0.0
      for _ in range(40):
        a_turn = get_cruise_accel(False, 20.0, 5.0, a_turn, deg, cp_av, 0.05, 0.0, True,
                                  faster_takeoffs=False, takeoff_max=2.0)
      self.assertLessEqual(a_turn, cap_hi, deg)
      self.assertGreater(a_turn, 0.20, deg)

    # 3. Full LongitudinalPlanner check: low-speed left/right blinker (< 12 m/s) caps intersection launch <= 1.10 m/s^2
    #    even with faster_lead_takeoff=True, while straight-line Ford ICE stays cleanly inside the natural non-WOT
    #    10R60 envelope (~1.43 m/s^2 at 7.5 m/s, never pinning +2.00 m/s^2 WOT shift-hold!).
    p_turn, p_str = LongitudinalPlanner(cp_av), LongitudinalPlanner(cp_av)
    for tick in range(50):
      now = NOW + tick * 50_000_000
      for pl, blk in ((p_turn, True), (p_str, False)):
        sm = Frame()
        sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
        sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
        sm['carState'].vEgo = 7.5
        sm['carState'].vCruise = 72.0
        sm['carState'].leftBlinker = blk
        sm['carControl'].longActive = True
        sm['selfdriveState'].experimentalMode = False
        sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, 1.0]
        pl.update(sm, faster_lead_takeoff=True, takeoff_drive_id=DRIVE, now_ns=now, drive_id=DRIVE)
    self.assertLessEqual(p_turn.output_a_target, 1.11)
    self.assertGreater(p_str.output_a_target, 1.35)
    self.assertLessEqual(p_str.output_a_target, 1.45)

  def test_ford_carcontroller_has_no_artificial_mid_rpm_throttle_cut(self):
    from collections import defaultdict
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.ford.carcontroller import CarController
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR, CarControllerParams, DBC

    fp_av = gen_empty_fingerprint()
    fp_av[0][0x5A] = 8
    cp_av = FordInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp_av, [], True, False, False)
    ctrl = CarController(DBC[CAR.LINCOLN_AVIATOR_MK2], cp_av)
    cc = structs.CarControl.new_message(enabled=True, longActive=True, orientationNED=[0.0, 0.0, 0.0])
    cc.actuators.accel = 1.20
    cc.actuators.longControlState = structs.CarControl.Actuators.LongControlState.pid
    cs_out = structs.CarState.new_message(vEgo=16.5, vEgoRaw=16.5, canValid=True)
    cs = SimpleNamespace(
      out=cs_out.as_reader(),
      engine_rpm=3320.0,
      buttons_stock_values=defaultdict(int),
      acc_tja_status_stock_values=defaultdict(int),
      lkas_status_stock_values=defaultdict(int),
      lateral_motion_control=None,
    )
    for f in range(60):
      ctrl.frame = 2 * f
      out, _ = ctrl.update(cc.as_reader(), cs, (f + 1) * 20_000_000)
      self.assertNotEqual(out.gas, CarControllerParams.INACTIVE_GAS)
      self.assertAlmostEqual(out.gas, 1.20, places=3)

  def test_ford_generic_steer_assist_and_delphi_mrr_unpaired_long_scan(self):
    from opendbc.car import structs
    from opendbc.car.ford.radar_interface import DELPHI_MRR_RADAR_RANGE_COVERAGE, RadarInterface
    from opendbc.car.ford.values import CAR, FordFlags

    # 1. Generic CAN-FD Steer_Assist_Data: DBC sentinels rejected, track jump before delta-dRel, 20 Hz scaling
    cp_canfd = SimpleNamespace(
      carFingerprint=CAR.FORD_F_150_MK14,
      flags=int(FordFlags.CANFD),
      radarUnavailable=True,
    )
    ri = RadarInterface(cp_canfd)
    ri.generic_canfd_lead = True
    msg = {
      "CmbbObjConfdnc_D_Stat": 3,
      "CmbbObjDistLong_L_Actl": 20.0,
      "CmbbObjDistLat_L_Actl": 0.0,
      "CmbbObjRelLong_V_Actl": 0.0,
    }
    ri.rcp = SimpleNamespace(can_valid=True, vl={"Steer_Assist_Data": msg})
    ri._update_generic_steer_assist()
    self.assertIn(0, ri.pts)
    tid1 = ri.pts[0].trackId

    # Next tick: lead pulled away by 0.25 m in 0.05 s -> vRel MUST be +5.0 m/s (NOT +0.25 m/s!)
    msg["CmbbObjDistLong_L_Actl"] = 20.25
    ri._update_generic_steer_assist()
    self.assertAlmostEqual(ri.pts[0].vRel, 5.0, places=3)

    # Distance jump (+20 m new vehicle): trackId increments cleanly and vRel is NOT +400 m/s!
    msg["CmbbObjDistLong_L_Actl"] = 40.25
    ri._update_generic_steer_assist()
    self.assertNotEqual(ri.pts[0].trackId, tid1)
    self.assertAlmostEqual(ri.pts[0].vRel, 0.0, places=3)

    # DBC NoDataExists sentinel (102.2 m) drops track cleanly!
    msg["CmbbObjDistLong_L_Actl"] = 102.2
    ri._update_generic_steer_assist()
    self.assertNotIn(0, ri.pts)

    # 2. Delphi MRR unpaired long-range scan (scan 1 without preceding scan 0) must NOT publish!
    cp_mrr = SimpleNamespace(carFingerprint=CAR.LINCOLN_AVIATOR_MK2, flags=0, radarUnavailable=True)
    ri_mrr = RadarInterface(cp_mrr)
    vl = {
      "MRR_Header_InformationDetections": {"CAN_SCAN_INDEX": 1},
      "MRR_Header_SensorCoverage": {"CAN_RANGE_COVERAGE": DELPHI_MRR_RADAR_RANGE_COVERAGE[1]},
    }
    for i in range(1, 65):
      vl[f"MRR_Detection_{i:03d}"] = {
        f"CAN_SCAN_INDEX_2LSB_{i:02d}": 1,
        f"CAN_DET_VALID_LEVEL_{i:02d}": 0,
        f"CAN_DET_RANGE_{i:02d}": 0.0,
        f"CAN_DET_AZIMUTH_{i:02d}": 0.0,
        f"CAN_DET_RANGE_RATE_{i:02d}": 0.0,
      }
    ri_mrr.rcp = SimpleNamespace(vl=vl)
    ri_mrr.prev_headerScanIndex = 0
    # short_scan_seen is False -> scan 1 MUST NOT publish!
    self.assertFalse(ri_mrr._update_delphi_mrr(structs.RadarData()))


class TestDeepAuditBatchB(unittest.TestCase):
  def test_uncommanded_turn_guard_release_never_overshoots_opposite_and_non_ford_torque_safe(self):
    from openpilot.starpilot.lateral.tests.test_uncommanded_turn_guard import _make_model
    from openpilot.starpilot.lateral.uncommanded_turn_guard import UncommandedTurnGuard

    # 1. CRITICAL opposite-direction swerve fix: guard clamps +0.015 down to +0.0008, then disarms via blinker
    #    and on next frame desired_curvature drops to 0.0 -> output MUST stay >= 0.0 (NEVER swerve negative!).
    guard = UncommandedTurnGuard()
    m_turn = _make_model(p_tr=0.85, lane_k=0.0, p_l=0.1, p_r=0.1, lead=(18.0, 1.8, 5.0, 1.0))
    for _ in range(50):
      out = guard.update(
        desired_curvature=0.0150, v_ego=8.0, lat_active=True,
        left_blinker=False, right_blinker=False, steering_pressed=False,
        steering_torque=0.0, steering_angle_deg=0.0, lane_change_active=False,
        model_v2=m_turn, model_valid=True,
      )
    self.assertTrue(guard.last_clamped)
    # Disarm via right blinker while desired_curvature is +0.0150, then desired drops immediately to 0.0
    out_d1 = guard.update(
      desired_curvature=0.0150, v_ego=8.0, lat_active=True,
      left_blinker=False, right_blinker=True, steering_pressed=False,
      steering_torque=0.0, steering_angle_deg=0.0, lane_change_active=False,
      model_v2=m_turn, model_valid=True,
    )
    self.assertGreaterEqual(out_d1, 0.0)
    for _ in range(50):
      out_zero = guard.update(
        desired_curvature=0.0, v_ego=8.0, lat_active=True,
        left_blinker=False, right_blinker=True, steering_pressed=False,
        steering_torque=0.0, steering_angle_deg=0.0, lane_change_active=False,
        model_v2=m_turn, model_valid=True,
      )
      self.assertGreaterEqual(out_zero, -1e-9, f"Opposite-direction swerve on release: {out_zero}")

    # 2. Non-Ford raw CAN torque counts (e.g., Toyota -80 counts while NOT steeringPressed) must NOT disarm guard!
    guard_toy = UncommandedTurnGuard()
    for _ in range(50):
      out = guard_toy.update(
        desired_curvature=0.0150, v_ego=8.0, lat_active=True,
        left_blinker=False, right_blinker=False, steering_pressed=False,
        steering_torque=-80.0, steering_angle_deg=0.0, steering_rate_deg=0.0,
        torque_units_nm=False, lane_change_active=False, model_v2=m_turn, model_valid=True,
      )
    self.assertTrue(guard_toy.last_clamped)
    # Active non-Ford driver steer INTO turn (steering_pressed=True, negative rate=-25 deg/s = RIGHT) yields!
    guard_toy.update(
      desired_curvature=0.0150, v_ego=8.0, lat_active=True,
      left_blinker=False, right_blinker=False, steering_pressed=True,
      steering_torque=-200.0, steering_angle_deg=-10.0, steering_rate_deg=-25.0,
      torque_units_nm=False, lane_change_active=False, model_v2=m_turn, model_valid=True,
    )
    self.assertEqual(guard_toy._guarded_dir, 0)

    # 3. Real road curve with in-lane lead: 0.5*lane_k*x^2 subtracted so lead at y = +1.56 m on a +0.005 curve
    #    is recognized as IN-LANE (ly_lane ~ 0.0) and NEVER arms guard!
    guard_crv = UncommandedTurnGuard()
    m_curve = _make_model(p_tr=0.70, lane_k=0.0050, p_l=0.80, p_r=0.80, lead=(25.0, 0.5 * 0.0050 * 625.0, 12.0, 1.0))
    for _ in range(80):
      out_c = guard_crv.update(
        desired_curvature=0.0050, v_ego=12.0, lat_active=True,
        left_blinker=False, right_blinker=False, steering_pressed=False,
        steering_torque=0.0, steering_angle_deg=-30.0, lane_change_active=False,
        model_v2=m_curve, model_valid=True,
      )
      self.assertEqual(out_c, 0.0050)
      self.assertFalse(guard_crv.last_clamped)

  def test_gm_t1xx_slew_limit_never_restricts_downward_unwind(self):
    from opendbc.car.gm.carcontroller import gm_eps_slew_limit
    # Above 90.5 mph (42 m/s), eps_step_lim < STEER_DELTA_DOWN (15)
    eps_lim = gm_eps_slew_limit(42.0, 3)
    self.assertLess(eps_lim, 15)
    # Downward release from 200 -> 185 must stay 185 (never clamped back up to 200 - eps_lim!)
    last = 200
    apply_torque = 185
    if apply_torque > last and apply_torque > 0:
      apply_torque = min(apply_torque, max(0, last) + eps_lim)
    elif apply_torque < last and apply_torque < 0:
      apply_torque = max(apply_torque, min(0, last) - eps_lim)
    self.assertEqual(apply_torque, 185)

  def test_pid_bounds_never_invert_on_shrinking_limits(self):
    from openpilot.common.pid import PIDController
    pid = PIDController(0.0, 1.0, pos_limit=5.0, neg_limit=-5.0, rate=100)
    pid.i = -3.0
    pid.set_limits(pos_limit=1.0, neg_limit=-1.0)
    # test_control > pos_limit while self.i < neg_limit previously caused i_upperbound < i_lowerbound!
    out = pid.update(error=0.0, feedforward=2.0)
    self.assertTrue(-1.0 <= pid.i <= 1.0)
    self.assertAlmostEqual(out, 1.0, places=4)


class TestDeepAuditBatchC(unittest.TestCase):
  def test_force_stop_positive_offset_reaches_zero_and_rejects_moving_lead_yield(self):
    from openpilot.starpilot.longitudinal.enhanced_stop import EnhancedStop as ForceStop, vehicle_tune
    from openpilot.starpilot.longitudinal.tests.test_force_stop import frame as stop_frame

    # 1. Camry (distance_bias_m = 6.0) / positive offset must count down past 0 so effective reaches 0.0!
    camry_tune = vehicle_tune("TOYOTA_CAMRY_TSS2")
    self.assertGreater(camry_tune.distance_bias_m, 0.0)
    fs = ForceStop()
    fs.forcing = True
    fs.distance = fs.distance_cap = 2.0
    for tick in range(100):  # 5 s @ 4 m/s = 20 m traveled -> effective MUST hit 0.0 & native_stop!
      plan = fs.step(stop_frame(tick, speed_mps=4.0, horizon_m=0.0, perception_available=False, light=True),
                     camry_tune, offset_ft=10.0)
    self.assertTrue(plan.should_stop)
    self.assertAlmostEqual(plan.speed_ceiling_mps, 0.0, places=4)

    # 2. Moving red-light runner (lead_speed = 12 m/s) MUST NOT yield a red-light ForceStop!
    ford_tune = vehicle_tune("LINCOLN_AVIATOR_MK2")
    fs2 = ForceStop()
    for tick in range(40):
      plan2 = fs2.step(stop_frame(tick, speed_mps=10.0, horizon_m=30.0, light=True), ford_tune)
    self.assertTrue(plan2.forcing)
    for tick in range(40, 65):
      plan2 = fs2.step(stop_frame(tick, speed_mps=10.0, horizon_m=28.0, light=True,
                                  lead_present=True, lead_distance_m=25.0, lead_speed_mps=12.0), ford_tune)
    self.assertTrue(plan2.forcing, "Red-light ForceStop must NEVER yield to a fast moving red-light runner!")

  def test_force_stop_braking_existing_brake_never_releases_to_zero_while_moving(self):
    from openpilot.starpilot.longitudinal.enhanced_stop_braking import distance_target
    # Moving at 0.5 m/s while already braking at -1.5 m/s^2 with 0.45 s delay (future_speed <= 0)
    cmd = distance_target(0.5, -1.5, 2.0, 0.45, existing_brake=True)
    self.assertLessEqual(cmd, -0.4)

  def test_close_stop_guard_survives_single_frame_bounce_and_holds_at_standstill(self):
    from openpilot.starpilot.longitudinal.lead_coast import CloseStoppedLeadGuard
    guard = CloseStoppedLeadGuard(dt=0.05)
    rs_close = SimpleNamespace(
      leadOne=SimpleNamespace(present=True, dRel=2.8, vLead=0.0, yRel=0.0, radar=True, modelProb=0.95),
      leadTwo=SimpleNamespace(present=False),
    )
    rs_bounce = SimpleNamespace(
      leadOne=SimpleNamespace(present=True, dRel=7.5, vLead=0.0, yRel=0.0, radar=True, modelProb=0.95),
      leadTwo=SimpleNamespace(present=False),
    )
    # Establish close stopped lead
    t1, s1 = guard.update(rs_close, v_ego=0.5, target=-0.1, stopping=False, active=True)
    self.assertTrue(s1)
    # Single-frame bounce to 7.5 m keeps 1 s window alive -> still holds stop!
    t2, s2 = guard.update(rs_bounce, v_ego=0.5, target=-0.1, stopping=False, active=True)
    self.assertTrue(s2)
    # At standstill (v_ego=0.0) with close trailer (2.8 m), still holds stop (prevents inch-worming!)
    t3, s3 = guard.update(rs_close, v_ego=0.0, target=0.2, stopping=False, active=True)
    self.assertTrue(s3)
    self.assertLessEqual(t3, -0.6)


class TestDeepAuditBatchD(unittest.TestCase):
  def test_feedback_null_ctx_and_faster_lead_takeoff_key(self):
    from openpilot.starpilot.galaxy.feedback import _collect_tuning_info, _format_swaglog_line
    # {"ctx": null} in swaglog JSON must never crash with AttributeError!
    ok, text = _format_swaglog_line(json.dumps({"levelname": "ERROR", "msg": "test boom", "ctx": None}), redactions=())
    self.assertTrue(ok)
    self.assertIn("test boom", text)

    class _P:
      def __init__(self, d):
        self.d = d
      def get(self, k, return_default=False):
        return self.d.get(k)
      def get_bool(self, k):
        return bool(self.d.get(k, False))

    with tempfile.TemporaryDirectory() as tmp:
      info = _collect_tuning_info(
        _P({"FasterLeadTakeoff": True, "SafeMode": True}),
        {"fingerprint": "LINCOLN_AVIATOR_MK2"},
        Path(tmp),
      )
      self.assertTrue(info["fasterTakeoffs"])
      self.assertFalse(info["autoLearnEnabled"])  # SafeMode forces autoLearnEnabled=False!
      self.assertEqual(info["laneCenteringStrengthPct"], 100)  # Default 1.50 -> 100%

  def test_aviator_review_blocks_slider_edits_in_safe_mode_and_non_ford(self):
    from openpilot.starpilot.car.ford.aviator_autotune import KEY_HIGH_SPEED
    from openpilot.starpilot.galaxy.aviator_review import AviatorReviewError, AviatorReviewManager
    from openpilot.starpilot.tests.test_aviator_review import _FakeParams

    with tempfile.TemporaryDirectory() as tmp:
      # SafeMode blocks set_slider and reset_baseline
      params_safe = _FakeParams({"SafeMode": True})
      mgr_safe = AviatorReviewManager(
        params=params_safe,
        log_root=Path(tmp),
        cache_path=Path(tmp) / "cache.json",
        history_path=Path(tmp) / "history.jsonl",
        vehicle_detector=lambda _p: (True, "LINCOLN_AVIATOR_MK2", True, None),
      )
      with self.assertRaises(AviatorReviewError):
        mgr_safe.set_slider(KEY_HIGH_SPEED, 1.05)
      with self.assertRaises(AviatorReviewError):
        mgr_safe.reset_baseline()

      # Non-Ford blocks set_slider and reset_baseline
      params_nonford = _FakeParams({})
      mgr_nf = AviatorReviewManager(
        params=params_nonford,
        log_root=Path(tmp),
        cache_path=Path(tmp) / "cache_nf.json",
        history_path=Path(tmp) / "history_nf.jsonl",
        vehicle_detector=lambda _p: (False, "HONDA_CIVIC", True, None),
      )
      with self.assertRaises(AviatorReviewError):
        mgr_nf.set_slider(KEY_HIGH_SPEED, 1.05)
      with self.assertRaises(AviatorReviewError):
        mgr_nf.reset_baseline()

  def test_plant_sysid_decodes_ford_0x3d3_0x3d6_and_renders_in_feedback_markdown(self):
    from openpilot.starpilot.galaxy.feedback import _render_issue_markdown, _summarize_review_dict
    from openpilot.starpilot.galaxy.plant_sysid import (
      FORD_LMC2_ADDR,
      FORD_LMC_ADDR,
      PlantSysIdAccumulator,
      decode_ford_steer_cmd,
    )

    # 1. Bit-exact 0x3D3 (Classic CAN) & 0x3D6 (CAN-FD) decode check (carcontroller_ext negates -path_angle on wire)
    c1_in = 0.045  # rad in openpilot curvature sign -> wire raw = 1000 - 90 = 910
    raw_ang = round(-c1_in / 0.0005) + 1000
    raw_curv = 1000
    raw_rate = 4096
    d3d3 = bytes([
      (raw_curv >> 3) & 0xFF,
      ((raw_curv & 7) << 5) | ((raw_rate >> 8) & 0x1F),
      raw_rate & 0xFF,
      (raw_ang >> 3) & 0xFF,
      ((raw_ang & 7) << 5) | (1 << 2),  # mode = 1
      0, 0, 0,
    ])
    dec_c = decode_ford_steer_cmd(FORD_LMC_ADDR, d3d3)
    self.assertIsNotNone(dec_c)
    assert dec_c is not None
    self.assertEqual(dec_c[0], 1)
    self.assertAlmostEqual(dec_c[1], c1_in, places=4)

    raw_rate_fd = 1024
    d3d6 = bytes([
      1 << 4,  # mode = 1
      0,
      (raw_curv >> 3) & 0xFF,
      ((raw_curv & 7) << 5) | ((raw_ang >> 6) & 0x1F),
      ((raw_ang & 0x3F) << 2),
      0,
      (raw_rate_fd >> 3) & 0xFF,
      ((raw_rate_fd & 7) << 5),
    ])
    dec_fd = decode_ford_steer_cmd(FORD_LMC2_ADDR, d3d6)
    self.assertIsNotNone(dec_fd)
    assert dec_fd is not None
    self.assertEqual(dec_fd[0], 1)
    self.assertAlmostEqual(dec_fd[1], c1_in, places=4)

    # 2. Synthetic FOPDT Ford CAN-FD Mach-E drive (M_plant = 28.0 m at 25 m/s, L = 0.16 s, tau = 0.18 s)
    acc = PlantSysIdAccumulator()
    acc.start_segment()
    v_ego = 25.0
    m_true = 28.0
    l_s = 0.16
    tau_s = 0.18
    dt = 0.05  # 20 Hz CAN-FD
    c1_hist: list[tuple[float, float]] = []
    k_meas = 0.0
    # First 25 standstill frames with -0.008 rad/s yaw bias
    for i in range(25):
      acc.observe_car_state(i * dt, v_ego=0.0, yaw_rate=-0.008, steering_angle_deg=0.0,
                            standstill=True, a_ego=0.0, gas_pressed=False, brake_pressed=False)
    # 12 s sinusoidal highway curve at 25 m/s
    for step in range(240):
      t_s = 2.0 + step * dt
      k_des = 0.0020 * math.sin(2.0 * math.pi * 0.12 * (t_s - 2.0))
      c1_cmd = k_des * m_true
      c1_hist.append((t_s, c1_cmd))
      # Plant response: delayed by L=0.16 s and filtered by tau=0.18 s
      c1_del = next((val for tt, val in reversed(c1_hist) if tt <= t_s - l_s + 1e-6), 0.0)
      k_target = c1_del / m_true
      k_meas += (1.0 - math.exp(-dt / tau_s)) * (k_target - k_meas)

      ra = max(0, min(2047, round(-c1_cmd / 0.0005) + 1000))
      pkt = bytes([
        1 << 4, 0,
        (1000 >> 3) & 0xFF,
        ((1000 & 7) << 5) | ((ra >> 6) & 0x1F),
        ((ra & 0x3F) << 2),
        0, (1024 >> 3) & 0xFF, (1024 & 7) << 5,
      ])
      acc.observe_sendcan(t_s, [SimpleNamespace(address=FORD_LMC2_ADDR, src=0, dat=pkt)])
      acc.observe_car_state(t_s, v_ego=v_ego, yaw_rate=-k_meas * v_ego,
                            steering_angle_deg=-math.degrees(k_meas * 3.0 * 16.0),
                            standstill=False, a_ego=0.1, gas_pressed=False, brake_pressed=False)
      acc.observe_controls(t_s, desired_curv=k_des, actual_curv=k_meas, v_ego=v_ego,
                           clean_settled=(step >= 10), live_delay_s=0.34)

    sysid = acc.finalize()
    self.assertEqual(sysid["canControl"]["steerAddr"], "0x3D6")
    self.assertAlmostEqual(sysid["canControl"]["cadenceHz"], 20.0, delta=0.5)
    self.assertIn("22_27", sysid["fordPlantLookaheadM"])
    mid_cell = sysid["fordPlantLookaheadM"]["22_27"].get("mid") or sysid["fordPlantLookaheadM"]["22_27"].get("high")
    self.assertIsNotNone(mid_cell)
    self.assertAlmostEqual(mid_cell["mPlantM"], m_true, delta=2.0)
    self.assertIn("fopdtOpenLoop", sysid)
    self.assertGreater(sysid["fopdtOpenLoop"]["bestR2"], 0.95)
    self.assertAlmostEqual(sysid["fopdtOpenLoop"]["bestLMs"], 160, delta=45)
    self.assertAlmostEqual(sysid["fopdtOpenLoop"]["bestTauMs"], 180, delta=65)
    self.assertAlmostEqual(sysid["kinematics"]["standstillYawBiasRadS"], -0.008, places=4)

    # 3. Verify Give Feedback markdown renders the Plant System-ID block cleanly
    summary = _summarize_review_dict({"durationS": 60.0, "latActiveS": 55.0, "plantSystemId": sysid})
    self.assertIn("plantSystemId", summary)
    _, md, _ = _render_issue_markdown(
      {
        "category": "car-support", "severity": "minor", "title": "Mach-E plant ID data",
        "description": "Sharing my Mustang Mach-E drive plant system ID data for Stratosphere support.",
        "conditions": "Highway 55 mph", "routeId": "", "selectedDriveId": "latest",
        "includeDiagnostics": True, "includeFirmware": False, "includeDriveSummary": True, "includeLogs": False,
        "mode": "preview",
      },
      vehicle={"fingerprint": "FORD_MUSTANG_MACH_E_MK1", "brand": "ford", "steerControlType": "angle", "lateralTuning": "angle"},
      software={"branch": "stable", "commit": "abc1234", "activeModel": "default", "deviceType": "mici", "osVersion": "12"},
      tuning={}, ecu_fw=[], latest_drive=summary, autotune_history=[], crash_logs=[], swaglog_tail=[], redactions=(),
    )
    self.assertIn("Vehicle Plant System-ID", md)
    self.assertIn("fordPlantLookaheadM", md)
    self.assertIn("fopdtOpenLoop", md)

  def test_plant_sysid_v2_captures_cross_ford_calibration_signals(self):
    from openpilot.starpilot.galaxy.plant_sysid import (
      FORD_BRAKE_SYS3_ADDR,
      FORD_ENG_THROTTLE_ADDR,
      FORD_EPAS_INFO_ADDR,
      FORD_LMC_ADDR,
      FORD_PINION_ADDR,
      PlantSysIdAccumulator,
    )

    acc = PlantSysIdAccumulator()
    acc.start_segment()
    dt = 0.05  # 20 Hz Classic CAN Ford (e.g. Escape / Bronco Sport / Edge)

    # 1. Clean 1st-gear takeoff from standstill to 16 mph (0 -> 7.2 m/s over 3.5 s) + RPM hang episode
    for step in range(80):
      t_s = step * dt
      v = 0.0 if step < 4 else min(7.5, (step - 4) * dt * 2.1)
      a_ego = 0.0 if step < 4 else (2.1 if v < 7.5 else 0.0)
      acc.observe_long_plan(t_s, long_active=True, a_target=1.6, should_stop=False)
      acc.observe_car_state(
        t_s, v_ego=v, yaw_rate=0.0, steering_angle_deg=0.0,
        standstill=(step < 4), a_ego=a_ego, gas_pressed=False, brake_pressed=False,
      )
      # Pack 0x204 RPM = 3600 (raw = 1800) + 0x41E drive mode = 3 (Sport) + 0x082 voltage = 13.5V (raw = 150) + 0x07E
      raw_rpm = 1800  # 3600 rpm -> triggers rpmHangEpisodes after 0.50 s
      p204 = bytes([0, 0, 0, (raw_rpm >> 8) & 0x1F, raw_rpm & 0xFF, 0, 0, 0])
      p41e = bytes([0, 0, 0, 0, 0, 3 << 1, 0, 0])
      p082 = bytes([0, 0, 0, 0, 150, 0, 2 << 5, 0])
      p07e = bytes(8)
      acc.observe_can(
        [
          SimpleNamespace(address=FORD_ENG_THROTTLE_ADDR, src=0, dat=p204),
          SimpleNamespace(address=FORD_BRAKE_SYS3_ADDR, src=0, dat=p41e),
          SimpleNamespace(address=FORD_EPAS_INFO_ADDR, src=0, dat=p082),
          SimpleNamespace(address=FORD_PINION_ADDR, src=0, dat=p07e),
        ],
        lat_active=True,
        t_s=t_s,
      )

    # 2. Sub-highway straightaway slow rack-pole FOPDT (16 m/s, L=200 ms, tau=240 ms vs lagd=0.35 s -> +0.09 s gap!)
    v_sub = 16.0
    m_sub = 19.0
    c1_hist: list[tuple[float, float]] = []
    k_meas = 0.0
    for step in range(260):
      t_s = 10.0 + step * dt
      k_des = 0.00045 * math.sin(2.0 * math.pi * 0.16 * (t_s - 10.0))
      c1_cmd = k_des * m_sub
      c1_hist.append((t_s, c1_cmd))
      c1_del = next((val for tt, val in reversed(c1_hist) if tt <= t_s - 0.20 + 1e-6), 0.0)
      k_meas += (1.0 - math.exp(-dt / 0.24)) * ((c1_del / m_sub) - k_meas)
      ra = max(0, min(2047, round(-c1_cmd / 0.0005) + 1000))
      pkt = bytes([
        (1000 >> 3) & 0xFF, ((1000 & 7) << 5) | ((4096 >> 8) & 0x1F), 4096 & 0xFF,
        (ra >> 3) & 0xFF, ((ra & 7) << 5) | (1 << 2), 0, 0, 0,
      ])
      acc.observe_sendcan(t_s, [SimpleNamespace(address=FORD_LMC_ADDR, src=0, dat=pkt)])
      acc.observe_car_state(
        t_s, v_ego=v_sub, yaw_rate=-k_meas * v_sub, steering_angle_deg=-math.degrees(k_meas * 45.0),
        standstill=False, a_ego=0.0, gas_pressed=False, brake_pressed=False,
      )
      acc.observe_controls(t_s, desired_curv=k_des, actual_curv=k_meas, v_ego=v_sub, clean_settled=(step >= 10), live_delay_s=0.35)
      acc.observe_lane_centering(v_ego=30.0, center_m=-0.09, roll_rad=math.radians(3.0), lc_curv=-0.00005, clean_both_lines=True)

    # 3. Silent PSCM attenuation episode (desired=-1.2 /km ignored at 0.0 for 0.85 s)
    for step in range(20):
      t_s = 30.0 + step * dt
      acc.observe_controls(t_s, desired_curv=-0.0012, actual_curv=0.0, v_ego=16.0, clean_settled=True, live_delay_s=0.35)

    res = acc.finalize()
    self.assertEqual(res["version"], 2)
    self.assertIn("fopdtSubhwyStraightOpenLoop", res)
    self.assertGreater(res["fopdtSubhwyStraightOpenLoop"]["bestR2"], 0.90)
    self.assertIn("liveDelayBySpeed", res)
    self.assertGreater(res["liveDelayBySpeed"]["subhwyDelayGapS"], 0.02)
    self.assertEqual(res["canDiscovery"]["driveModesSeen"], [3])
    self.assertIn("0x082", res["canDiscovery"]["canPresence"])
    self.assertIn("0x204", res["canDiscovery"]["canPresence"])
    self.assertAlmostEqual(res["canControl"]["minEpsVoltageV"], 13.5, places=1)
    self.assertGreaterEqual(res["canControl"]["silentAttenEpisodes"], 1)
    self.assertGreaterEqual(len(res["longitudinalPlant"]["takeoffs"]), 1)
    self.assertIsNotNone(res["longitudinalPlant"]["takeoffs"][0]["t10MphS"])
    self.assertTrue(res["longitudinalPlant"]["rpmProfile"]["rpmSeen"])
    self.assertAlmostEqual(res["longitudinalPlant"]["rpmProfile"]["maxRpmSub49Mph"], 3600.0, places=0)
    self.assertGreaterEqual(res["longitudinalPlant"]["rpmProfile"]["rpmHangEpisodes"], 1)
    self.assertIn("highway", res["laneCenteringProfile"])
    self.assertAlmostEqual(res["laneCenteringProfile"]["highway"]["centerMeanCm"], -9.0, places=1)
    self.assertAlmostEqual(res["laneCenteringProfile"]["highway"]["rollMeanDeg"], 3.0, places=1)

  def test_route2d_eps_turn_coast_and_curve_shortfall(self):
    from opendbc.car import gen_empty_fingerprint
    from opendbc.car.ford.carcontroller import FordEpsTurnCoastGuard
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR, CarControllerParams
    from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, lat_accel_limit_for_mass
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
    from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import DRIVE, Frame, NOW

    # 1. FordEpsTurnCoastGuard: pure coast (INACTIVE_GAS, zero braking) on lim=1/2 in turns, smooth ramp-back,
    #    strictly ignores lim=3 (driver torque), steeringPressed, gasPressed, straightaways, low speed, non-angle cars
    eg = FordEpsTurnCoastGuard()
    ekw = dict(lat_active=True, long_active=True, stopping=False, gas_pressed=False, brake_pressed=False,
               steering_pressed=False, dt=0.02)
    for _ in range(20):
      self.assertEqual(eg.update(1.0, 18.0, 0.004, 3, CAR.LINCOLN_AVIATOR_MK2, **ekw), 1.0)
      self.assertEqual(eg.update(1.0, 18.0, 0.0005, 2, CAR.LINCOLN_AVIATOR_MK2, **ekw), 1.0)
      self.assertEqual(eg.update(1.0, 5.0, 0.005, 2, CAR.LINCOLN_AVIATOR_MK2, **ekw), 1.0)
      self.assertEqual(eg.update(1.0, 18.0, 0.004, 2, CAR.LINCOLN_AVIATOR_MK2, **{**ekw, "steering_pressed": True}), 1.0)
    # lim=1 requires 0.12 s confirm (6 ticks @ 50 Hz) before coasting
    for tick in range(5):
      self.assertEqual(eg.update(1.0, 18.0, 0.0035, 1, CAR.LINCOLN_AVIATOR_MK2, **ekw), 1.0)
    self.assertEqual(eg.update(1.0, 18.0, 0.0035, 1, CAR.LINCOLN_AVIATOR_MK2, **ekw), CarControllerParams.INACTIVE_GAS)
    # After 0.40 s hold clears, propulsion ramps smoothly back over 0.25 s instead of snapping to 1.0
    for _ in range(20):
      eg.update(1.0, 18.0, 0.0035, 0, CAR.LINCOLN_AVIATOR_MK2, **ekw)
    ramp1 = eg.update(1.0, 18.0, 0.0035, 0, CAR.LINCOLN_AVIATOR_MK2, **ekw)
    self.assertGreater(ramp1, 0.0)
    self.assertLess(ramp1, 0.35)
    # Immediate driver gas override cancels coast/ramp cleanly
    self.assertEqual(eg.update(1.0, 18.0, 0.0035, 2, CAR.LINCOLN_AVIATOR_MK2, **{**ekw, "gas_pressed": True}), 1.0)

    # 3. CurveSpeed tight-turn true-coast, high-curvature ceiling (Seg 39), & closed-loop steering shortfall
    cs = CurveSpeed(dt=0.05, max_lat_accel=lat_accel_limit_for_mass(2300.0))
    t_idx = [0.0, 0.5, 1.0, 1.5, 2.0]
    def make_m(v, curv):
      return SimpleNamespace(
        position=SimpleNamespace(x=[v * t for t in t_idx], t=t_idx),
        velocity=SimpleNamespace(x=[v] * len(t_idx)),
        orientationRate=SimpleNamespace(z=[v * curv] * len(t_idx)),
      )
    # Seg 39: 28.5 mph (12.7 m/s), 6.5 /km corner -> caps +1.60 mid-turn blast down to steady speed-hold (<= +0.15)
    cap39 = None
    for _ in range(30):
      cap39 = cs.cruise_accel_cap(make_m(12.7, 0.0065), 0.0, 12.7, 1.60)
    assert cap39 is not None
    self.assertLessEqual(cap39, 0.15)
    # Closed-loop steering saturation coasts & shaves while steering_pressed bypasses completely
    cs.reset()
    for _ in range(12):
      self.assertIsNone(cs.cruise_accel_cap(
        make_m(18.0, 0.0010), 0.0, 18.0, 0.5,
        desired_curvature=0.0035, measured_curvature=0.0020, steer_limited=True, steering_pressed=True,
      ))
    cap_sat = None
    for _ in range(24):
      cap_sat = cs.cruise_accel_cap(
        make_m(18.0, 0.0010), 0.0, 18.0, 0.5,
        desired_curvature=0.0035, measured_curvature=0.0025, steer_limited=True, steering_pressed=False,
      )
    assert cap_sat is not None
    self.assertLessEqual(cap_sat, -0.35)

    # 4. LongitudinalPlanner extracts controlsState.lateralControlState.angleState.saturated (real capnp!)
    fp_av = gen_empty_fingerprint()
    fp_av[0][0x5A] = 8
    cp_av = FordInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp_av, [], True, False, False)
    pl = LongitudinalPlanner(cp_av, init_v=18.0)
    for tick in range(25):
      now = NOW + tick * 50_000_000
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
      sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
      sm['carState'].vEgo = 18.0
      sm['carState'].vCruise = 80.0
      sm['carControl'].longActive = True
      sm['selfdriveState'].experimentalMode = False
      sm['controlsState'].desiredCurvature = 0.0035
      sm['controlsState'].curvature = 0.0026
      sm['controlsState'].lateralControlState.init('angleState')
      sm['controlsState'].lateralControlState.angleState.saturated = True
      sm['modelV2'].position.x = [float(i * 5) for i in range(33)]
      sm['modelV2'].position.t = [float(i * 0.2) for i in range(33)]
      sm['modelV2'].velocity.x = [18.0] * 33
      sm['modelV2'].orientationRate.z = [18.0 * 0.0010] * 33
      sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, 1.0]
      pl.update(sm, now_ns=now, drive_id=DRIVE)
    self.assertLess(pl.output_a_target, 0.0)

  def test_aviatortrack_sharp_corner_entry_and_exit_throttle_calm(self):
    from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, lat_accel_limit_for_mass

    # Genuine tight 90-deg corner (20 /km = 50 m radius at 22 mph) smoothly slows entry speed
    cs = CurveSpeed(dt=0.05, max_lat_accel=lat_accel_limit_for_mass(2300.0))
    t_idx = [0.0, 0.5, 1.0, 1.5, 2.0, 2.5]
    def make_m(v, curv):
      return SimpleNamespace(
        position=SimpleNamespace(x=[v * t for t in t_idx], t=t_idx),
        velocity=SimpleNamespace(x=[v] * len(t_idx)),
        orientationRate=SimpleNamespace(z=[v * curv] * len(t_idx)),
      )
    cap90 = None
    for _ in range(30):
      cap90 = cs.cruise_accel_cap(make_m(9.9, 0.020), 0.0, 9.9, 0.0)
    assert cap90 is not None
    self.assertLess(cap90, -0.50)
    # Issue #21b: gentle 25 mph neighborhood curve (10 /km = 100 m radius, lat=1.25 m/s^2) must NOT brake!
    cs.reset()
    for _ in range(30):
      cap_nbhd = cs.cruise_accel_cap(make_m(11.2, 0.010), 0.0, 11.2, 0.2)
      self.assertTrue(cap_nbhd is None or cap_nbhd >= 0.0, f"Unexpected neighborhood brake cap={cap_nbhd}")
    # Route 36 Seg 21: 20.8 mph (9.3 m/s) gentle 10.5 /km curve (lat=0.91 m/s^2) remains untouched (None)
    cs.reset()
    for _ in range(25):
      self.assertIsNone(cs.cruise_accel_cap(make_m(9.3, 0.0105), 0.0, 9.3, 0.2))
    # Tight corner exit throttle calm: while wheel is still physically cranked (10.5 /km) at 14.5 mph (6.5 m/s),
    # positive exit accel is smoothly calmed (~0.35 m/s^2) instead of blasting +1.7 m/s^2 mid-exit (never brakes!)
    cs.reset()
    cap_exit = None
    for _ in range(30):
      cap_exit = cs.cruise_accel_cap(make_m(6.5, 0.0020), 0.0, 6.5, 1.5, measured_curvature=0.0105)
    assert cap_exit is not None
    self.assertGreaterEqual(cap_exit, 0.30)
    self.assertLessEqual(cap_exit, 0.45)
    # Normal highway sweeper (1.5 /km at 65 mph = 29 m/s -> 1.26 m/s^2) remains untouched (None)
    cs.reset()
    for _ in range(20):
      self.assertIsNone(cs.cruise_accel_cap(make_m(29.0, 0.0015), 0.0, 29.0, 0.2))

  def test_route2f_curve_speed_no_overslow_and_hairpin_floor(self):
    from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, lat_accel_limit_for_mass

    cs = CurveSpeed(dt=0.05, max_lat_accel=lat_accel_limit_for_mass(2220.0))
    t_idx = [0.0, 0.5, 1.0, 1.5, 2.0, 2.5]

    def make_m(v, curv):
      return SimpleNamespace(
        position=SimpleNamespace(x=[v * t for t in t_idx], t=t_idx),
        velocity=SimpleNamespace(x=[v] * len(t_idx)),
        orientationRate=SimpleNamespace(z=[v * curv] * len(t_idx)),
      )

    # 1. Route 2f Seg 4: 43.5 mph (19.45 m/s) mild 3.2 /km bend (1.21 m/s^2) -> untouched (None, zero false coast!)
    for _ in range(20):
      self.assertIsNone(cs.cruise_accel_cap(make_m(19.45, 0.0032), 0.0, 19.45, 0.3))

    # 2. Route 2f Seg 33: 24.8 mph (11.1 m/s) in a 40 mph zone on 5.8 /km curve (0.71 m/s^2) -> unlocked accel (None)!
    cs.reset()
    for _ in range(20):
      self.assertIsNone(cs.cruise_accel_cap(make_m(11.1, 0.0058), 0.0, 11.1, 0.9))

    # 3. Route 2f Seg 23/33 hairpin speed floor: already at 15.0 mph (6.7 m/s) on 44 /km spike -> never slams hard brakes!
    cs.reset()
    cap_crawl = None
    for _ in range(25):
      cap_crawl = cs.cruise_accel_cap(make_m(6.7, 0.044), 0.0, 6.7, 0.2)
    assert cap_crawl is not None
    self.assertGreaterEqual(cap_crawl, -0.20)

    # 4. Route 2f 45 mph suburban curve (7.6 /km at 36 mph = 16.1 m/s, lat=1.97 m/s^2, Dec 27 Bookmark 70--29):
    #    holds steady speed (>= +0.10), never drags down to 20-30 mph while STILL cutting hard mid-turn blasts.
    cs.reset()
    cap_sub = None
    for _ in range(30):
      cap_sub = cs.cruise_accel_cap(make_m(16.1, 0.0076), 0.0, 16.1, 1.0)
    assert cap_sub is not None
    self.assertGreaterEqual(cap_sub, 0.10)
    self.assertLessEqual(cap_sub, 0.30)

  def test_cycle7_stop_smoothness_ev_turn_coast_and_e2e_full_stop_preview(self):
    from opendbc.car import gen_empty_fingerprint
    from opendbc.car.ford.carcontroller import (
      FordEpsTurnCoastGuard,
      apply_creep_compensation,
      apply_ford_ice_launch_slew,
    )
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR, CarControllerParams
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
    from openpilot.selfdrive.modeld.constants import ModelConstants
    from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import DRIVE, Frame, NOW

    # 1. Standstill launch cap: raw +2.0 m/s^2 at standstill is capped at 0.95 m/s^2 (seed <= 0.60)
    g_stand, seed = apply_ford_ice_launch_slew(
      2.0, 0.0, 0.0, CAR.LINCOLN_AVIATOR_MK2,
      long_active=True, stopping=False, standstill=True, gas_pressed=False, brake_pressed=False,
    )
    self.assertAlmostEqual(g_stand, 0.95, places=4)
    self.assertAlmostEqual(seed, 0.60, places=4)

    # 2. Creep compensation rolling brake fade: firm braking (-0.80 @ 0.15 m/s) tapers extra +0.25 pre-stop spike,
    #    while full -0.60 uphill hold at standstill=True and stopping=True stays intact.
    firm_roll = apply_creep_compensation(-0.80, 0.15, CAR.LINCOLN_AVIATOR_MK2, standstill=False, stopping=False)
    gentle_roll = apply_creep_compensation(-0.20, 0.15, CAR.LINCOLN_AVIATOR_MK2, standstill=False, stopping=False)
    self.assertGreater(firm_roll, -1.05)  # only ~-0.20 comp instead of -0.38
    self.assertLess(gentle_roll - (-0.20), -0.32)  # gentle stop retains stronger creep offset
    self.assertAlmostEqual(
      apply_creep_compensation(-2.0, 0.0, CAR.LINCOLN_AVIATOR_MK2, standstill=True, stopping=True), -2.6, places=4,
    )

    # 3. EV FordEpsTurnCoastGuard smooth throttle feather-out on lim=1 (instant coast on lim=2 & ICE lim=1)
    eg_ev = FordEpsTurnCoastGuard()
    ekw = dict(lat_active=True, long_active=True, stopping=False, gas_pressed=False, brake_pressed=False,
               steering_pressed=False, dt=0.02)
    for _ in range(5):
      self.assertEqual(eg_ev.update(1.0, 22.0, 0.0035, 1, CAR.FORD_MUSTANG_MACH_E_MK1, **ekw), 1.0)
    feather1 = eg_ev.update(1.0, 22.0, 0.0035, 1, CAR.FORD_MUSTANG_MACH_E_MK1, **ekw)
    self.assertGreater(feather1, 0.50)
    self.assertLess(feather1, 1.0)
    for _ in range(15):
      feather_end = eg_ev.update(1.0, 22.0, 0.0035, 1, CAR.FORD_MUSTANG_MACH_E_MK1, **ekw)
    self.assertEqual(feather_end, CarControllerParams.INACTIVE_GAS)
    # Hard limit (lim=2) on EV still cuts to INACTIVE_GAS immediately with zero delay
    eg_ev.reset()
    self.assertEqual(
      eg_ev.update(1.0, 22.0, 0.0035, 2, CAR.FORD_F_150_LIGHTNING_MK1, **ekw), CarControllerParams.INACTIVE_GAS,
    )

    # 4. Universal E2E full-stop braking preview (Route 2f Seg 34 red-light fix):
    #    Triggers earlier progressive braking when ExperimentalMode=1 commits to a stop (16 -> 10.5 -> 0 m/s),
    #    and stays completely inactive during steady 16 m/s cruising.
    fp_av = gen_empty_fingerprint()
    fp_av[0][0x5A] = 8
    cp_av = FordInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp_av, [], True, False, False)

    def _run_e2e(v_prof, desired_a):
      pl = LongitudinalPlanner(cp_av, init_v=16.0)
      pl.a_desired = desired_a
      pl.output_a_target = desired_a
      for tick in range(4):
        now = NOW + (tick + 1) * 50_000_000
        sm = Frame()
        sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
        sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
        sm['carState'].vEgo = 16.0
        sm['carState'].aEgo = desired_a
        sm['carState'].vCruise = 72.0
        sm['carState'].canValid = True
        sm['carControl'].longActive = True
        sm['selfdriveState'].experimentalMode = True
        sm['radarState'].leadOne.present = False
        sm['radarState'].leadTwo.present = False
        sm['modelV2'].action.desiredAcceleration = desired_a
        sm['modelV2'].action.shouldStop = False
        sm['modelV2'].position.x = [float(16.0 * t) for t in ModelConstants.T_IDXS]
        sm['modelV2'].position.t = list(ModelConstants.T_IDXS)
        sm['modelV2'].velocity.x = list(v_prof)
        sm['modelV2'].orientationRate.z = [0.0] * ModelConstants.IDX_N
        sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, 1.0]
        pl.update(sm, now_ns=now, drive_id=DRIVE)
      return pl.output_a_target

    t_idxs = ModelConstants.T_IDXS
    v_stop = [max(0.0, 16.0 - 1.75 * t) for t in t_idxs]
    v_cruise = [16.0] * ModelConstants.IDX_N
    a_stop_out = _run_e2e(v_stop, -0.55)
    a_cruise_out = _run_e2e(v_cruise, -0.55)
    self.assertLess(a_stop_out, a_cruise_out - 0.20)

  def test_cycle13_standstill_queue_hold_and_curve_weave_lane_centering(self):
    """Route 38 Bookmarks #1, #4, #5, #7, #8: standstill radar queue hold + LaneCentering curve-weave damping."""
    from opendbc.car import gen_empty_fingerprint
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
    from openpilot.selfdrive.modeld.constants import ModelConstants
    from openpilot.starpilot.lateral.lane_centering import LaneCenteringController
    from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import DRIVE, Frame, NOW

    # 1. Bookmark #1 (Seg 3): at standstill (v_ego=0.0, standstill=True) 4.9 m behind a stopped lead,
    #    radar_queue_pullup MUST NOT drop E2E shouldStop (zero ABS brake pumping at red lights!).
    fp_av = gen_empty_fingerprint()
    fp_av[0][0x5A] = 8
    cp_av = FordInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp_av, [], True, False, False)
    pl = LongitudinalPlanner(cp_av, init_v=0.0)
    for tick in range(6):
      now = NOW + (tick + 1) * 50_000_000
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
      sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
      sm['carState'].vEgo = 0.0
      sm['carState'].standstill = True
      sm['carState'].vCruise = 65.0
      sm['carState'].canValid = True
      sm['carControl'].longActive = True
      sm['selfdriveState'].experimentalMode = True
      sm['radarState'].leadOne.present = True
      sm['radarState'].leadOne.radar = True
      sm['radarState'].leadOne.modelProb = 0.9
      sm['radarState'].leadOne.dRel = 5.0
      sm['radarState'].leadOne.vLead = 0.0
      sm['radarState'].leadOne.yRel = 0.0
      sm['modelV2'].action.desiredAcceleration = -0.08
      sm['modelV2'].action.shouldStop = True
      sm['modelV2'].position.x = [0.0] * ModelConstants.IDX_N
      sm['modelV2'].position.t = list(ModelConstants.T_IDXS)
      sm['modelV2'].velocity.x = [0.0] * ModelConstants.IDX_N
      sm['modelV2'].orientationRate.z = [0.0] * ModelConstants.IDX_N
      sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, 1.0]
      pl.update(sm, now_ns=now, drive_id=DRIVE)
    self.assertTrue(pl.output_should_stop)

    # 2. Universal LaneCentering curve-weave detector: 0.0 on monotone curve drift, activates on >= 2
    #    AC offset reversals (>= 6.5 cm) around steady curve mean offset.
    lc = LaneCenteringController()
    lc._pingpong_base_dc = 0.0015
    # Monotone steady offset on curve -> 0.0 curve weave intensity
    for step in range(200):
      lc._position_clock += 0.05
      ch = lc._update_curve_weave_intensity(0.14, 19.0, 0.0015, 0.05)
      self.assertEqual(ch, 0.0)
    # 0.30 Hz curve-centered lateral weave (+-12 cm around +8 cm curve offset) -> ramps > 0.50
    for step in range(180):
      lc._position_clock += 0.05
      err = 0.08 + 0.12 * math.sin(2.0 * math.pi * 0.30 * (step * 0.05))
      ch = lc._update_curve_weave_intensity(err, 19.0, 0.0015, 0.05)
    self.assertGreater(ch, 0.50)

  def test_cycle17_ford_mache_standstill_resume_downhill_release_and_curve_speed(self):
    """Issues #24b, #26: Ford OP-long PCM standstill resume, downhill brake release, KF noise, and gentle 25 mph curves."""
    from types import SimpleNamespace
    from opendbc.can import CANParser
    from opendbc.car import Bus, gen_empty_fingerprint, structs
    from opendbc.car.ford.carcontroller import CarController
    from opendbc.car.ford.carstate import CarState
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR, DBC
    from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, lat_accel_limit_for_mass
    from openpilot.selfdrive.controls.lib.longcontrol import LongControl
    from openpilot.selfdrive.modeld.constants import ModelConstants
    from openpilot.starpilot.conditional_mode.projection import _ego_speed

    # 1. Ford Mach-E OP-long releases LongCtrlState.stopping -> pid when cruiseState.standstill is True
    #    and planner commands positive launch (clears AccStopMde_D_Rq==3 deadlock), staying stopped on blockers.
    fp = gen_empty_fingerprint()
    fp[0][0x5A] = 8
    fp[2].update({0x3D6: 8, 0x186: 8})
    cp = CarInterface.get_params(CAR.FORD_MUSTANG_MACH_E_MK1, fp, [], True, False, False)
    lc = LongControl(cp)
    cs = structs.CarState(canValid=True, standstill=True, vEgo=0.0, vEgoRaw=0.0, gearShifter='drive')
    cs.cruiseState.available = cs.cruiseState.enabled = cs.cruiseState.standstill = True
    for _ in range(10):
      lc.update(True, cs, -0.5, True, (-3.5, 2.0))
    self.assertEqual(lc.long_control_state, structs.CarControl.Actuators.LongControlState.stopping)
    # Brief 1-3 tick blip must NOT drop Ford Auto-Hold (Issue #27 post-stop push-forward fix)
    for _ in range(3):
      lc.update(True, cs, 0.9, False, (-3.5, 2.0))
    self.assertEqual(lc.long_control_state, structs.CarControl.Actuators.LongControlState.stopping)
    # Sustained 0.25 s (25 ticks @ 100 Hz) departure cleanly releases stopping -> pid
    out = 0.0
    for _ in range(25):
      out = lc.update(True, cs, 0.9, False, (-3.5, 2.0))
    self.assertEqual(lc.long_control_state, structs.CarControl.Actuators.LongControlState.pid)
    self.assertGreater(out, 0.2)
    # Must stay in stopping if brake is pressed or should_stop is True
    cs_brk = structs.CarState(canValid=True, standstill=True, vEgo=0.0, brakePressed=True, gearShifter='drive')
    cs_brk.cruiseState.available = cs_brk.cruiseState.enabled = cs_brk.cruiseState.standstill = True
    lc.update(True, cs_brk, 0.9, False, (-3.5, 2.0))
    self.assertEqual(lc.long_control_state, structs.CarControl.Actuators.LongControlState.stopping)

    # 2. Downhill standstill launch clears AccBrkPrchg_B_Rq / AccBrkDecel_B_Rq even when pitch pulls accel_pitch < -0.10
    state = CarState(cp)
    state.update(state.get_can_parsers(cp))
    controller = CarController(DBC[CAR.FORD_MUSTANG_MACH_E_MK1], cp)
    controller.precharge_request = True
    controller.brake_request = True
    parser = CANParser(DBC[CAR.FORD_MUSTANG_MACH_E_MK1][Bus.pt], [('ACCDATA', 50)], controller.CAN.main)
    cc = structs.CarControl(longActive=True, orientationNED=[0.0, -0.06, 0.0])  # ~-3.4 deg downhill
    cc.actuators.accel = 0.45
    cc.actuators.longControlState = 'pid'
    state.out = cs.as_reader()
    controller.frame = 0
    _, msgs = controller.update(cc.as_reader(), state, 20_000_000)
    parser.update([(20_000_000, [m for m in msgs if m[0] == 0x186])])
    self.assertEqual(parser.vl['ACCDATA']['AccStopStat_B_Rq'], 0)
    self.assertEqual(parser.vl['ACCDATA']['AccBrkPrchg_B_Rq'], 0)
    self.assertEqual(parser.vl['ACCDATA']['AccBrkDecel_B_Rq'], 0)

    # 3. Mach-E / Lightning firm-stop wheel-speed KF noise (-0.015..-0.11 m/s) clamps cleanly to 0.0 instead of None
    self.assertEqual(_ego_speed(SimpleNamespace(vEgo=-0.015, vEgoRaw=0.0, standstill=True)), 0.0)
    self.assertEqual(_ego_speed(SimpleNamespace(vEgo=-0.095, vEgoRaw=0.0, standstill=True)), 0.0)
    self.assertIsNone(_ego_speed(SimpleNamespace(vEgo=-0.015, vEgoRaw=0.2, standstill=False)))

    # 4. Gentle 25 mph (11.18 m/s) residential curve (curv=0.010 /m -> 1.25 m/s^2) on 2948 kg Lightning
    #    must not trigger sharp-curve braking or roll-biased E2E CurveSpeed offset.
    cs_mod = CurveSpeed(0.05, max_lat_accel=lat_accel_limit_for_mass(2948.0))
    v25 = 11.18
    m_res = SimpleNamespace(
      position=SimpleNamespace(x=[v25 * t for t in ModelConstants.T_IDXS], t=list(ModelConstants.T_IDXS)),
      velocity=SimpleNamespace(x=[v25] * ModelConstants.IDX_N),
      orientationRate=SimpleNamespace(z=[0.010 * v25] * ModelConstants.IDX_N),
    )
    cap = cs_mod.cruise_accel_cap(m_res, roll=0.05, v_ego=v25, a_cruise=0.5)
    self.assertTrue(cap is None or cap >= 0.0)
    self.assertEqual(cs_mod.update(m_res, roll=-0.08), 0.0)

  def test_cycle18_issue27_post_stop_push_forward_and_radar_rebound_fixes(self):
    """Issue #27: prevent post-stop push-forward from PID windup, radar rebound spikes, EV launch steps, and far-lead ForceStop resets."""
    from types import SimpleNamespace
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.ford.carcontroller import apply_ford_ev_standstill_launch_slew, apply_ford_standstill_breakaway_gas
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.radar_interface import RadarInterface
    from opendbc.car.ford.values import CAR
    from openpilot.selfdrive.controls.lib.longcontrol import LongControl
    from openpilot.starpilot.longitudinal.enhanced_stop import EnhancedStop, StopFrame, vehicle_tune

    # 1. Ford LongControl clears positive PID integrator hangover when finishing a stop (a_target <= 0, KF aEgo = -1.4)
    fp = gen_empty_fingerprint()
    fp[0][0x5A] = 8
    fp[2].update({0x3D6: 8, 0x186: 8})
    cp_lt = CarInterface.get_params(CAR.FORD_F_150_LIGHTNING_MK1, fp, [], True, False, False)
    lc = LongControl(cp_lt)
    lc.long_control_state = structs.CarControl.Actuators.LongControlState.pid
    lc.pid.i = 0.35
    cs_stop = structs.CarState(canValid=True, standstill=False, vEgo=0.20, vEgoRaw=0.0, aEgo=-1.4, gearShifter='drive')
    cs_stop.cruiseState.available = cs_stop.cruiseState.enabled = True
    out = lc.update(True, cs_stop, -0.05, False, (-3.5, 2.0))
    self.assertLessEqual(lc.pid.i, 0.0)
    self.assertLessEqual(out, 0.0)

    # 2. CAN-FD Steer_Assist_Data single-tick +0.1/+0.2 m stop rebound emits 0.0 m/s (no +2.0 m/s phantom lead departure)
    ri = RadarInterface(cp_lt)
    ri.generic_canfd_lead = True
    ri.rcp = SimpleNamespace(can_valid=True, vl={"Steer_Assist_Data": {
      "CmbbObjConfdnc_D_Stat": 3, "CmbbObjDistLong_L_Actl": 5.0, "CmbbObjDistLat_L_Actl": 0.0, "CmbbObjRelLong_V_Actl": 0.0,
    }})
    ri._update_generic_steer_assist()
    # Brake-dive rebound +0.1 m on tick 1 after stop
    ri.rcp.vl["Steer_Assist_Data"]["CmbbObjDistLong_L_Actl"] = 5.1
    ri._update_generic_steer_assist()
    self.assertEqual(ri.pts[0].vRel, 0.0)
    # Rebound settles back -0.1 m -> still 0.0
    ri.rcp.vl["Steer_Assist_Data"]["CmbbObjDistLong_L_Actl"] = 5.0
    ri._update_generic_steer_assist()
    self.assertEqual(ri.pts[0].vRel, 0.0)
    # Sustained real departure (+0.15 m per 50 ms = 3.0 m/s over >=4 ticks) registers crisply!
    ri.v_rel_history.clear()
    for step in range(1, 5):
      ri.rcp.vl["Steer_Assist_Data"]["CmbbObjDistLong_L_Actl"] = 5.0 + 0.15 * step
      ri._update_generic_steer_assist()
    self.assertGreater(ri.pts[0].vRel, 2.5)

    # 3. Lightning EV standstill launch slew caps +3.5 m/s^2 step to <= 1.00 m/s^2 and slews cleanly;
    #    breakaway refuses firing behind a stopped car at 6.5 m.
    gas_st, seed_st = apply_ford_ev_standstill_launch_slew(
      3.5, 0.0, 0.0, CAR.FORD_F_150_LIGHTNING_MK1,
      long_active=True, stopping=False, standstill=True, gas_pressed=False, brake_pressed=False,
    )
    self.assertLessEqual(gas_st, 1.00)
    gas_roll, _ = apply_ford_ev_standstill_launch_slew(
      3.5, seed_st, 0.2, CAR.FORD_F_150_LIGHTNING_MK1,
      long_active=True, stopping=False, standstill=False, gas_pressed=False, brake_pressed=False,
    )
    self.assertLess(gas_roll, 1.00)
    g_brk, a_brk = apply_ford_standstill_breakaway_gas(
      0.0, 0.0, 0.8, CAR.FORD_F_150_LIGHTNING_MK1,
      long_active=True, stopping=False, standstill=True, brake_pressed=False, gas_pressed=False,
      fcw_active=False, radar_valid=True, lead_one=(6.5, 0.0, 0.1), accel_max=3.5,
    )
    self.assertEqual(g_brk, 0.0)

    # 4. EnhancedStop active forcing stop arriving at standstill does NOT wipe for a far-side car 35 m away!
    es = EnhancedStop()
    es.forcing = True
    es.previously_enabled = True
    es.timer = 1.0
    t_ns = 10_000_000_000
    plan = es.step(StopFrame(
      model_ns=t_ns, speed_mps=0.0, horizon_m=4.0, light=True,
      raw_model_stopped=True, model_should_stop=True, standstill=True,
      enabled=True, pedal_override=False, tracking_lead=False,
      lead_present=True, lead_distance_m=35.0, lead_speed_mps=0.0,
      driving_in_curve=False, road_curvature=0.0, blinker=False,
      steering_angle_deg=0.0,
    ), vehicle_tune(CAR.FORD_F_150_LIGHTNING_MK1))
    self.assertTrue(plan.should_stop)

  def test_cycle19_drive39_chronos_longitudinal_fixes_and_safety_invariants(self):
    """Drive 39 longitudinal fixes: vision-frame PersonalityAccelBoost, clear-straight Encouragement,
    radar-confirmed moving-lead E2E headway floor (with red-light/relaxed/curve/emergency invariants),
    and lead-gated early-stop preview."""
    from opendbc.car import gen_empty_fingerprint
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
    from openpilot.selfdrive.controls.lib.personality_accel_boost import PersonalityAccelBoost
    from openpilot.selfdrive.modeld.constants import ModelConstants
    from openpilot.starpilot.longitudinal.encouragement import Encouragement
    from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import DRIVE, Frame, NOW

    fp_av = gen_empty_fingerprint()
    fp_av[0][0x5A] = 8
    cp_av = FordInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp_av, [], True, False, False)

    # 1. PersonalityAccelBoost uses modelV2.velocity.x[0] reference frame (Drive 39 Seg 21: dv=-0.6 m/s)
    boost = PersonalityAccelBoost()
    for tick in range(40):
      sm = Frame()
      sm['selfdriveState'].personality = 'aggressive'
      sm['carState'].vEgo = 30.6
      sm['modelV2'].velocity.x = [30.0] * ModelConstants.IDX_N
      sm['modelV2'].position.x = [30.15 * t for t in ModelConstants.T_IDXS]
      sm['modelV2'].position.t = list(ModelConstants.T_IDXS)
      out = boost.update(sm, -0.02, 0.0)
    self.assertGreater(out, 0.08)
    # Slowdown in vision frame immediately drops boost to 0
    sm['modelV2'].position.x = [24.0 * t for t in ModelConstants.T_IDXS]
    for _ in range(30):
      out_slow = boost.update(sm, -0.40, 0.0)
    self.assertAlmostEqual(out_slow, -0.40, places=3)

    # 2. Encouragement recovers Chronos's -0.19 m/s^2 clear straight drag (Drive 39 Seg 4)
    #    while -0.25 real braking and curves still yield immediately.
    enc = Encouragement()
    for tick in range(100):
      now = NOW + (tick + 1) * 50_000_000
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
      sm.freq_ok = dict.fromkeys(sm, True)
      sm['selfdriveState'].experimentalMode = True
      sm['carState'].vEgo = 18.8
      sm['carState'].aEgo = 0.0
      sm['modelV2'].velocity.x = [18.4] * ModelConstants.IDX_N
      sm['modelV2'].orientationRate.z = [0.001] * ModelConstants.IDX_N
      sm['radarState'].leadOne.present = sm['radarState'].leadTwo.present = False
      out_enc = enc.update(sm, cp_av, now_ns=now, drive_id=DRIVE, dt=0.05, target_speed=20.12,
                           model_accel=-0.19, mpc_accel=0.8, cruise_accel=0.8, lateral_accel=0.05,
                           blocked=False, converge=True, uncapped=True)
    self.assertGreater(out_enc, 0.30)
    # Real braking (-0.25) resets boost immediately
    now_b = NOW + 101 * 50_000_000
    sm.logMonoTime = dict.fromkeys(sm, now_b - 5_000_000)
    out_brk = enc.update(sm, cp_av, now_ns=now_b, drive_id=DRIVE, dt=0.05, target_speed=20.12,
                         model_accel=-0.25, mpc_accel=0.8, cruise_accel=0.8, lateral_accel=0.05,
                         blocked=False, converge=True, uncapped=True)
    self.assertAlmostEqual(out_brk, -0.25, places=4)
    self.assertEqual(enc.boost, 0.0)

    # 3. Radar-confirmed moving-lead E2E headway floor + safety invariants (Drive 39/3a Seg 33/34/35/36/37)
    def _run_follow(*, personality='aggressive', d_rel=38.0, v_lead=17.6, horizon_m=170.0,
                    a_e2e=-0.35, yaw_z=0.001, radar=True, allow_thr_prob=0.90,
                    lead_two_d_rel=None):
      pl = LongitudinalPlanner(cp_av, init_v=17.0)
      for tick in range(5):
        now = NOW + (tick + 1) * 50_000_000
        sm = Frame()
        sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
        sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
        sm.freq_ok = dict.fromkeys(sm, True)
        sm['carState'].vEgo = 17.0
        sm['carState'].aEgo = 0.0
        sm['carState'].vCruise = 72.4
        sm['carState'].canValid = True
        sm['carControl'].longActive = True
        sm['selfdriveState'].experimentalMode = True
        sm['selfdriveState'].personality = personality
        lead = sm['radarState'].leadOne
        lead.present, lead.radar, lead.modelProb = True, radar, 0.99
        lead.dRel, lead.vLead, lead.vLeadK, lead.vRel, lead.aLeadK, lead.yRel = d_rel, v_lead, v_lead, v_lead - 17.0, 0.0, 0.1
        # Real radard sets leadTwo = leadOne (d2 == d1) on single-car following!
        l2 = sm['radarState'].leadTwo
        if lead_two_d_rel is None:
          l2.present, l2.dRel, l2.vLead, l2.vLeadK = True, d_rel, v_lead, v_lead
        elif lead_two_d_rel < 0.0:
          l2.present = False
        else:
          l2.present, l2.dRel, l2.vLead, l2.vLeadK = True, lead_two_d_rel, v_lead, v_lead
        sm['modelV2'].action.desiredAcceleration = a_e2e
        sm['modelV2'].action.shouldStop = False
        sm['modelV2'].position.x = [horizon_m * t / ModelConstants.T_IDXS[-1] for t in ModelConstants.T_IDXS]
        sm['modelV2'].position.t = list(ModelConstants.T_IDXS)
        sm['modelV2'].velocity.x = [17.0] * ModelConstants.IDX_N
        sm['modelV2'].orientationRate.z = [yaw_z] * ModelConstants.IDX_N
        sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, allow_thr_prob]
        pl.update(sm, now_ns=now, drive_id=DRIVE)
      return pl.output_a_target

    # Excess headway behind moving radar lead (with real radard duplicate leadTwo d2==d1, Drive 3a Seg 36!) -> closes smoothly (> 0)
    self.assertGreater(_run_follow(d_rel=64.0, v_lead=18.3, a_e2e=-0.16), 0.25)
    # Distinct closer cut-in leadTwo (d2 = d1 - 10 m) -> floor vetoes and keeps E2E braking!
    self.assertLess(_run_follow(d_rel=64.0, lead_two_d_rel=54.0, a_e2e=-0.35), -0.30)
    # Red light between ego and lead (horizon=25 m < dRel+20) -> full E2E braking preserved!
    self.assertLess(_run_follow(horizon_m=25.0), -0.30)
    # Relaxed personality -> never pushes closer
    self.assertLess(_run_follow(personality='relaxed'), -0.30)
    # Emergency E2E braking (-2.2 m/s^2) -> untouched
    self.assertLess(_run_follow(a_e2e=-2.2), -2.0)
    # Stopped lead (v_lead=0.0) -> floor inactive
    self.assertLess(_run_follow(v_lead=0.0, d_rel=45.0, a_e2e=-0.80), -0.70)
    # Curve ahead (yaw_z*v = 1.36 >= 1.0) -> floor inactive
    self.assertLess(_run_follow(yaw_z=0.08), -0.30)
    # Vision-only lead (radar=False) -> floor inactive
    self.assertLess(_run_follow(radar=False), -0.30)

    # 4. Early-stop preview does NOT pile extra braking behind a radar-tracked lead (Drive 39 Seg 35)
    t_idxs = ModelConstants.T_IDXS
    v_stop = [max(0.0, 16.0 - 1.75 * t) for t in t_idxs]
    pl_lead = LongitudinalPlanner(cp_av, init_v=16.0)
    pl_lead.a_desired = pl_lead.output_a_target = -0.55
    for tick in range(4):
      now = NOW + (tick + 1) * 50_000_000
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
      sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
      sm['carState'].vEgo = 16.0
      sm['carState'].aEgo = -0.55
      sm['carState'].vCruise = 72.0
      sm['carState'].canValid = True
      sm['carControl'].longActive = True
      sm['selfdriveState'].experimentalMode = True
      sm['selfdriveState'].personality = 'relaxed'
      lead = sm['radarState'].leadOne
      lead.present, lead.radar, lead.modelProb = True, True, 0.99
      lead.dRel, lead.vLead, lead.vLeadK, lead.vRel, lead.aLeadK, lead.yRel = 42.0, 14.0, 14.0, -2.0, -0.5, 0.0
      sm['radarState'].leadTwo.present = False
      sm['modelV2'].action.desiredAcceleration = -0.55
      sm['modelV2'].action.shouldStop = False
      sm['modelV2'].position.x = [16.0 * t for t in t_idxs]
      sm['modelV2'].position.t = list(t_idxs)
      sm['modelV2'].velocity.x = list(v_stop)
      sm['modelV2'].orientationRate.z = [0.0] * ModelConstants.IDX_N
      sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, 1.0]
      pl_lead.update(sm, now_ns=now, drive_id=DRIVE)
    self.assertGreaterEqual(pl_lead.output_a_target, -0.60)

  def test_cycle19b_hard_manual_turn_zero_brake_coast_and_fast_eps_yield(self):
    """Hard manual turn takeover (Drive 39 Seg 6/11): zero-brake foot-off-gas coast in CurveSpeed,
    LongitudinalPlanner (preserving lead/stop/FCW safety), FordManualTurnCoastGuard, and 0.15 s
    fast EPS Mode-0 yield in StratosphereController."""
    from types import SimpleNamespace
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.ford.carcontroller import FordManualTurnCoastGuard
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR, CarControllerParams
    from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
    from openpilot.selfdrive.modeld.constants import ModelConstants
    from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import DRIVE, Frame, NOW
    from openpilot.starpilot.tests.test_stratosphere_controller import _make_ctrl

    fp_av = gen_empty_fingerprint()
    fp_av[0][0x5A] = 8
    cp_av = FordInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp_av, [], True, False, False)

    # 1. CurveSpeed.cruise_accel_cap switches from -1.25 m/s^2 sharp-curve brake to -0.10 m/s^2 coast
    t_idxs = ModelConstants.T_IDXS
    def _curve_model(v, k):
      return SimpleNamespace(
        position=SimpleNamespace(x=[v * t for t in t_idxs], t=list(t_idxs)),
        velocity=SimpleNamespace(x=[v] * len(t_idxs)),
        orientationRate=SimpleNamespace(z=[k * v] * len(t_idxs)),
      )
    cs_mod = CurveSpeed(0.05, max_lat_accel=1.95)
    for _ in range(35):
      cap_auto = cs_mod.cruise_accel_cap(_curve_model(11.0, 0.025), 0.0, 11.0, 0.0, manual_turn_coast=False)
    self.assertLess(cap_auto, -0.80)
    for _ in range(10):
      cap_manual = cs_mod.cruise_accel_cap(_curve_model(11.0, 0.025), 0.0, 11.0, 0.0, manual_turn_coast=True)
    self.assertAlmostEqual(cap_manual, -0.10, places=3)

    # 2. LongitudinalPlanner releases E2E/curve turn braking into -0.10 m/s^2 zero-brake coast on a
    #    clear hard manual right turn (Drive 39 Seg 11: ang=-124 deg, bl=1, no-lead), while preserving
    #    100% braking behind a close slowing lead (Seg 6), on shouldStop, and on emergency E2E <= -3.0.
    def _run_manual_turn(*, ang=-124.0, sp=True, bl=True, a_e2e=-1.60, horizon_m=28.0,
                         should_stop=False, has_lead=False):
      pl = LongitudinalPlanner(cp_av, init_v=7.5, init_a=-1.0)
      pl.output_a_target = -1.0
      for tick in range(8):
        now = NOW + (tick + 1) * 50_000_000
        sm = Frame()
        sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
        sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
        sm.freq_ok = dict.fromkeys(sm, True)
        sm['carState'].vEgo = 7.5
        sm['carState'].aEgo = -0.5
        sm['carState'].vCruise = 72.4
        sm['carState'].steeringAngleDeg = ang
        sm['carState'].steeringPressed = sp
        sm['carState'].rightBlinker = bl
        sm['carState'].canValid = True
        sm['carControl'].longActive = True
        sm['selfdriveState'].experimentalMode = True
        sm['selfdriveState'].personality = 'aggressive'
        l1 = sm['radarState'].leadOne
        if has_lead:
          l1.present, l1.radar, l1.modelProb = True, True, 0.99
          l1.dRel, l1.vLead, l1.vLeadK, l1.vRel, l1.aLeadK, l1.yRel = 7.5, 4.0, 4.0, -3.5, -1.0, 0.0
        else:
          l1.present = False
        sm['radarState'].leadTwo.present = False
        sm['modelV2'].action.desiredAcceleration = a_e2e
        sm['modelV2'].action.shouldStop = should_stop
        sm['modelV2'].position.x = [horizon_m * t / ModelConstants.T_IDXS[-1] for t in ModelConstants.T_IDXS]
        sm['modelV2'].position.t = list(ModelConstants.T_IDXS)
        sm['modelV2'].velocity.x = [7.5] * ModelConstants.IDX_N
        sm['modelV2'].orientationRate.z = [0.25] * ModelConstants.IDX_N
        sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, 0.2]
        pl.update(sm, now_ns=now, drive_id=DRIVE)
      return pl.output_a_target

    # Clear hard right turn -> smooth coast at -0.10 (no -1.60 brake slam!)
    self.assertAlmostEqual(_run_manual_turn(), -0.10, places=3)
    # Close slower lead ahead -> radar MPC keeps full braking authority!
    self.assertLess(_run_manual_turn(has_lead=True), -0.60)
    # Stop sign / red light shouldStop -> full braking preserved!
    self.assertLess(_run_manual_turn(should_stop=True), -1.00)
    # Emergency AEB slam (-3.2 m/s^2) or imminent obstacle (< 12 m) -> full braking preserved!
    self.assertLess(_run_manual_turn(a_e2e=-3.2), -2.50)
    self.assertLess(_run_manual_turn(horizon_m=9.0), -1.00)

    # 3. FordManualTurnCoastGuard: feathers gas -> INACTIVE_GAS during hard turn, holds hysteresis down to 25 deg,
    #    ramps back smoothly over 0.35 s after unwinding, and resets immediately on FCW / pedal press.
    mtg = FordManualTurnCoastGuard()
    kw = dict(long_active=True, stopping=False, fcw=False, gas_pressed=False, brake_pressed=False,
              steering_pressed=True, blinker=True, dt=0.02)
    g1, active1 = mtg.update(0.8, 8.0, -40.0, CAR.LINCOLN_AVIATOR_MK2, **kw)
    self.assertTrue(active1)
    self.assertLess(g1, 0.8)
    for _ in range(10):
      g_coast, active_c = mtg.update(0.8, 8.0, -90.0, CAR.LINCOLN_AVIATOR_MK2, **kw)
    self.assertTrue(active_c)
    self.assertEqual(g_coast, CarControllerParams.INACTIVE_GAS)
    # Hysteresis: 30 deg stays coasting; unwinding to 20 deg releases into smooth ramp-back
    g_hyst, active_h = mtg.update(0.8, 8.0, -30.0, CAR.LINCOLN_AVIATOR_MK2, **kw)
    self.assertTrue(active_h)
    self.assertEqual(g_hyst, CarControllerParams.INACTIVE_GAS)
    g_rel, active_r = mtg.update(0.8, 8.0, -20.0, CAR.LINCOLN_AVIATOR_MK2, **kw)
    self.assertFalse(active_r)
    self.assertGreater(g_rel, 0.0)
    self.assertLess(g_rel, 0.20)
    # FCW resets immediately
    mtg.update(0.8, 8.0, -90.0, CAR.LINCOLN_AVIATOR_MK2, **kw)
    g_fcw, active_fcw = mtg.update(0.8, 8.0, -90.0, CAR.LINCOLN_AVIATOR_MK2, **{**kw, "fcw": True})
    self.assertFalse(active_fcw)
    self.assertEqual(g_fcw, 0.8)

    # 4. StratosphereController fast 0.15 s Mode-0 yield on blinker-confirmed right turn (-40 deg)
    #    and holds Mode 0 even if torque relaxes while still cranked (-80 deg), resuming smoothly < 45 deg.
    ctrl = _make_ctrl(CAR.LINCOLN_AVIATOR_MK2)
    ctrl.autotuner = None
    cc = structs.CarControl.new_message(enabled=True, latActive=True)
    cc.actuators.curvature = 0.015
    for _ in range(20):  # 0.20 s @ 100 Hz (much faster than legacy 1.5-3.0 s fight!)
      cs_turn = SimpleNamespace(
        out=structs.CarState.new_message(
          vEgo=8.0, vEgoRaw=8.0, yawRate=0.0, steeringAngleDeg=-42.0,
          steeringTorque=-1.8, steeringPressed=True, rightBlinker=True, canValid=True,
        ).as_reader(),
        eps_current_amps=12.0, eps_module_stat=2, eps_voltage_v=14.1,
        lat_ctl_telemetry_seen=True, lat_ctl_ste_stat=2, lat_ctl_lim_stat=2, chassis_drive_mode=0,
      )
      res = ctrl.update_angle_strategy(cc.as_reader(), cs_turn, cc.as_reader().actuators)
    self.assertTrue(ctrl.angle_human_turn_active)
    self.assertEqual(res.path_angle, 0.0)
    self.assertEqual(res.ramp_type, 0)
    # Relaxing torque momentarily while still cranked at -80 deg stays in Mode 0 (no mid-apex snap!)
    cs_mid = SimpleNamespace(
      out=structs.CarState.new_message(
        vEgo=8.0, vEgoRaw=8.0, yawRate=0.0, steeringAngleDeg=-80.0,
        steeringTorque=-0.4, steeringPressed=False, rightBlinker=True, canValid=True,
      ).as_reader(),
      eps_current_amps=8.0, eps_module_stat=2, eps_voltage_v=14.1,
      lat_ctl_telemetry_seen=True, lat_ctl_ste_stat=0, lat_ctl_lim_stat=0, chassis_drive_mode=0,
    )
    res_mid = ctrl.update_angle_strategy(cc.as_reader(), cs_mid, cc.as_reader().actuators)
    self.assertTrue(ctrl.angle_human_turn_active)
    self.assertEqual(res_mid.path_angle, 0.0)
    self.assertEqual(res_mid.ramp_type, 0)
    # Unwound to -12 deg and torque released -> smoothly resumes with Nexteer ramp_type=3
    cs_done = SimpleNamespace(
      out=structs.CarState.new_message(
        vEgo=8.0, vEgoRaw=8.0, yawRate=0.0, steeringAngleDeg=-12.0,
        steeringTorque=0.1, steeringPressed=False, rightBlinker=False, canValid=True,
      ).as_reader(),
      eps_current_amps=6.0, eps_module_stat=2, eps_voltage_v=14.1,
      lat_ctl_telemetry_seen=True, lat_ctl_ste_stat=0, lat_ctl_lim_stat=0, chassis_drive_mode=0,
    )
    res_done = ctrl.update_angle_strategy(cc.as_reader(), cs_done, cc.as_reader().actuators)
    self.assertFalse(ctrl.angle_human_turn_active)
    self.assertEqual(res_done.ramp_type, 3)

  def test_cycle22_drive3b_longitudinal_and_issue28_lane_change_and_cold_wake_fixes(self):
    """Cycle-22 (Issues #28 & #29, Drive 3b): standstill crawl-up release & faster Ford Auto-Hold resume,
    radar floor range/closing-speed/slew guard, heavy-SUV interstate sweeper + open-road encouragement,
    Ford braking PID overshoot clamp, lane-change flicker hysteresis, and Lightning cold-wake recovery."""
    from types import SimpleNamespace
    from unittest import mock
    from opendbc.car import car_helpers, gen_empty_fingerprint, structs
    from opendbc.car.can_definitions import CanData
    from opendbc.car.ford.discovery import NORMAL_BUS0_LAYOUT
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR
    from openpilot.cereal import log
    from openpilot.common.constants import CV
    from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, lat_accel_limit_for_mass
    from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
    from openpilot.selfdrive.controls.lib.longcontrol import LongControl
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
    from openpilot.selfdrive.modeld.constants import ModelConstants
    from openpilot.starpilot.lateral.adjacent_lane_evidence import adjacent_lane_available
    from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy
    from openpilot.starpilot.longitudinal.encouragement import Encouragement
    from openpilot.starpilot.longitudinal.extension import LongitudinalContext
    from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import DRIVE, Frame, NOW

    fp_av = gen_empty_fingerprint()
    fp_av[0][0x5A] = 8
    cp_av = FordInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp_av, [], True, False, False)

    # 1. Standstill crawl-up deadlock fix (Drive 3b Seg 48): when stopped at rest (a_prev=0) and
    #    a lead creeps out to 7.8 m, MPC must NOT be zeroed by the stop-achievement guard, and
    #    standstill_queue_crawl_ok releases shouldStop cleanly (while 5.0 m stopped lead stays held).
    def _run_standstill_lead(d_rel, v_lead, a_e2e=0.14, e2e_stop=False):
      pl = LongitudinalPlanner(cp_av, init_v=0.0, init_a=0.0)
      pl.output_a_target = 0.0
      for tick in range(8):
        now = NOW + (tick + 1) * 50_000_000
        sm = Frame()
        sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
        sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
        sm.freq_ok = dict.fromkeys(sm, True)
        sm['carState'].vEgo = 0.0
        sm['carState'].standstill = True
        sm['carState'].vCruise = 48.0
        sm['carState'].canValid = True
        sm['carControl'].longActive = True
        sm['selfdriveState'].experimentalMode = True
        sm['selfdriveState'].personality = 'aggressive'
        l1 = sm['radarState'].leadOne
        l1.present, l1.radar, l1.modelProb = True, True, 0.99
        l1.dRel, l1.vLead, l1.vLeadK, l1.vRel, l1.aLeadK, l1.yRel = d_rel, v_lead, v_lead, v_lead, 0.2, 0.0
        sm['radarState'].leadTwo.present = False
        sm['modelV2'].action.desiredAcceleration = a_e2e
        sm['modelV2'].action.shouldStop = e2e_stop
        sm['modelV2'].position.x = [0.0] * ModelConstants.IDX_N
        sm['modelV2'].position.t = list(ModelConstants.T_IDXS)
        sm['modelV2'].velocity.x = [0.0] * ModelConstants.IDX_N
        sm['modelV2'].orientationRate.z = [0.0] * ModelConstants.IDX_N
        sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, 1.0]
        pl.update(sm, now_ns=now, drive_id=DRIVE)
      return pl.output_a_target, pl.output_should_stop

    a_crawl, stop_crawl = _run_standstill_lead(7.8, 1.0, a_e2e=0.18, e2e_stop=False)
    self.assertFalse(stop_crawl)
    self.assertGreater(a_crawl, 0.12)
    _, stop_close = _run_standstill_lead(5.0, 0.0, a_e2e=-0.08, e2e_stop=True)
    self.assertTrue(stop_close)

    # 1b. Ford PCM Auto-Hold resume: releases in 12 ticks (0.12 s) at 6.5 m wide gap & a_target=0.14,
    #     still blocks 3-tick blips and close stopped leads (< 5.2 m).
    lc = LongControl(cp_av)
    cs_st = structs.CarState(canValid=True, standstill=True, vEgo=0.0, vEgoRaw=0.0, gearShifter='drive')
    cs_st.cruiseState.available = cs_st.cruiseState.enabled = cs_st.cruiseState.standstill = True
    lc.update(True, cs_st, -0.5, True, (-3.5, 2.0))
    ctx_close = LongitudinalContext(leads=(SimpleNamespace(present=True, dRel=4.8, vLead=0.0),))
    for _ in range(25):
      lc.update(True, cs_st, 0.25, False, (-3.5, 2.0), context=ctx_close)
    self.assertEqual(lc.long_control_state, structs.CarControl.Actuators.LongControlState.stopping)
    ctx_wide = LongitudinalContext(leads=(SimpleNamespace(present=True, dRel=6.5, vLead=0.0),))
    for _ in range(3):
      lc.update(True, cs_st, 0.14, False, (-3.5, 2.0), context=ctx_wide)
    self.assertEqual(lc.long_control_state, structs.CarControl.Actuators.LongControlState.stopping)
    for _ in range(10):
      lc.update(True, cs_st, 0.14, False, (-3.5, 2.0), context=ctx_wide)
    self.assertEqual(lc.long_control_state, structs.CarControl.Actuators.LongControlState.pid)

    # 2. Radar headway floor surge guard (Drive 3b Seg 38): distant slower radar lead (128 m, 35 mph
    #    vs ego 50 mph) must NEVER trigger a +1.31 m/s^2 throttle surge; valid close-up slews smoothly.
    pl_far = LongitudinalPlanner(cp_av, init_v=22.3, init_a=-0.19)
    pl_far.output_a_target = -0.19
    for tick in range(5):
      now = NOW + (tick + 1) * 50_000_000
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
      sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
      sm.freq_ok = dict.fromkeys(sm, True)
      sm['carState'].vEgo = 22.3
      sm['carState'].aEgo = -0.19
      sm['carState'].vCruise = 88.5
      sm['carState'].canValid = True
      sm['carControl'].longActive = True
      sm['selfdriveState'].experimentalMode = True
      sm['selfdriveState'].personality = 'aggressive'
      l1 = sm['radarState'].leadOne
      l1.present, l1.radar, l1.modelProb = True, True, 0.70
      l1.dRel, l1.vLead, l1.vLeadK, l1.vRel, l1.aLeadK, l1.yRel = 128.0, 15.8, 15.8, -6.5, 0.0, 1.0
      sm['radarState'].leadTwo.present = False
      sm['modelV2'].action.desiredAcceleration = -0.16
      sm['modelV2'].action.shouldStop = False
      sm['modelV2'].position.x = [200.0 * t / ModelConstants.T_IDXS[-1] for t in ModelConstants.T_IDXS]
      sm['modelV2'].position.t = list(ModelConstants.T_IDXS)
      sm['modelV2'].velocity.x = [22.3] * ModelConstants.IDX_N
      sm['modelV2'].orientationRate.z = [0.0005] * ModelConstants.IDX_N
      sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, 0.9]
      pl_far.update(sm, now_ns=now, drive_id=DRIVE)
    self.assertLess(pl_far.output_a_target, 0.0)

    # 3. Heavy-SUV interstate sweeper (Drive 3b Seg 33) & open-road encouragement (Seg 2 & 35)
    cs_mod = CurveSpeed(0.05, max_lat_accel=lat_accel_limit_for_mass(2356.0))
    v73 = 32.6
    m_hwy = SimpleNamespace(
      position=SimpleNamespace(x=[v73 * t for t in ModelConstants.T_IDXS], t=list(ModelConstants.T_IDXS)),
      velocity=SimpleNamespace(x=[v73] * ModelConstants.IDX_N),
      orientationRate=SimpleNamespace(z=[0.0015 * v73] * ModelConstants.IDX_N),
    )
    self.assertIsNone(cs_mod.cruise_accel_cap(m_hwy, roll=0.0, v_ego=v73, a_cruise=0.05))
    # Seg 35: 71 mph open straight highway Chronos -0.40 drag with flat 4 s forecast recovers smoothly
    enc_hwy = Encouragement()
    for tick in range(100):
      now = NOW + (tick + 1) * 50_000_000
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
      sm.freq_ok = dict.fromkeys(sm, True)
      sm['selfdriveState'].experimentalMode = True
      sm['carState'].vEgo = 31.2
      sm['carState'].aEgo = -0.1
      sm['modelV2'].velocity.x = [31.2] * ModelConstants.IDX_N
      sm['modelV2'].orientationRate.z = [0.0003] * ModelConstants.IDX_N
      sm['radarState'].leadOne.present = sm['radarState'].leadTwo.present = False
      out_hwy = enc_hwy.update(sm, cp_av, now_ns=now, drive_id=DRIVE, dt=0.05, target_speed=32.2,
                               model_accel=-0.40, mpc_accel=0.8, cruise_accel=0.8, lateral_accel=0.25,
                               blocked=False, converge=True, uncapped=True)
    self.assertGreater(out_hwy, 0.0)

    # 4. Ford braking PID overshoot clamp & fast release unwind (Drive 3b Seg 9 & 42)
    lc_brk = LongControl(cp_av)
    lc_brk.long_control_state = structs.CarControl.Actuators.LongControlState.pid
    cs_brk = structs.CarState(canValid=True, standstill=False, vEgo=12.0, aEgo=-1.9, gearShifter='drive')
    cs_brk.cruiseState.available = cs_brk.cruiseState.enabled = True
    for _ in range(200):
      out_b = lc_brk.update(True, cs_brk, -2.4, False, (-3.5, 2.0))
    self.assertGreaterEqual(lc_brk.pid.i, -0.21)
    self.assertGreaterEqual(out_b, -2.62)
    # Emergency fade (aEgo=-0.8 vs a_target=-2.4 -> error=-1.6) unlocks deeper integrator authority
    cs_fade = structs.CarState(canValid=True, standstill=False, vEgo=12.0, aEgo=-0.8, gearShifter='drive')
    cs_fade.cruiseState.available = cs_fade.cruiseState.enabled = True
    for _ in range(100):
      lc_brk.update(True, cs_fade, -2.4, False, (-3.5, 2.0))
    self.assertLess(lc_brk.pid.i, -0.30)

    # 5. Issue #28 lane-change availability flicker fix: smooth outer prob blend + hysteresis + UI hold
    def _line(y):
      return SimpleNamespace(x=ModelConstants.X_IDXS, y=[y] * ModelConstants.IDX_N)
    m_lc = SimpleNamespace(
      laneLines=[_line(-4.2), _line(-1.8), _line(1.8), _line(4.2)],
      laneLineProbs=[0.52, 0.9, 0.9, 0.52], laneLineStds=[0.1] * 4,
      roadEdges=[_line(-5.1), _line(5.1)], roadEdgeStds=[0.1] * 2,
    )
    # Outer prob=0.52 blends edge_width (3.3 m) & lane_width (2.4 m) -> 3.05 m >= 2.74 m (no 0.50 cliff!)
    self.assertTrue(adjacent_lane_available(m_lc, -1, 2.7432))
    # Hysteresis=0.20 holds marginal 2.62 m dip open while rejecting narrow 2.2 m shoulder
    m_dip = SimpleNamespace(
      laneLines=[_line(-4.42), _line(-1.8), _line(1.8), _line(4.42)],
      laneLineProbs=[0.9, 0.9, 0.9, 0.9], laneLineStds=[0.1] * 4,
      roadEdges=[_line(-4.42), _line(4.42)], roadEdgeStds=[0.1] * 2,
    )
    self.assertFalse(adjacent_lane_available(m_dip, -1, 2.7432, hysteresis_m=0.0))
    self.assertTrue(adjacent_lane_available(m_dip, -1, 2.7432, hysteresis_m=0.20))
    m_narrow = SimpleNamespace(
      laneLines=[_line(-4.0), _line(-1.8), _line(1.8), _line(4.0)],
      laneLineProbs=[0.9, 0.9, 0.9, 0.9], laneLineStds=[0.1] * 4,
      roadEdges=[_line(-4.0), _line(4.0)], roadEdgeStds=[0.1] * 2,
    )
    self.assertFalse(adjacent_lane_available(m_narrow, -1, 2.7432, hysteresis_m=0.20))

    # DesireHelper UI status holds "waitingForDelay" across <= 6 transient False frames, drops on 7th,
    # and drops immediately on blindspot.
    dh = DesireHelper(LaneChangePolicy(True, 0.0, False, True, 1.0, 2.7432))
    c_left = SimpleNamespace(vEgo=30 * CV.MPH_TO_MS, leftBlinker=True, rightBlinker=False,
                             steeringPressed=False, steeringTorque=0.0, leftBlindspot=False, rightBlindspot=False)
    dh.update(c_left, True, 1.0, auto_evidence=True, engaged=True)
    dh.update(c_left, True, 1.0, auto_evidence=True, engaged=True)
    self.assertEqual(dh.auto_status, "waitingForDelay")
    for _ in range(6):
      dh.update(c_left, True, 1.0, auto_evidence=False, engaged=True)
      self.assertEqual(dh.auto_status, "waitingForDelay")
    dh.update(c_left, True, 1.0, auto_evidence=False, engaged=True)
    self.assertEqual(dh.auto_status, "laneUnavailable")
    dh.update(c_left, True, 1.0, auto_evidence=True, engaged=True)
    self.assertEqual(dh.auto_status, "waitingForDelay")
    c_bs = SimpleNamespace(**{**c_left.__dict__, "leftBlindspot": True})
    dh.update(c_bs, True, 1.0, auto_evidence=False, engaged=True)
    self.assertEqual(dh.auto_status, "blindspotBlocked")

    # 6. Issue #28 Lightning cold-wake recovery: bus silent during initial 0.12 s passive window ->
    #    OBD mux full_scan yields empty FW -> once OBD mux turns OFF for can_fingerprint, Ford bus
    #    wakes up and normal-bus Ford retry identifies FORD_F_150_LIGHTNING_MK1 on the first boot!
    class _MiniFordEcus:
      def __init__(self, firmware, background, vin):
        self.clock = 100.0
        self.vin = vin
        self.versions = dict(firmware)
        self.background = background
        self.queued = []
        self.pending = {}
        self.mux_calls = []
        self.sent = []

      def sleep(self, seconds):
        self.clock += seconds

      def _reply(self, address, payload, *, bus=0):
        if len(payload) < 8:
          frames = [bytes([len(payload)]) + payload]
        else:
          frames = [bytes([0x10 | (len(payload) >> 8), len(payload) & 0xFF]) + payload[:6]]
          frames += [bytes([0x20 | (idx & 15)]) + payload[off:off + 7]
                     for idx, off in enumerate(range(6, len(payload), 7), 1)]
        self.queued.append(CanData(address + 8, frames[0].ljust(8, b'\0'), bus))
        self.pending[address, bus] = [CanData(address + 8, d.ljust(8, b'\0'), bus) for d in frames[1:]]

      def send(self, frames):
        self.sent.extend(frames)
        for address, data, bus in frames:
          if data[0] >> 4 == 3:
            self.queued.extend(self.pending.pop((address, bus), []))
          elif data[0] >> 4 == 0:
            req = bytes(data[1:1 + data[0]])
            if bus == 0 and address == 0x7DF and req == b'\x22\xf1\x90':
              self._reply(0x7E0, b'\x62\xf1\x90' + self.vin.encode(), bus=0)
            elif bus == 0 and req == b'\x3e\x00' and any(tx == address for tx, _ in self.versions):
              self._reply(address, b'\x7e\x00')
            elif bus == 0 and (address, req) in self.versions:
              self._reply(address, bytes([req[0] + 0x40]) + req[1:] + self.versions[address, req])

    ltg_fw = {
      (0x706, b'\x22\xf1\x88'): b'RJ6T-14H102-BBC'.ljust(24, b'\0'),
      (0x730, b'\x22\xf1\x88'): b'RL38-14D003-AA'.ljust(24, b'\0'),
      (0x760, b'\x22\xf1\x88'): b'RL38-2D053-BD'.ljust(24, b'\0'),
      (0x764, b'\x22\xf1\x88'): b'ML3T-14D049-AL'.ljust(24, b'\0'),
    }
    bg_ford = [CanData(addr, bytes(size), bus) for (bus, addr), size in NORMAL_BUS0_LAYOUT.items()]
    bg_ford.append(CanData(0x3D6, bytes(8), 2))
    transport = _MiniFordEcus(firmware=ltg_fw, background=bg_ford, vin='1FTVW1EV0PWG00001')
    obd_state = {'mux': False, 'woke': False}
    def cold_mux(enabled):
      obd_state['mux'] = enabled
      if enabled:
        obd_state['woke'] = True  # simulate bus finishing wake-up after initial 0.12 s passive probe
      transport.mux_calls.append(enabled)
    def cold_recv(wait_for_one=False):
      transport.clock += 0.01
      if not obd_state['woke'] or obd_state['mux']:
        return [[]] if wait_for_one else []
      queued, transport.queued = transport.queued, []
      return [transport.background + queued] if wait_for_one else []
    def cold_send(frames):
      if obd_state['mux']:
        return  # OBD mux storm knocks out ECU replies on Ford CAN-FD
      transport.send(frames)
    with mock.patch.dict(car_helpers.os.environ, {'FINGERPRINT': '', 'SKIP_FW_QUERY': '', 'DISABLE_FW_CACHE': ''}), \
         mock.patch.object(car_helpers.time, 'monotonic', side_effect=lambda: transport.clock), \
         mock.patch.object(car_helpers.time, 'sleep', side_effect=transport.sleep):
      cand, _, _, _, src, exact = car_helpers.fingerprint(cold_recv, cold_send, cold_mux, None)
    self.assertEqual(cand, CAR.FORD_F_150_LIGHTNING_MK1)
    self.assertEqual(src, structs.CarParams.FingerprintSource.fw)
    self.assertTrue(exact)

  def test_cycle23_drive41_bookmarks_and_issues30_31_32_fixes(self):
    """Cycle-23 (Drive 41 Bookmarks #2/#3, Issues #30/#31/#32):
    - Suburban wide-open Chronos speed-bleed encouragement & 125 m radar-headway floor
    - CurveSpeed driver gas-override release (keeping hairpin/EPS safety) & Sport CSC decel cap
    - Lightning calibrated highway lookahead (22.62/24.36 m @ 29 m/s), AutoTune OLS guard, & EV regen-first braking
    - Wide-lane curved ramp inside-cut guard & SLC auto-accepted speed-limit clearing prior pedal override.
    """
    from types import SimpleNamespace
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.ford.carcontroller import CarController, apply_brake_rate_limit
    from opendbc.car.ford.carstate import CarState
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR, DBC
    from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, lat_accel_limit_for_mass
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
    from openpilot.selfdrive.modeld.constants import ModelConstants
    from openpilot.starpilot.car.ford.aviator_autotune import AviatorAngleAutoTuner, KEY_HIGH_DAMPENING
    from openpilot.starpilot.car.ford.stratosphere_controller import platform_model_for
    from openpilot.starpilot.longitudinal.encouragement import Encouragement
    from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import DRIVE, Frame, NOW
    from openpilot.starpilot.speed_limits import acceptance as slc_acc, composition as slc_comp, selection as slc_sel, speed_domain as slc_sd

    fp_av = gen_empty_fingerprint()
    fp_av[0][0x5A] = 8
    cp_av = FordInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp_av, [], True, False, False)

    # 1. Drive 41 Seg 27: 34 mph open-road Chronos speed-bleed (-0.35 m/s^2, aEgo=-0.25, SET 45, wide horizon)
    #    recovers cleanly, while a short stop-sign horizon (45 m) yields immediately!
    enc = Encouragement()
    for tick in range(100):
      now = NOW + (tick + 1) * 50_000_000
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
      sm.freq_ok = dict.fromkeys(sm, True)
      sm['selfdriveState'].experimentalMode = True
      sm['carState'].vEgo = 15.0
      sm['carState'].aEgo = -0.25
      sm['modelV2'].position.x = [float(i * 4.5) for i in range(ModelConstants.IDX_N)]  # 144 m open horizon
      sm['modelV2'].velocity.x = [15.0] * ModelConstants.IDX_N
      sm['modelV2'].orientationRate.z = [0.0020 * 15.0] * ModelConstants.IDX_N  # gentle 0.45 m/s^2
      sm['radarState'].leadOne.present = sm['radarState'].leadTwo.present = False
      out_open = enc.update(sm, cp_av, now_ns=now, drive_id=DRIVE, dt=0.05, target_speed=20.1,
                            model_accel=-0.35, mpc_accel=0.8, cruise_accel=0.8, lateral_accel=0.45,
                            blocked=False, converge=True, uncapped=True)
    self.assertGreater(out_open, 0.0)
    # Short 45 m horizon (red light / stop sign) immediately withdraws!
    sm['modelV2'].position.x = [float(i * 1.4) for i in range(ModelConstants.IDX_N)]
    now2 = NOW + 101 * 50_000_000
    sm.logMonoTime = dict.fromkeys(sm, now2 - 5_000_000)
    out_short = enc.update(sm, cp_av, now_ns=now2, drive_id=DRIVE, dt=0.05, target_speed=20.1,
                           model_accel=-0.35, mpc_accel=0.8, cruise_accel=0.8, lateral_accel=0.45,
                           blocked=False, converge=True, uncapped=True)
    self.assertAlmostEqual(out_short, -0.35, places=4)

    # 2. Drive 41 Seg 10: radar headway floor covers moving lead at 110 m (<= 125 m, slow closing 1.5 m/s)
    pl_110 = LongitudinalPlanner(cp_av, init_v=18.0, init_a=-0.20)
    pl_110.output_a_target = -0.20
    for tick in range(15):
      now = NOW + (tick + 1) * 50_000_000
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
      sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
      sm.freq_ok = dict.fromkeys(sm, True)
      sm['carState'].vEgo = 18.0
      sm['carState'].aEgo = -0.20
      sm['carState'].vCruise = 72.4
      sm['carState'].canValid = True
      sm['carControl'].longActive = True
      sm['selfdriveState'].experimentalMode = True
      sm['selfdriveState'].personality = 'aggressive'
      l1 = sm['radarState'].leadOne
      l1.present, l1.radar, l1.modelProb = True, True, 0.95
      l1.dRel, l1.vLead, l1.vLeadK, l1.vRel, l1.aLeadK, l1.yRel = 110.0, 16.5, 16.5, -1.5, 0.0, -0.7
      sm['radarState'].leadTwo.present = False
      sm['modelV2'].action.desiredAcceleration = -0.25
      sm['modelV2'].action.shouldStop = False
      sm['modelV2'].position.x = [180.0 * t / ModelConstants.T_IDXS[-1] for t in ModelConstants.T_IDXS]
      sm['modelV2'].position.t = list(ModelConstants.T_IDXS)
      sm['modelV2'].velocity.x = [18.0] * ModelConstants.IDX_N
      sm['modelV2'].orientationRate.z = [0.0010 * 18.0] * ModelConstants.IDX_N
      sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, 1.0]
      pl_110.update(sm, now_ns=now, drive_id=DRIVE)
    self.assertGreater(pl_110.output_a_target, 0.05)

    # 3. Drive 41 Bookmark #3: CurveSpeed gas_override suppresses comfort ramp braking while preserving hairpins!
    cs_ramp = CurveSpeed(0.05, max_lat_accel=lat_accel_limit_for_mass(2300.0))
    t_idx = [0.0, 0.5, 1.0, 1.5, 2.0, 2.5]
    def _mk_m(v, curv):
      return SimpleNamespace(
        position=SimpleNamespace(x=[v * t for t in t_idx], t=t_idx),
        velocity=SimpleNamespace(x=[v] * len(t_idx)),
        orientationRate=SimpleNamespace(z=[v * curv] * len(t_idx)),
      )
    for _ in range(30):
      cap_ramp = cs_ramp.cruise_accel_cap(_mk_m(26.0, 0.0048), 0.0, 26.0, 0.2, gas_override=False)
    self.assertIsNotNone(cap_ramp)
    self.assertLess(cap_ramp, -0.5)
    cs_ramp.reset()
    self.assertIsNone(cs_ramp.cruise_accel_cap(_mk_m(26.0, 0.0048), 0.0, 26.0, 0.2, gas_override=True))
    # Tight 20 /km hairpin STILL protected even with gas_override=True
    for _ in range(30):
      cap_hp = cs_ramp.cruise_accel_cap(_mk_m(11.0, 0.020), 0.0, 11.0, 0.0, gas_override=True)
    self.assertIsNotNone(cap_hp)
    self.assertLess(cap_hp, -0.5)

    # 4. Issues #30/#31: Lightning 65 mph lookahead calibrated to 22.62/24.36 m & AutoTune blocks noisy OLS upward bias
    pm_ltg = platform_model_for(CAR.FORD_F_150_LIGHTNING_MK1)
    lo65, _, _, _ = pm_ltg.lookahead_m(29.0, 0.0002)
    hi65_1, _, _, _ = pm_ltg.lookahead_m(29.0, 0.0020)
    hi65_2, _, _, _ = pm_ltg.lookahead_m(29.0, 0.0030)
    marg65 = (0.0030 * hi65_2 - 0.0020 * hi65_1) / (0.0030 - 0.0020)
    self.assertAlmostEqual(lo65, 22.62, delta=0.20)
    self.assertAlmostEqual(marg65, 24.36, delta=0.20)

    tuner = AviatorAngleAutoTuner(is_cd6=False, rack_lpf_tau_s=0.06)
    dt = 0.05
    a_r = 1.0 - math.exp(-dt / 0.06)
    pipe = [0.0] * 3
    cf = 0.0
    for i in range(400):
      t = i * dt
      cmd = 0.00024 * math.sin(2.0 * math.pi * 0.20 * t)
      dc = pipe.pop(0)
      pipe.append(cmd)
      cf += a_r * (dc - cf)
      # Noisy straightaway where OLS ~ 0.85 while true RMS ratio >= 1.0 (over-gained rack with r ~ 0.82)
      meas = 0.85 * cf + 0.00014 * math.sin(2.0 * math.pi * 0.60 * t)
      tuner.observe(
        dt=dt, lat_active=True, v_ego=29.0, a_ego=0.0, kappa_cmd=cmd, measured_curvature=meas,
        lateral_delay_s=0.20, steering_pressed=False, steering_torque=0.0, human_turn=False,
        stall_blip=False, pscm_lim=0, hard_sat=False, angle_rate_limited=False,
        deviation_limited=False, lane_change=False, eps_current_amps=3.0, chassis_drive_mode=0,
      )
    self.assertEqual(tuner.get_targets()[KEY_HIGH_DAMPENING], 1.0)

    # 5. Issue #32: Ford EV (Lightning) stays in pure motor regen down to -0.45 m/s^2 (no hydraulic precharge/brake)
    #    and eases moderate -1.4 m/s^2 approach smoothly at -2.0 m/s^3 through the regen band while FCW stays instant!
    fp_ltg = gen_empty_fingerprint()
    fp_ltg[0][0x5A] = 8
    fp_ltg[2].update({0x3D6: 8, 0x186: 8})
    cp_ltg = FordInterface.get_params(CAR.FORD_F_150_LIGHTNING_MK1, fp_ltg, [], True, False, False)
    cs_ltg = CarState(cp_ltg)
    cs_ltg.update(cs_ltg.get_can_parsers(cp_ltg))
    cc_ltg = CarController(DBC[CAR.FORD_F_150_LIGHTNING_MK1], cp_ltg)
    cmd_ev = structs.CarControl(longActive=True, orientationNED=[0., 0., 0.])
    cmd_ev.actuators.accel = -0.40
    cmd_ev.actuators.longControlState = 'pid'
    st_ev = structs.CarState(canValid=True, vEgo=15.0, vEgoRaw=15.0)
    cs_ltg.out = st_ev.as_reader()
    for f in range(15):
      cc_ltg.frame = 2 * f
      cc_ltg.update(cmd_ev.as_reader(), cs_ltg, (f + 1) * 20_000_000)
    self.assertFalse(cc_ltg.precharge_request)
    self.assertFalse(cc_ltg.brake_request)
    a_ev_entry, _ = apply_brake_rate_limit(
      -1.4, -1.4, 0.2, 15.0, CAR.FORD_F_150_LIGHTNING_MK1, stopping=False, standstill=False, fcw=False,
    )
    self.assertAlmostEqual(a_ev_entry, -0.04, places=3)  # 2.0 m/s^3 * 0.02 s smooth regen onset!
    a_ev_fcw, _ = apply_brake_rate_limit(
      -3.0, -3.0, 0.2, 15.0, CAR.FORD_F_150_LIGHTNING_MK1, stopping=False, standstill=False, fcw=True,
    )
    self.assertAlmostEqual(a_ev_fcw, -3.0, places=3)

    # 6. Issue #30 SLC bug: auto-accepted lower speed limit MUST clear prior SPEED_REACHED pedal override!
    state = slc_comp.new_session("s1")
    policy_auto = slc_acc.Policy(confirm_lower=False, confirm_higher=False)
    sel_policy = slc_sel.SelectionPolicy(slc_sel.SelectionMode.ORDERED, (slc_sel.Source.DASHBOARD, None), False)
    auth_normal = slc_acc.Authority(slc_acc.Mode.COMBINED, slc_acc.LongitudinalOwner.SYSTEM, True, True, False, False, False)
    auth_gas = slc_acc.Authority(slc_acc.Mode.COMBINED, slc_acc.LongitudinalOwner.SYSTEM, True, False, False, False, True)
    host_ok = slc_comp.HostState(True, True, True, False, 108.0, 108.0)
    host_gas = slc_comp.HostState(True, False, True, False, 108.0, 108.0)
    sched = slc_sd.OffsetSchedule((slc_sd.OffsetBand(0.0, None, 0.0),))
    def _slc_frame(t_s, limit_mps, *, gas=False, ego_mps=25.0):
      obs = {s: slc_acc.Observation(slc_acc.ObservationKind.ABSENT) for s in slc_sel.Source}
      obs[slc_sel.Source.DASHBOARD] = slc_acc.Observation(
        slc_acc.ObservationKind.VALID,
        slc_acc.Candidate("dashboard", slc_acc.ObservationIdentity(slc_acc.IdentityKind.PRODUCER_EPISODE, value=f"d{t_s}"), limit_mps),
      )
      return slc_comp.Frame(
        now_ns=t_s * 1_000_000_000, observations=obs, selection_policy=sel_policy,
        authority=auth_gas if gas else auth_normal, acceptance_policy=policy_auto,
        offset_schedule=sched, host=host_gas if gas else host_ok,
        ego_pair=slc_sd.SpeedPair(slc_sd.DomainStatus.VALID, ego_mps, ego_mps, "s1", t_s * 1_000_000_000),
        selected_kind=slc_sd.DomainStatus.VALID, is_metric=False,
        pedal_override=slc_comp.PedalOverride.SPEED_REACHED, pedal_pressed=gas,
      )
    r1 = slc_comp.step(state, _slc_frame(1, 24.5872, gas=False, ego_mps=24.0))  # 55 mph accepted
    self.assertAlmostEqual(r1.ceiling.speed_mps, 24.5872, places=3)
    r2 = slc_comp.step(r1.state, _slc_frame(2, 24.5872, gas=True, ego_mps=27.0))  # driver gas override to 27 m/s
    self.assertAlmostEqual(r2.ceiling.speed_mps, 27.0, places=3)
    r3 = slc_comp.step(r2.state, _slc_frame(3, 24.5872, gas=False, ego_mps=27.0))  # holds 27 m/s in same 55 zone
    self.assertAlmostEqual(r3.ceiling.speed_mps, 27.0, places=3)
    r4 = slc_comp.step(r3.state, _slc_frame(4, 20.1168, gas=False, ego_mps=26.5))  # NEW 45 mph sign auto-accepted!
    self.assertAlmostEqual(r4.ceiling.speed_mps, 20.1168, places=3)
    self.assertEqual(r4.state.pedal_target_mps, 0.0)

  def test_runs_7d_7e_transmission_setspeed_bleed_and_stopbar_fixes(self):
    """Dec 27 runs 0000007d & 0000007e fixes:
    1. Ford ICE speed-scheduled non-WOT envelope bounds E2E + Aggressive + FasterLeadTakeoff cleanly
       without pinning +2.00 m/s^2 WOT in 1st-3rd gear (while EVs keep full takeoff authority).
    2. Ford near-cruise PID limit + LongControl gentle cruise integrator eliminate -0.9 mph steady-state stall.
    3. Encouragement open-road / far-field disengage-head recovery cures Chronos -0.1..-0.45 m/s^2 drag
       while yielding immediately once brakePressProbs climbs or horizon drops below 110 m.
    4. Radar headway floor covers 75-145 m distant leads when 10 s horizon confirms >= max(100, 7.5*v) clear.
    5. EnhancedStop smooth_handoff E2E red-light safety envelope avoids early src=cruise overrides and
       premature -0.90 crawl slams 10-12 ft short of the stop bar while preserving stop-sign & runaway safety.
    """
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR
    from openpilot.selfdrive.controls.lib.longcontrol import LongControl
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
    from openpilot.selfdrive.modeld.constants import ModelConstants
    from openpilot.starpilot.longitudinal.encouragement import Encouragement
    from openpilot.starpilot.longitudinal.enhanced_stop import EnhancedStop, StopPlan, vehicle_tune
    from openpilot.starpilot.longitudinal.tests.test_conditional_handoff import DRIVE, Frame, NOW
    from openpilot.starpilot.longitudinal.tests.test_force_stop import frame as stop_frame

    fp_av = gen_empty_fingerprint()
    fp_av[0][0x5A] = 8
    cp_av = FordInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp_av, [], True, False, False)
    fp_ltg = gen_empty_fingerprint()
    fp_ltg[0][0x5A] = 8
    fp_ltg[2].update({0x3D6: 8, 0x186: 8})
    cp_ltg = FordInterface.get_params(CAR.FORD_F_150_LIGHTNING_MK1, fp_ltg, [], True, False, False)

    # 1. Run 7e seg 20: E2E (+1.25) + Aggressive + FasterLeadTakeoff at 28 mph (12.5 m/s) stays cleanly
    #    bounded inside the Ford ICE non-WOT curve (~1.28 m/s^2, never +2.00 WOT!), while EV Lightning
    #    retains full 2.0 m/s^2+ authority.
    for cp_test, max_exp, min_exp in ((cp_av, 1.32, 1.18), (cp_ltg, 2.05, 1.65)):
      pl = LongitudinalPlanner(cp_test, init_v=12.5, init_a=1.0)
      for tick in range(25):
        now = NOW + (tick + 1) * 50_000_000
        sm = Frame()
        sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
        sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
        sm.freq_ok = dict.fromkeys(sm, True)
        sm['carState'].vEgo = 12.5
        sm['carState'].aEgo = 1.0
        sm['carState'].vCruise = 72.4
        sm['carState'].canValid = True
        sm['carControl'].longActive = True
        sm['selfdriveState'].experimentalMode = True
        sm['selfdriveState'].personality = 'aggressive'
        sm['radarState'].leadOne.present = sm['radarState'].leadTwo.present = False
        sm['modelV2'].action.desiredAcceleration = 1.30
        sm['modelV2'].action.shouldStop = False
        sm['modelV2'].position.x = [175.0 * t / ModelConstants.T_IDXS[-1] for t in ModelConstants.T_IDXS]
        sm['modelV2'].position.t = list(ModelConstants.T_IDXS)
        sm['modelV2'].velocity.x = [12.5 + 0.5 * t for t in ModelConstants.T_IDXS]
        sm['modelV2'].orientationRate.z = [0.0] * ModelConstants.IDX_N
        sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, 1.0]
        pl.update(sm, faster_lead_takeoff=True, takeoff_drive_id=DRIVE, now_ns=now, drive_id=DRIVE)
      self.assertLessEqual(pl.output_a_target, max_exp)
      self.assertGreaterEqual(pl.output_a_target, min_exp)

    # 2. Run 7d/7e seg 20: steady-state 41.1 / 42.0 mph (0.4 m/s deficit) no longer stalls at 0.20 m/s^2!
    lc = LongControl(cp_av)
    lc.long_control_state = structs.CarControl.Actuators.LongControlState.pid
    cs_cr = structs.CarState(canValid=True, standstill=False, vEgo=18.37, aEgo=0.0, gearShifter='drive')
    cs_cr.cruiseState.available = cs_cr.cruiseState.enabled = True
    limits_near = FordInterface.get_pid_accel_limits(cp_av, 18.37, 18.78)
    self.assertGreater(limits_near[1], 0.50)
    out_cr = 0.0
    for _ in range(700):
      out_cr = lc.update(True, cs_cr, 0.13, False, limits_near)
    self.assertGreater(out_cr, 0.40)  # overcomes 0.20 PCM deadzone to finish climbing to 42.0 mph!
    # At exact set speed (a_target == 0.0), positive trim is preserved rather than dumped; braking dumps promptly.
    out_hold = lc.update(True, cs_cr, 0.0, False, FordInterface.get_pid_accel_limits(cp_av, 18.78, 18.78))
    self.assertGreater(out_hold, 0.15)
    for _ in range(30):
      lc.update(True, cs_cr, -0.20, False, limits_near)
    self.assertLessEqual(lc.pid.i, 0.01)

    # 3. Run 7d s18 / 7e s19: open-road & 500-ft Chronos bleed (dv=-0.9..-1.4 m/s, gP=0.75, bP=0.18, px=160 m)
    #    recovers smoothly to positive accel, then withdraws IMMEDIATELY once bP >= 0.45 or px < 110 m!
    enc = Encouragement()
    for tick in range(100):
      now = NOW + (tick + 1) * 50_000_000
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
      sm.freq_ok = dict.fromkeys(sm, True)
      sm['selfdriveState'].experimentalMode = True
      sm['carState'].vEgo = 17.8  # ~40 mph vs 45 mph SET
      sm['carState'].aEgo = -0.20
      sm['modelV2'].position.x = [160.0 * t / ModelConstants.T_IDXS[-1] for t in ModelConstants.T_IDXS]
      sm['modelV2'].velocity.x = [17.8 - 0.06 * min(i, 20) for i in range(ModelConstants.IDX_N)]  # dv = -1.2 m/s
      sm['modelV2'].orientationRate.z = [0.0005 * 17.8] * ModelConstants.IDX_N
      sm['modelV2'].meta.disengagePredictions.gasPressProbs = [0.9, 0.78]
      sm['modelV2'].meta.disengagePredictions.brakePressProbs = [0.1, 0.16]
      sm['radarState'].leadOne.present = sm['radarState'].leadTwo.present = False
      out_bleed = enc.update(sm, cp_av, now_ns=now, drive_id=DRIVE, dt=0.05, target_speed=20.12,
                             model_accel=-0.34, mpc_accel=0.8, cruise_accel=0.8, lateral_accel=0.05,
                             blocked=False, converge=True, uncapped=True)
    self.assertGreater(out_bleed, 0.25)
    # Real braking zone (bP jumps to 0.52 at px=122 m) withdraws IMMEDIATELY on the very first tick!
    now_brk = NOW + 101 * 50_000_000
    sm.logMonoTime = dict.fromkeys(sm, now_brk - 5_000_000)
    sm['modelV2'].meta.disengagePredictions.gasPressProbs = [0.4, 0.38]
    sm['modelV2'].meta.disengagePredictions.brakePressProbs = [0.5, 0.52]
    out_yield = enc.update(sm, cp_av, now_ns=now_brk, drive_id=DRIVE, dt=0.05, target_speed=20.12,
                           model_accel=-0.45, mpc_accel=0.8, cruise_accel=0.8, lateral_accel=0.05,
                           blocked=False, converge=True, uncapped=True)
    self.assertAlmostEqual(out_yield, -0.45, places=4)
    self.assertEqual(enc.boost, 0.0)

    # 4. Run 7d s18 BM@1117: distant 110 m lead at 27 mph (12.1 m/s, px=115 m >= max(100, 7.5*12.1))
    #    allows radar headway floor to accelerate instead of stalling at 27 mph on a 55 mph road.
    pl_far = LongitudinalPlanner(cp_av, init_v=12.1, init_a=-0.10)
    pl_far.output_a_target = -0.10
    for tick in range(15):
      now = NOW + (tick + 1) * 50_000_000
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
      sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
      sm.freq_ok = dict.fromkeys(sm, True)
      sm['carState'].vEgo = 12.1
      sm['carState'].aEgo = -0.10
      sm['carState'].vCruise = 88.5
      sm['carState'].canValid = True
      sm['carControl'].longActive = True
      sm['selfdriveState'].experimentalMode = True
      sm['selfdriveState'].personality = 'aggressive'
      l1 = sm['radarState'].leadOne
      l1.present, l1.radar, l1.modelProb = True, True, 0.90
      l1.dRel, l1.vLead, l1.vLeadK, l1.vRel, l1.aLeadK, l1.yRel = 110.0, 11.4, 11.4, -0.7, 0.0, 0.2
      sm['radarState'].leadTwo.present = False
      sm['modelV2'].action.desiredAcceleration = -0.12
      sm['modelV2'].action.shouldStop = False
      sm['modelV2'].position.x = [115.0 * t / ModelConstants.T_IDXS[-1] for t in ModelConstants.T_IDXS]
      sm['modelV2'].position.t = list(ModelConstants.T_IDXS)
      sm['modelV2'].velocity.x = [12.1] * ModelConstants.IDX_N
      sm['modelV2'].orientationRate.z = [0.0] * ModelConstants.IDX_N
      sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, 0.85]
      pl_far.update(sm, now_ns=now, drive_id=DRIVE)
    self.assertGreater(pl_far.output_a_target, 0.20)

    # 5. Run 7d s03 / s15: smooth_handoff E2E red light uses 2.25 m/s^2 safety envelope (does NOT steal
    #    mid-approach braking from Chronos at 19 mph / 22 m), and crawl_cmd does NOT slam -0.90 while
    #    live model horizon still shows 15 m to the bar (while still finishing cleanly <= 4.5 m).
    es = EnhancedStop()
    tune_av = vehicle_tune(CAR.LINCOLN_AVIATOR_MK2)
    for tick in range(15):
      plan_e2e = es.step(stop_frame(tick, speed_mps=8.5, horizon_m=22.0, light=True,
                                    follow_model_stop=True, moving_preview=True), tune_av)
    self.assertTrue(plan_e2e.forcing)
    assert plan_e2e.speed_ceiling_mps is not None
    self.assertGreater(plan_e2e.speed_ceiling_mps, 8.5)  # stays out of E2E's way on smooth approach!
    # Chill mode (follow_model_stop=False) keeps 1.65 m/s^2 approach curve intact
    es_chill = EnhancedStop()
    for tick in range(15):
      plan_chill = es_chill.step(stop_frame(tick, speed_mps=8.5, horizon_m=22.0, light=True,
                                            follow_model_stop=False, moving_preview=True), tune_av)
    assert plan_chill.speed_ceiling_mps is not None
    self.assertLess(plan_chill.speed_ceiling_mps, plan_e2e.speed_ceiling_mps - 1.0)

    # crawl_cmd skipped at 0.3 m/s when E2E horizon is 15 m (7d s15), fires when horizon <= 4.5 m (7d s03)
    for px_end, expect_crawl in ((15.0, False), (1.0, True)):
      pl_st = LongitudinalPlanner(cp_av, init_v=0.3, init_a=-0.65)
      pl_st.output_a_target = -0.65
      now = NOW + 50_000_000
      sm = Frame()
      sm.logMonoTime = dict.fromkeys(sm, now - 5_000_000)
      sm.recv_time = dict.fromkeys(sm, (now - 5_000_000) / 1e9)
      sm.freq_ok = dict.fromkeys(sm, True)
      sm['carState'].vEgo = 0.3
      sm['carState'].aEgo = -0.25
      sm['carState'].vCruise = 72.4
      sm['carState'].canValid = True
      sm['carControl'].longActive = True
      sm['selfdriveState'].experimentalMode = True
      sm['radarState'].leadOne.present = sm['radarState'].leadTwo.present = False
      sm['modelV2'].action.desiredAcceleration = -0.60
      sm['modelV2'].action.shouldStop = True
      sm['modelV2'].position.x = [px_end * t / ModelConstants.T_IDXS[-1] for t in ModelConstants.T_IDXS]
      sm['modelV2'].position.t = list(ModelConstants.T_IDXS)
      sm['modelV2'].velocity.x = [0.3] * ModelConstants.IDX_N
      sm['modelV2'].orientationRate.z = [0.0] * ModelConstants.IDX_N
      sm['modelV2'].meta.disengagePredictions.gasPressProbs = [1.0, 0.2]
      fs_plan = StopPlan(model_ns=sm.logMonoTime['modelV2'], forcing=True, should_stop=False, tracked_distance_m=2.0)
      pl_st.update(sm, now_ns=now, drive_id=DRIVE, force_stop_provider=lambda _f, p=fs_plan: p)
      if expect_crawl:
        self.assertLess(pl_st.output_a_target, -0.65)
      else:
        self.assertAlmostEqual(pl_st.output_a_target, -0.60, places=3)


if __name__ == "__main__":
  unittest.main()
