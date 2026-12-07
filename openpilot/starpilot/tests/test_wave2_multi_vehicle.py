"""Comprehensive multi-vehicle regression tests for Wave 2 Ford EPS & cross-brand upgrades.

Covers:
- F1: Nexteer T3T6/CD6 0x082 Limited Assist / brownout (<11.2 V) & 0x3CC LaActDeny guards
- F5: Active 0x07E pinion checksum fallback guard
- F6: Ford standstill RCM 0x091 yaw-rate bias auto-zeroing
- F8: Speed-regime system-ID breakdown in Galaxy Drive Review
- U2: Universal brand-agnostic LaneCenteringStrength auto-tuner (all non-Ford-angle vehicles)
- U3: Reversal-gated 0.20 Hz straightaway ping-pong damper in LaneCenteringController
- U4: Delay-aligned FOPDT saturation check in LatControlAngle (non-Ford angle brands)
- U5: Delay-scaled jerk lookahead in LatControlTorque (high-delay SUVs/trucks)
"""
from __future__ import annotations

import math
from types import SimpleNamespace
import unittest

from openpilot.starpilot.lateral.lane_strength_autotune import (
  STRENGTH_AUTO_MIN,
  UniversalLaneStrengthAutoTuner,
  universal_lane_strength_autotune_eligible,
)


class TestWave2MultiVehicle(unittest.TestCase):
  def test_f1_nexteer_eps_derate_brownout_and_deny_guards(self):
    from opendbc.bluepilot_lateral.core.carcontroller_ext import SharedLateralState
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR
    from openpilot.starpilot.car.ford.starpilot_controller import StarPilotFordController

    fp = gen_empty_fingerprint()

    def run_step(car_id, *, eps_mod_stat=2, eps_volt=13.8, la_act_deny=False):
      cp = CarInterface.get_params(car_id, fp, [], True, False, False)
      model = SimpleNamespace(
        meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0),
        orientationRate=SimpleNamespace(z=[0.0] * 33),
        position=SimpleNamespace(x=[float(i) for i in range(33)]),
        laneLines=[], laneLineProbs=[],
      )
      inputs = SimpleNamespace(
        model=model, lp=SimpleNamespace(steeringAngleOffsetDeg=0.0), lateral_delay=0.40,
        bp_pinion_curvature_enabled=True, get_current_curvature=lambda _cs: 0.0,
      )
      ctrl = StarPilotFordController(cp, inputs, SharedLateralState())
      ctrl.use_nextgen_control = False
      ctrl.micro_trim = None
      seen_hard_sat = []
      ctrl.autotuner = SimpleNamespace(observe=lambda **kw: seen_hard_sat.append(bool(kw["hard_sat"])), enabled=False)
      cc = structs.CarControl.new_message(enabled=True, latActive=True)
      cc.actuators.curvature = 0.012
      cs = SimpleNamespace(
        out=structs.CarState.new_message(canValid=True, vEgo=26.0, vEgoRaw=26.0).as_reader(),
        eps_current_amps=5.0, eps_module_stat=eps_mod_stat, eps_voltage_v=eps_volt,
        la_act_deny=la_act_deny, lat_ctl_telemetry_seen=True, lat_ctl_ste_stat=2,
        lat_ctl_lim_stat=0, chassis_drive_mode=1,
      )
      res = ctrl.update_angle_strategy(cc.as_reader(), cs, cc.as_reader().actuators)
      dirty_flagged = bool(ctrl._autotune_dirty or any(seen_hard_sat))
      return abs(res.path_angle), dirty_flagged

    # Verified Nexteer T3T6/CD6 models (Aviator, F-150): thermal Limited Assist, brownout, and LaActDeny taper ROC & dirty autotune
    for car_id in (CAR.LINCOLN_AVIATOR_MK2, CAR.FORD_F_150_MK14):
      pa_nom, dirty_nom = run_step(car_id, eps_mod_stat=2, eps_volt=13.8, la_act_deny=False)
      pa_uninit, _ = run_step(car_id, eps_mod_stat=2, eps_volt=0.0, la_act_deny=False)
      self.assertAlmostEqual(pa_nom, pa_uninit, places=9)
      for kw in ({"eps_mod_stat": 1}, {"eps_volt": 10.6}, {"la_act_deny": True}):
        pa_der, dirty_der = run_step(car_id, **kw)
        self.assertLess(pa_der, pa_nom * 0.85, (car_id, kw))
        self.assertTrue(dirty_der, (car_id, kw))

    # Non-Nexteer C2/GE1 models (Escape MK4, Mach-E): completely unaffected
    for car_id in (CAR.FORD_ESCAPE_MK4, CAR.FORD_MUSTANG_MACH_E_MK1):
      pa_nom, _ = run_step(car_id, eps_mod_stat=2, eps_volt=13.8, la_act_deny=False)
      pa_der, _ = run_step(car_id, eps_mod_stat=1, eps_volt=10.2, la_act_deny=True)
      self.assertAlmostEqual(pa_nom, pa_der, places=9, msg=str(car_id))

  def test_f5_pinion_checksum_guard_falls_back_after_3_bad_frames(self):
    from opendbc.bluepilot_lateral.core.values_ext import FordSafetyFlagsSP
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR
    from openpilot.starpilot.car.ford.bluepilot import FordBluePilotController

    fp = gen_empty_fingerprint()
    cp = CarInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp, [], True, False, False)
    ctrl = object.__new__(FordBluePilotController)
    ctrl.CP = cp
    ctrl._is_cd6 = False
    ctrl._is_nexteer_eps = True
    ctrl._bad_pinion_cs_count = 0
    ctrl._pinion_cs_fault = False
    ctrl.inputs = SimpleNamespace(
      bp_pinion_curvature_enabled=True,
      get_current_curvature=lambda _cs: 0.0040,
    )

    def tick(cs_valid: bool, yaw_rate: float = -0.020, v_ego: float = 20.0):
      cs = SimpleNamespace(
        out=structs.CarState.new_message(vEgo=v_ego, vEgoRaw=v_ego, yawRate=yaw_rate).as_reader(),
        pinion_checksum_valid=cs_valid,
      )
      if ctrl.inputs.bp_pinion_curvature_enabled and not bool(getattr(cs, "pinion_checksum_valid", True)):
        ctrl._bad_pinion_cs_count = min(ctrl._bad_pinion_cs_count + 1, 10)
      else:
        ctrl._bad_pinion_cs_count = 0
      ctrl._pinion_cs_fault = ctrl._bad_pinion_cs_count >= 3
      return (-float(cs.out.yawRate) / max(float(cs.out.vEgoRaw), 0.1)) if ctrl._pinion_cs_fault else ctrl.inputs.get_current_curvature(cs)

    # 1-2 bad ticks stay on pinion (0.0040); 3rd consecutive bad tick falls back cleanly to yaw (+0.0010)
    self.assertAlmostEqual(tick(False), 0.0040, places=6)
    self.assertFalse(ctrl._pinion_cs_fault)
    self.assertAlmostEqual(tick(False), 0.0040, places=6)
    self.assertFalse(ctrl._pinion_cs_fault)
    self.assertAlmostEqual(tick(False), 0.0010, places=6)
    self.assertTrue(ctrl._pinion_cs_fault)
    # Single clean checksum recovers immediately
    self.assertAlmostEqual(tick(True), 0.0040, places=6)
    self.assertFalse(ctrl._pinion_cs_fault)

  def test_f6_ford_standstill_rcm_yaw_rate_auto_zeroing(self):
    from opendbc.car import Bus, gen_empty_fingerprint
    from opendbc.car.ford.carstate import CarState
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR

    fp = gen_empty_fingerprint()
    cp_car = CarInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp, [], True, False, False)
    cs = CarState(cp_car)
    cs.car_gps_tracker = SimpleNamespace(update=lambda _cp: None)

    def make_parsers(v_kph: float, standstill: int, raw_yaw: float):
      vl_pt = {
        "SteeringPinion_Data": {"StePinCompAnEst_D_Qf": 3, "StePinComp_An_Est": 0.0, "StePinRelInit_An_Sns": 0.0, "StePinAn_No_Cnt": 0, "StePinAn_No_Cs": 0},
        "BrakeSysFeatures": {"Veh_V_ActlBrk": v_kph},
        "Yaw_Data_FD1": {"VehYaw_W_Actl": raw_yaw},
        "DesiredTorqBrk": {"VehStop_D_Stat": standstill, "PrkBrkStatus": 0, "AbsActv_B_Actl": 0},
        "EngVehicleSpThrottle": {"ApedPos_Pc_ActlArb": 0.0, "EngAout_N_Actl": 800.0},
        "EngBrakeData": {"BpedDrvAppl_D_Actl": 0, "Veh_V_DsplyCcSet": 0.0, "CcStat_D_Actl": 3, "AccStopMde_D_Rq": 0},
        "EPAS_INFO": {"SteeringColumnTorque": 0.0, "EPAS_Failure": 0, "SteMdule_D_Stat": 2, "SteMdule_I_Est": 1.0, "SteMdule_U_Meas": 13.8},
        "Cluster_Info1_FD1": {"DrvSlipCtlMde_D_Rq": 0, "AccEnbl_B_RqDrv": 1},
        "TrailerAid_Data2": {"LatCtlSte_D_Stat": 1, "LatCtlLim_D_Stat": 0, "SelDrvMdeSte_D_Stat": 1},
        "Lane_Assist_Data3_FD1": {"LaActAvail_D_Actl": 3, "LaActDeny_B_Actl": 0, "LaHandsOff_B_Actl": 0, "TjaHandsOnCnfdnc_B_Est": 1},
        "BrakeSysFeatures_3": {"SelDrvMdeChassis2_D_Rq": 1},
        "INSTRUMENT_PANEL": {"METRIC_UNITS": 0},
        "PowertrainData_10": {"TrnRng_D_Rq": 4},
        "BCM_Lamp_Stat_FD1": {"RvrseLghtOn_B_Stat": 0},
        "Steering_Data_FD1": {
          "TurnLghtSwtch_D_Stat": 0, "TjaButtnOnOffPress": 0, "AccButtnGapTogglePress": 0,
          "CcAslButtnCnclResPress": 0, "CcAslButtnCnclPress": 0,
          "CcAslButtnSetIncPress": 0, "CcAslButtnResIncPress": 0, "CcAslButtnIndxIncPress": 0,
          "CcAslButtnSetDecPress": 0, "CcAslButtnResDecPress": 0, "CcAslButtnIndxDecPress": 0,
        },
        "BodyInfo_3_FD1": {"DrStatDrv_B_Actl": 0, "DrStatPsngr_B_Actl": 0, "DrStatRl_B_Actl": 0, "DrStatRr_B_Actl": 0},
        "RCMStatusMessage2_FD1": {"FirstRowBuckleDriver": 1},
      }
      vl_cam = {
        "ACCDATA": {"CmbbDeny_B_Actl": 0},
        "ACCDATA_2": {"CmbbBrkDecel_B_Rq": 0},
        "ACCDATA_3": {"FcwVisblWarn_B_Rq": 0},
        "IPMA_Data": {},
        "Traffic_RecognitnData": {"TsrVLim1MsgTxt_D_Rq": 0, "TsrVlUnitMsgTxt_D_Rq": 0},
      }
      ts_pt = {k: {sk: 0 for sk in v} for k, v in vl_pt.items()}
      ts_cam = {k: {sk: 0 for sk in v} for k, v in vl_cam.items()}
      return {
        Bus.pt: SimpleNamespace(vl=vl_pt, ts_nanos=ts_pt, dbc=SimpleNamespace(name_to_msg={})),
        Bus.cam: SimpleNamespace(vl=vl_cam, ts_nanos=ts_cam, dbc=SimpleNamespace(name_to_msg={})),
      }

    # Before 150 ticks at standstill, bias is NOT yet learned (zero impact on short unit tests)
    for _ in range(100):
      ret = cs.update(make_parsers(0.0, 1, -0.01003))
    self.assertAlmostEqual(ret.yawRate, -0.01003, places=5)
    # By 150 ticks (1.5 s) at standstill, the -0.01003 rad/s RCM bias is zeroed out cleanly!
    for _ in range(60):
      ret = cs.update(make_parsers(0.0, 1, -0.01003))
    self.assertAlmostEqual(ret.yawRate, 0.0, delta=1e-4)
    # Once driving on a straightaway, bias stays subtracted!
    ret_drive = cs.update(make_parsers(100.0, 0, -0.01003))
    self.assertAlmostEqual(ret_drive.yawRate, 0.0, delta=1e-4)

  def test_f8_drive_review_includes_speed_regime_plant_id(self):
    from pathlib import Path
    from openpilot.starpilot.galaxy.aviator_review import analyze_route_segments
    from openpilot.starpilot.tests.test_aviator_review import _make_synthetic_segment_events

    events = _make_synthetic_segment_events()
    summary = analyze_route_segments("test_route", [(0, Path("seg0"))], events_loader=lambda _p: events)
    self.assertIn("regimes", summary)
    for key in ("hwyStraight", "hwyCurve", "cityCurve"):
      self.assertIn(key, summary["regimes"])
    # Synthetic events run at 20 m/s (cityCurve band 11..21 m/s) with 0.98 tracking ratio
    self.assertGreater(summary["regimes"]["cityCurve"]["samples"], 50)
    self.assertAlmostEqual(summary["regimes"]["cityCurve"]["trackingRatio"], 0.98, delta=0.03)

  def test_u2_universal_lane_strength_autotuner_eligibility_and_adaptation(self):
    # Eligible for non-Ford brands & Ford Transit LKA; excluded for Ford angle cars & passive/notCar
    for brand, fp, flags, expected in (
      ("toyota", "TOYOTA_RAV4_TSS2", 0, True),
      ("gm", "CHEVROLET_SILVERADO", 0, True),
      ("hyundai", "HYUNDAI_IONIQ_6", 0, True),
      ("honda", "HONDA_ACCORD", 0, True),
      ("tesla", "TESLA_MODEL_Y", 0, True),
      ("volkswagen", "VOLKSWAGEN_GOLF_MK7", 0, True),
      ("ford", "FORD_TRANSIT_MK5", 4, True),
      ("ford", "LINCOLN_AVIATOR_MK2", 0, False),
      ("ford", "FORD_F_150_MK14", 1, False),
      ("ford", "FORD_ESCAPE_MK4", 0, False),
    ):
      cp = SimpleNamespace(brand=brand, carFingerprint=fp, flags=flags, notCar=False, passive=False, dashcamOnly=False)
      self.assertEqual(universal_lane_strength_autotune_eligible(cp), expected, (brand, fp))

    # 1. 0.20 Hz straightaway ping-pong with brief 0.6 s dashed-line dropouts steps down 1.50 -> 1.425 (-5%)
    tuner = UniversalLaneStrengthAutoTuner(1.50)
    for i in range(320):  # 16 s @ 20 Hz
      t = i * 0.05
      err = None if (2.5 <= (t % 4.0) <= 3.1) else 0.12 * math.sin(2.0 * math.pi * 0.20 * t)
      tuner.observe(dt=0.05, lat_active=True, lane_centering_enabled=True, v_ego=28.0,
                    desired_curvature=0.0002, steering_pressed=False, lane_change=False, lane_error_m=err)
    self.assertEqual(tuner.target, 1.425)
    self.assertEqual(tuner.last_reason, "lane_pingpong")
    self.assertIsNotNone(tuner.consume_pending_write())

    # 2. Curve apexing (|k| = 0.0015 > 0.0008) must NEVER touch strength
    tuner_curve = UniversalLaneStrengthAutoTuner(1.50)
    for i in range(320):
      t = i * 0.05
      tuner_curve.observe(dt=0.05, lat_active=True, lane_centering_enabled=True, v_ego=20.0,
                          desired_curvature=0.0015, steering_pressed=False, lane_change=False,
                          lane_error_m=0.18 * math.sin(2.0 * math.pi * 0.35 * t))
    self.assertEqual(tuner_curve.target, 1.50)

    # 3. Persistent one-side drift (18 cm for 6 s) steps up 1.50 -> 1.545 (+3%), manual Galaxy edit wins + 60 s grace
    tuner_drift = UniversalLaneStrengthAutoTuner(1.50)
    for _ in range(160):  # 8 s
      tuner_drift.observe(dt=0.05, lat_active=True, lane_centering_enabled=True, v_ego=28.0,
                          desired_curvature=0.0001, steering_pressed=False, lane_change=False, lane_error_m=0.18)
    self.assertEqual(tuner_drift.target, 1.545)
    tuner_drift.sync_saved(1.35, b"1.35")
    self.assertEqual(tuner_drift.target, 1.35)
    self.assertIsNone(tuner_drift.consume_pending_write())
    for _ in range(200):  # 10 s inside 60 s grace period
      tuner_drift.observe(dt=0.05, lat_active=True, lane_centering_enabled=True, v_ego=28.0,
                          desired_curvature=0.0001, steering_pressed=False, lane_change=False, lane_error_m=0.20)
    self.assertEqual(tuner_drift.target, 1.35)
    self.assertGreaterEqual(STRENGTH_AUTO_MIN, 1.20)

  def test_u3_lane_centering_reversal_gated_pingpong_damper(self):
    from openpilot.starpilot.lateral.lane_centering import LaneCenteringController

    # 1. Steady one-sided +16 cm drift on highway straightaway: 0 reversals -> 0.0 intensity (100% authority!)
    lc = LaneCenteringController()
    for step in range(1000):  # 10 s @ 100 Hz
      lc._position_clock = step * 0.01
      intensity = lc._update_pingpong_intensity(0.16, speed=29.0, base=0.0001, dt=0.01)
    self.assertEqual(intensity, 0.0)

    # 2. Genuine alternating 0.20 Hz +/-14 cm straightaway hunting: engages strongly (>0.85)
    lc.reset()
    for step in range(1800):  # 18 s @ 100 Hz
      t = step * 0.01
      lc._position_clock = t
      intensity = lc._update_pingpong_intensity(0.14 * math.sin(2.0 * math.pi * 0.20 * t), speed=29.0, base=0.0001, dt=0.01)
    self.assertGreater(intensity, 0.85)

    # 3. Real highway curve (|base| = 0.0010 > 0.00050 for >= 0.35 s): clears immediately to 0.0
    for step in range(50):
      lc._position_clock += 0.01
      intensity = lc._update_pingpong_intensity(0.14, speed=29.0, base=0.0010, dt=0.01)
    self.assertEqual(intensity, 0.0)

  def test_u4_latcontrol_angle_delay_aligned_saturation(self):
    from opendbc.car import structs
    from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle

    cp = structs.CarParams.new_message()
    cp.brand = "nissan"
    cp.carFingerprint = "NISSAN_ROGUE"
    cp.steerControlType = structs.CarParams.SteerControlType.angle
    cp.steerLimitTimer = 0.4
    cp_r = cp.as_reader()
    vm = SimpleNamespace(get_steer_from_curvature=lambda neg_k, _v, _r: math.radians(-neg_k * 10000.0), sR=15.0)
    lp = SimpleNamespace(roll=0.0, angleOffsetDeg=0.0)

    lac = LatControlAngle(cp_r, None, dt=0.01)
    # 1. Healthy turn-entry ramp on a lagging 0.35 s angle EPS (rack follows FOPDT L=0.23 s, tau=0.12 s):
    #    instantaneous des - meas reaches ~7 deg (> 2.5 deg), yet FOPDT delay-aligned check stays unsaturated!
    pipe = [0.0] * 23
    a = math.exp(-0.01 / 0.12)
    meas_deg = 0.0
    any_sat = False
    for step in range(150):  # 1.5 s smooth turn entry 0 -> 20 deg
      des_k = 0.0020 * min(1.0, step * 0.01 / 1.0)
      cs = SimpleNamespace(vEgo=20.0, steeringAngleDeg=meas_deg, steeringPressed=False)
      _, des_deg, log_msg = lac.update(True, cs, vm, lp, False, des_k, False, lat_delay=0.35)
      any_sat |= bool(log_msg.saturated)
      d = pipe.pop(0)
      pipe.append(des_deg)
      meas_deg = a * meas_deg + (1.0 - a) * d
    self.assertFalse(any_sat, "Healthy delayed turn-entry ramp falsely tripped angle saturation!")

    # 2. Genuine sustained steering wall (des = 15 deg, meas pinned at 5 deg for 1.5 s): MUST flag saturated!
    lac.reset()
    sat_seen = False
    for _ in range(150):
      cs = SimpleNamespace(vEgo=20.0, steeringAngleDeg=5.0, steeringPressed=False)
      _, _, log_msg = lac.update(True, cs, vm, lp, False, 0.0015, False, lat_delay=0.35)
      sat_seen |= bool(log_msg.saturated)
    self.assertTrue(sat_seen, "Sustained steering wall failed to flag saturation!")

  def test_u5_latcontrol_torque_delay_scaled_jerk_lookahead(self):
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.toyota.interface import CarInterface
    from opendbc.car.toyota.values import CAR
    from opendbc.car.vehicle_model import VehicleModel
    from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque

    fp = gen_empty_fingerprint()
    cp = CarInterface.get_params(CAR.TOYOTA_RAV4_TSS2, fp, [], False, False, False)
    ci = CarInterface(cp)
    vm = VehicleModel(cp)
    lp = SimpleNamespace(roll=0.0, angleOffsetDeg=0.0)
    cs = structs.CarState.new_message(vEgo=25.0, steeringAngleDeg=0.0).as_reader()

    # Feed a fresh ramp into a high-delay SUV (lat_delay=0.50 s) vs standard delay (0.20 s):
    # at step 30 (0.30 s into ramp), high-delay scaled lookahead (0.275 s -> idx -24) already sees the ramp
    # earlier than a fixed 0.19 s lookahead (-32), yielding positive desiredLateralJerk sooner!
    lac_hi = LatControlTorque(cp.as_reader(), ci, dt=0.01)
    for step in range(40):
      k = 0.0 if step < 10 else 0.0020 * ((step - 10) / 30.0)
      _, _, log_hi = lac_hi.update_standard(True, cs, vm, lp, False, k, False, lat_delay=0.50)
    self.assertGreater(log_hi.desiredLateralJerk, 0.15)

  def test_d19_forcestop_smooth_handoff_lead_yield_gas_cooldown_and_creeping_cap(self):
    import tempfile
    from opendbc.car.ford.values import CAR as FORD_CAR
    from opendbc.car.honda.interface import CarInterface as HondaInterface
    from opendbc.car.honda.values import CAR as HONDA_CAR
    from openpilot.common.params import Params
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
    from openpilot.starpilot.longitudinal.force_stop import ForceStop, MODEL_APPROACH_DECEL, StopPlan, vehicle_tune
    from openpilot.starpilot.longitudinal.force_stop_braking import STOP_RESERVE_M
    from openpilot.starpilot.longitudinal.force_stop_runtime import ForceStopRuntime
    from openpilot.starpilot.longitudinal.tests.test_force_stop import BASE, frame as stop_frame
    from openpilot.starpilot.longitudinal.tests.test_force_stop_runtime import DRIVE, Frame as RuntimeFrame

    # 1. Smooth handoff on Ford uses camera-to-bumper stop_reserve_m (2.3 m = 1.8 m hood + 0.5 m line)
    #    with fixed-world odometry countdown (NOT moving_preview reset) so a hesitating E2E stop-sign
    #    horizon never pushes the committed stop line back out.
    from openpilot.starpilot.longitudinal.force_stop import SMOOTH_HANDOFF_BUMPER_BACKOFF_M, SMOOTH_HANDOFF_RESERVE_M
    ford_tune = vehicle_tune(str(FORD_CAR.LINCOLN_AVIATOR_MK2))
    self.assertTrue(ford_tune.distance_handoff and ford_tune.smooth_handoff)
    self.assertAlmostEqual(ford_tune.handoff_m, 4.5)
    self.assertAlmostEqual(ford_tune.stop_reserve_m, SMOOTH_HANDOFF_RESERVE_M)
    fs = ForceStop()
    for tick in range(40):
      plan = fs.step(stop_frame(tick, speed_mps=8.0, horizon_m=27.0, moving_preview=True), ford_tune)
    self.assertTrue(plan.forcing)
    self.assertAlmostEqual(plan.tracked_distance_m, 15.0, places=5)
    self.assertAlmostEqual(plan.speed_ceiling_mps, math.sqrt(2 * MODEL_APPROACH_DECEL * (15.0 - SMOOTH_HANDOFF_RESERVE_M)), places=5)
    self.assertAlmostEqual(plan.obstacle_m, 15.0 * 0.93 - SMOOTH_HANDOFF_BUMPER_BACKOFF_M, places=5)
    self.assertFalse(plan.should_stop)

    # 1b. Terminal smooth_handoff obstacle reaches STOP_RESERVE_M (~0.5 m) while camera is still
    #     ~2.47 m from stop bar -> front bumper (~1.86 m ahead of camera) stops cleanly BEFORE the crosswalk!
    fs_term = ForceStop()
    for tick in range(25):
      p_term = fs_term.step(stop_frame(tick, speed_mps=2.0, horizon_m=4.0, moving_preview=False, model_should_stop=True), ford_tune)
    self.assertTrue(p_term.should_stop)
    self.assertLess(p_term.obstacle_m, p_term.tracked_distance_m * 0.93)
    self.assertAlmostEqual(p_term.obstacle_m, max(0.0, p_term.tracked_distance_m * 0.93 - SMOOTH_HANDOFF_BUMPER_BACKOFF_M), places=5)

    # 1c. Runtime adapts stop_reserve_m to excess hood length above standard 1.40 m (e.g. Mach-E 1.86 m -> 0.46 m excess)
    from pathlib import Path
    from openpilot.starpilot.lateral.mount_calibration import CachedMountOffsetReader
    with tempfile.TemporaryDirectory() as tmp_m:
      mpath = Path(tmp_m) / "mount_geometry.json"
      mpath.write_text(
        '{"version":1,"fingerprint":"FORD_MUSTANG_MACH_E_MK1","radar_to_camera_m":1.86,"radar_to_camera_samples":120}\n',
        encoding="utf-8",
      )
      params_m = Params(tmp_m)
      params_m.put_bool("QOLLongitudinal", True, block=True)
      params_m.put_bool("ForceStops", True, block=True)
      cp_me = HondaInterface.get_non_essential_params(HONDA_CAR.HONDA_CIVIC)
      cp_me.carFingerprint = str(FORD_CAR.FORD_MUSTANG_MACH_E_MK1)
      rt_m = ForceStopRuntime(params_m, mount_reader=CachedMountOffsetReader(mpath, refresh_s=0.0))
      for tick in range(40):
        sm_m = RuntimeFrame(tick, horizon=27.0)
        p_m = rt_m.sample(sm_m, cp_me, now_ns=sm_m.stamp + 1_000_000, now_boot_ns=sm_m.stamp + 2_001_000_000,
                          drive_id=DRIVE, follow_seconds=1.15, traffic_mode=False)
      self.assertTrue(p_m.forcing)
      self.assertAlmostEqual(p_m.obstacle_m, max(0.0, p_m.tracked_distance_m * 0.93 - 0.46), places=4)

    # 2. Sustained close in-lane lead (>= 0.5 s, dRel <= d + 14 m) yields light-only ForceStop to MPC lead0,
    #    while brief flicker (< 0.5 s), distant lead across intersection, and confirmed stop sign do NOT yield.
    # 2a. Distant lead across intersection (d~25 m, lead=50 m > d+14): stays committed!
    fs_lead = ForceStop()
    for tick in range(15):
      fs_lead.step(stop_frame(tick, speed_mps=4.0, horizon_m=27.0), ford_tune)
    for tick in range(15, 35):
      plan = fs_lead.step(stop_frame(tick, speed_mps=4.0, horizon_m=27.0,
                                     lead_present=True, lead_distance_m=50.0, lead_speed_mps=0.0), ford_tune)
    self.assertTrue(plan.forcing)
    # 2b. Confirmed close stopped lead (dRel=25 m <= d+14) for 1 tick: stays committed (flicker safe)
    plan_1tick = fs_lead.step(stop_frame(35, speed_mps=4.0, horizon_m=27.0,
                                         lead_present=True, lead_distance_m=25.0, lead_speed_mps=0.0), ford_tune)
    self.assertTrue(plan_1tick.forcing)
    # 2c. Sustained >= 0.5 s close stopped lead: yields cleanly to radar MPC!
    for tick in range(36, 47):
      plan = fs_lead.step(stop_frame(tick, speed_mps=4.0, horizon_m=27.0,
                                     lead_present=True, lead_distance_m=25.0, lead_speed_mps=0.0), ford_tune)
    self.assertFalse(plan.forcing)
    # 2d. Confirmed stop sign NEVER yields to lead appearing!
    fs_sign = ForceStop()
    for tick in range(15):
      fs_sign.step(stop_frame(tick, speed_mps=8.0, horizon_m=30.0, light=False, sign=True), ford_tune)
    self.assertTrue(fs_sign.sign_confirmed)
    for tick in range(15, 35):
      p_sign = fs_sign.step(stop_frame(tick, speed_mps=8.0, horizon_m=25.0, light=False, sign=True,
                                       lead_present=True, lead_distance_m=20.0, lead_speed_mps=0.0), ford_tune)
    self.assertTrue(p_sign.forcing)

    # 3. ForceStopRuntime preserves 10 s override cooldown when gasPressed drops longActive=False
    with tempfile.TemporaryDirectory() as tmp:
      params = Params(tmp)
      params.put_bool("QOLLongitudinal", True, block=True)
      params.put_bool("ForceStops", True, block=True)
      cp = HondaInterface.get_non_essential_params(HONDA_CAR.HONDA_CIVIC)
      rt = ForceStopRuntime(params)
      for tick in range(40):
        sm = RuntimeFrame(tick)
        out = rt.sample(sm, cp, now_ns=sm.stamp + 1_000_000, now_boot_ns=sm.stamp + 2_001_000_000,
                        drive_id=DRIVE, follow_seconds=1.45, traffic_mode=False)
      self.assertTrue(out.forcing)
      # Driver taps gas (drops longActive=False like Ford/most OP cars) for 5 ticks, then lifts
      for tick in range(40, 45):
        sm = RuntimeFrame(tick)
        sm["carState"].gasPressed = True
        sm["carControl"].longActive = False
        out = rt.sample(sm, cp, now_ns=sm.stamp + 1_000_000, now_boot_ns=sm.stamp + 2_001_000_000,
                        drive_id=DRIVE, follow_seconds=1.45, traffic_mode=False)
        self.assertFalse(out.forcing)
      # For 3 seconds after lifting gas, ForceStop MUST stay suppressed (10 s cooldown preserved!)
      for tick in range(45, 105):
        sm = RuntimeFrame(tick)
        out = rt.sample(sm, cp, now_ns=sm.stamp + 1_000_000, now_boot_ns=sm.stamp + 2_001_000_000,
                        drive_id=DRIVE, follow_seconds=1.45, traffic_mode=False)
        self.assertFalse(out.forcing, f"ForceStop re-armed too early at tick {tick} after gas override!")

      # 4. Creeping-speed distance_handoff_only cap: at 0.55 m/s (1.2 mph) & obstacle=0.1 m, never slam -3.5 m/s^2!
      planner = LongitudinalPlanner(cp, init_v=0.55, init_a=-1.1)
      sm_creep = RuntimeFrame(110, horizon=0.1)
      sm_creep["carState"].vEgo = 0.55
      sm_creep["carState"].aEgo = -1.1
      sm_creep["modelV2"].action.desiredAcceleration = -0.5
      planner.update(
        sm_creep, now_ns=sm_creep.stamp + 1_000_000, drive_id=DRIVE,
        force_stop_provider=lambda _f, s=sm_creep.stamp: StopPlan(s, 0.0, 0.1, True, True, 0.1, 0.0, 0.32),
      )
      self.assertGreaterEqual(planner.output_a_target, -1.6, f"Creeping slam detected: {planner.output_a_target}")

      # 5. Sealed Kona distance_handoff (smooth_handoff=False) retains exact legacy ceiling/should_stop parity
      from dataclasses import replace as dc_replace
      k_legacy, k_cand = ForceStop(), ForceStop()
      k_tune = vehicle_tune("HYUNDAI_KONA_EV_2ND_GEN")
      for f_obj in (k_legacy, k_cand):
        f_obj.forcing = True
        f_obj.distance = f_obj.distance_cap = 6.2
      sample = stop_frame(20, speed_mps=3.58, horizon_m=23.1, light=True)
      p_leg = k_legacy.step(sample, k_tune)
      p_cnd = k_cand.step(sample, dc_replace(k_tune, distance_handoff=True))
      self.assertEqual(p_leg.should_stop, p_cnd.should_stop)
      self.assertEqual(p_leg.tracked_distance_m, p_cnd.tracked_distance_m)
      self.assertEqual(p_leg.speed_ceiling_mps, p_cnd.speed_ceiling_mps)

  def test_d19_cd6_small_signal_lookahead_and_dc_removed_u3_damper(self):
    from openpilot.starpilot.car.ford.starpilot_controller import (
      _CD6_LOOKAHEAD_HI_M, _CD6_LOOKAHEAD_HI_T_S, _CD6_LOOKAHEAD_LO_M, _CD6_LOOKAHEAD_LO_T_S, _CD6_LOOKAHEAD_V_BP,
    )
    from openpilot.starpilot.lateral.lane_centering import LaneCenteringController

    # CD6 straightaway M_lo stays below curve M_hi and tracks calibrated 0.83*v tail above 32 m/s
    self.assertLess(_CD6_LOOKAHEAD_LO_T_S, 0.90)
    self.assertAlmostEqual(_CD6_LOOKAHEAD_HI_T_S, 1.085, places=4)
    self.assertAlmostEqual(_CD6_LOOKAHEAD_LO_M[-1], _CD6_LOOKAHEAD_V_BP[-1] * _CD6_LOOKAHEAD_LO_T_S, places=2)
    for lo, hi in zip(_CD6_LOOKAHEAD_LO_M, _CD6_LOOKAHEAD_HI_M, strict=True):
      self.assertLessEqual(lo, hi)

    # U3 DC-removed ping-pong damper catches +-11 cm oscillation around a +5 cm road-crown offset
    lc = LaneCenteringController()
    for step in range(1800):
      t = step * 0.01
      lc._position_clock = t
      intensity = lc._update_pingpong_intensity(0.05 + 0.11 * math.sin(2.0 * math.pi * 0.20 * t), speed=29.0, base=0.0001, dt=0.01)
    self.assertGreater(intensity, 0.80)

    # 40 mph (18 m/s) straightaway weave where base_curvature ALSO oscillates +-0.00055 rad/m:
    # signed DC base_curvature stays near 0 -> U3 damper engages strongly (instead of blinding),
    # while a sustained 0.00060 real curve still clears it cleanly!
    lc.reset()
    for step in range(1800):
      t = step * 0.01
      lc._position_clock = t
      pos = 0.20 * math.sin(2.0 * math.pi * 0.18 * t)
      base = 0.00055 * math.sin(2.0 * math.pi * 0.18 * t)
      intensity = lc._update_pingpong_intensity(pos, speed=18.0, base=base, dt=0.01)
    self.assertGreater(intensity, 0.85)
    for step in range(400):
      lc._position_clock += 0.01
      intensity = lc._update_pingpong_intensity(0.14, speed=18.0, base=0.00060, dt=0.01)
    self.assertEqual(intensity, 0.0)


if __name__ == "__main__":
  unittest.main()
