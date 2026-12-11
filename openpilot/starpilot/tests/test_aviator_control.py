"""Unit tests for Lincoln Aviator phase-lead conditioner and bounded closed-loop curvature micro-trim."""
import math
import unittest

from openpilot.starpilot.car.ford.starpilot_controller import (
  AviatorCurvatureMicroTrim,
  AviatorLeadConditioner,
)


class AviatorControlUpgradesTest(unittest.TestCase):
  def test_phase_lead_leads_curve_entry_and_has_zero_steady_state_bias(self):
    cond = AviatorLeadConditioner(dt=0.01)
    # Ramp 0 -> 0.003 over 0.4 s at 18 m/s
    peak_lead = 0.0
    out = 0.0
    for i in range(250):
      t = i * 0.01
      target = 0.003 * min(1.0, t / 0.4)
      out = cond.update(target, speed=18.0, bypass=False)
      if 0.05 <= t <= 0.38:
        peak_lead = max(peak_lead, out - target)
    # During ramp, lead output should genuinely lead target without exceeding MAX_LEAD
    self.assertGreater(peak_lead, 0.00025)
    self.assertLessEqual(peak_lead, AviatorLeadConditioner.MAX_LEAD + 1e-9)
    # At steady state (t = 2.5 s), output settles to exact target with zero bias
    self.assertAlmostEqual(out, 0.003, places=6)

  def test_phase_lead_clamps_step_spike_and_bypasses_at_low_speed(self):
    cond = AviatorLeadConditioner(dt=0.01)
    cond.update(0.0, speed=20.0)
    # Huge discontinuous step -> lead delta must stay strictly <= MAX_LEAD
    out = cond.update(0.020, speed=20.0)
    self.assertLessEqual(out - cond._filt, AviatorLeadConditioner.MAX_LEAD + 1e-9)
    # Low speed bypass (< 8 m/s) returns target unmodified
    cond.reset()
    self.assertEqual(cond.update(0.005, speed=5.0), 0.005)
    self.assertEqual(cond.update(0.008, speed=5.0), 0.008)

  def test_micro_trim_reduces_curve_understeer_within_strict_bounds(self):
    trim = AviatorCurvatureMicroTrim(dt=0.01)
    # Sustained 0.003 rad/m curve with 15% understeer (measured = 0.00255)
    val = 0.0
    for _ in range(400):  # 4.0 s @ 100 Hz
      val = trim.update(0.003, 0.00255, v_ego=18.0, delay_s=0.44, clean=True)
    # Should trim positively to help close understeer, strictly capped at 8% of 0.003 = 0.00024
    self.assertGreater(val, 0.00015)
    self.assertLessEqual(val, 0.08 * 0.003 + 1e-9)
    self.assertLessEqual(val, AviatorCurvatureMicroTrim.MAX_ABS_TRIM + 1e-9)

  def test_micro_trim_leaks_to_zero_on_straights_and_saturation(self):
    trim = AviatorCurvatureMicroTrim(dt=0.01)
    for _ in range(300):
      trim.update(0.003, 0.0024, v_ego=18.0, delay_s=0.44, clean=True)
    self.assertGreater(trim.trim, 0.00015)
    # Return to straightaway (|kappa| < 0.0008): trim must decay smoothly near zero
    for _ in range(300):
      trim.update(0.0002, 0.0002, v_ego=18.0, delay_s=0.44, clean=True)
    self.assertLess(abs(trim.trim), 0.00001)
    # Saturation / unclean frame also decays trim (anti-windup)
    for _ in range(300):
      trim.update(0.003, 0.0024, v_ego=18.0, delay_s=0.44, clean=True)
    before = trim.trim
    for _ in range(100):
      trim.update(0.003, 0.0010, v_ego=18.0, delay_s=0.44, clean=False)
    self.assertLess(trim.trim, before * 0.25)

  def test_micro_trim_caps_at_abs_limit_on_sharp_curves(self):
    trim = AviatorCurvatureMicroTrim(dt=0.01)
    for _ in range(500):
      val = trim.update(0.010, 0.007, v_ego=14.0, delay_s=0.44, clean=True)
    # 8% of 0.010 = 0.0008 > MAX_ABS_TRIM (0.00035) -> must clamp at 0.00035
    self.assertLessEqual(val, AviatorCurvatureMicroTrim.MAX_ABS_TRIM + 1e-9)

  def test_bluepilot_inputs_caches_frame_between_20hz_updates_and_preserves_staleness_check(self):
    from types import SimpleNamespace
    from openpilot.starpilot.car.ford.bluepilot import BluePilotInputs, SETTINGS_REFRESH_FRAMES

    class FakeSM:
      def __init__(self):
        self.seen = {"modelV2": True, "vehicleParameters": True, "lateralDelay": True, "radarState": True}
        self.updated = {"modelV2": True, "vehicleParameters": True, "lateralDelay": True, "radarState": True}
        self.checks_ok = True
        pts = [0.0] * 33
        line = SimpleNamespace(x=pts, y=pts)
        self._data = {
          "modelV2": SimpleNamespace(
            orientationRate=SimpleNamespace(z=pts),
            position=SimpleNamespace(x=pts, y=pts),
            laneLines=[line, line, line, line],
            laneLineProbs=[0.9, 0.9, 0.9, 0.9],
            laneLineStds=[0.1, 0.1, 0.1, 0.1],
            meta=SimpleNamespace(laneChangeState=SimpleNamespace(raw=0), laneChangeDirection=SimpleNamespace(raw=0)),
          ),
          "vehicleParameters": SimpleNamespace(steerRatio=16.8, stiffnessFactor=1.0, roll=0.0, angleOffsetDeg=0.0),
          "lateralDelay": SimpleNamespace(lateralDelay=0.44),
          # StarPilot 0.11.3 capnp LeadData uses .present (NOT legacy .status)
          "radarState": SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=30.0, vRel=-1.0, vLead=20.0)),
        }

      def update(self, _timeout):
        pass

      def all_checks(self, _keys):
        return self.checks_ok

      def __getitem__(self, key):
        return self._data[key]

    bpi = object.__new__(BluePilotInputs)
    bpi.sm = FakeSM()
    bpi.frames = 0
    bpi.controller_choice = None
    bpi.settings = []
    bpi.pending_settings = (None, [])
    bpi.current_inputs_valid = False
    bpi._cached_frame = None
    bpi._model_packet = None
    bpi._model_arrays = {}

    f0 = bpi.update()
    self.assertTrue(bpi.current_inputs_valid)
    # Idle 100 Hz tick: same cached FrameInputs object reused
    bpi.sm.updated = {"modelV2": False, "vehicleParameters": False, "lateralDelay": False}
    f1 = bpi.update()
    self.assertIs(f1, f0)
    self.assertTrue(bpi.current_inputs_valid)
    # Stale timeout on cached tick: current_inputs_valid immediately drops to False
    bpi.sm.checks_ok = False
    f2 = bpi.update()
    self.assertIs(f2, f0)
    self.assertFalse(bpi.current_inputs_valid)
    # New 20 Hz modelV2 arrival rebuilds FrameInputs immediately
    bpi.sm.checks_ok = True
    bpi.sm.updated["modelV2"] = True
    f3 = bpi.update()
    self.assertIsNot(f3, f0)
    self.assertTrue(bpi.current_inputs_valid)
    # Settings refresh tick rebuilds even if SubMaster did not update
    bpi.sm.updated["modelV2"] = False
    bpi.frames = SETTINGS_REFRESH_FRAMES
    f4 = bpi.update()
    self.assertIsNot(f4, f3)

  def test_bluepilot_delphi_mrr_radar_holds_unavailable_for_33_frames_after_unfreeze(self):
    from types import SimpleNamespace
    from opendbc.car import structs
    from opendbc.car.ford.radar_interface import (
      DELPHI_MRR_RADAR_MSG_COUNT,
      DELPHI_MRR_RADAR_UNAVAILABLE_HOLD_FRAMES,
      RadarInterface,
    )

    ri = object.__new__(RadarInterface)
    ri.pts = {0: structs.RadarData.RadarPoint()}
    ri.points = [[10.0, 0.0, 0.0]]
    ri.clusters = []
    ri.scan_index_invalid_cnt = 0
    ri.radar_unavailable_cnt = 0
    ri.prev_headerScanIndex = 0
    ri.radar_unavailable_hold_frames = 0
    vl = {"MRR_Header_InformationDetections": {"CAN_SCAN_INDEX": 0}, "MRR_Header_SensorCoverage": {"CAN_RANGE_COVERAGE": 42}}
    for i in range(1, DELPHI_MRR_RADAR_MSG_COUNT + 1):
      vl[f"MRR_Detection_{i:03d}"] = {
        f"CAN_SCAN_INDEX_2LSB_{i:02d}": 0,
        f"CAN_DET_VALID_LEVEL_{i:02d}": 0,
        f"CAN_DET_RANGE_{i:02d}": 0.0,
      }
    ri.rcp = SimpleNamespace(vl=vl)

    # 5 frozen scan-index frames (all 0) trigger radarUnavailableTemporary and arm 33-frame hold
    for _ in range(5):
      ret = structs.RadarData()
      ri._update_delphi_mrr(ret)
    self.assertTrue(ret.errors.radarUnavailableTemporary)
    self.assertEqual(ri.radar_unavailable_hold_frames, DELPHI_MRR_RADAR_UNAVAILABLE_HOLD_FRAMES)

    # Un-freeze scan index (1, 2, 3, 0, ...): must stay unavailable for all 33 hold frames
    idx = 0
    for step in range(DELPHI_MRR_RADAR_UNAVAILABLE_HOLD_FRAMES):
      idx = (idx + 1) % 4
      vl["MRR_Header_InformationDetections"]["CAN_SCAN_INDEX"] = idx
      ret = structs.RadarData()
      self.assertTrue(ri._update_delphi_mrr(ret))
      self.assertTrue(ret.errors.radarUnavailableTemporary, f"dropped hold early at step {step}")
    self.assertEqual(ri.radar_unavailable_hold_frames, 0)

  def test_bluepilot_aviator_cluster_hud_clears_tja_nags_and_suppresses_missing_line(self):
    from types import SimpleNamespace
    from opendbc.car.ford import fordcan

    captured = {}

    class FakePacker:
      def make_can_msg(self, name, bus, values):
        captured[name] = dict(values)
        return (0, b"", bus)

    can_bus = SimpleNamespace(main=0)
    cp = SimpleNamespace(carFingerprint="LINCOLN_AVIATOR_MK2", openpilotLongitudinalControl=True)
    hud = SimpleNamespace(
      leftLaneDepart=False, rightLaneDepart=False,
      leftLaneVisible=True, rightLaneVisible=False,
      leadVisible=True, leadDistanceBars=3,
    )
    stock_acc = {k: 0 for k in (
      "HaDsply_No_Cs", "HaDsply_No_Cnt", "AccStopStat_D_Dsply", "AccTrgDist2_D_Dsply",
      "AccStopRes_B_Dsply", "TjaWarn_D_Rq", "TjaMsgTxt_D_Dsply", "IaccLamp_D_Rq",
      "AccMsgTxt_D2_Rq", "FcwDeny_B_Dsply", "FcwMemStat_B_Actl", "AccTGap_B_Dsply",
      "CadsAlignIncplt_B_Actl", "AccFllwMde_B_Dsply", "CadsRadrBlck_B_Actl",
      "CmbbPostEvnt_B_Dsply", "AccStopMde_B_Dsply", "FcwMemSens_D_Actl", "FcwMsgTxt_D_Rq",
      "AccWarn_D_Dsply", "FcwVisblWarn_B_Rq", "FcwAudioWarn_B_Rq", "AccTGap_D_Dsply",
      "AccMemEnbl_B_RqDrv", "FdaMem_B_Stat",
    )}
    stock_acc["TjaWarn_D_Rq"] = 4
    stock_acc["TjaMsgTxt_D_Dsply"] = 1
    fordcan.create_acc_ui_msg(FakePacker(), can_bus, cp, True, True, True, False, True, hud, stock_acc)
    self.assertEqual(captured["ACCDATA_3"]["TjaWarn_D_Rq"], 0)
    self.assertEqual(captured["ACCDATA_3"]["TjaMsgTxt_D_Dsply"], 0)
    self.assertEqual(captured["ACCDATA_3"]["FcwVisblWarn_B_Rq"], 1)
    self.assertEqual(captured["ACCDATA_3"]["FcwAudioWarn_B_Rq"], 1)

    stock_lkas = {k: 0 for k in (
      "FeatConfigIpmaActl", "FeatNoIpmaActl", "PersIndexIpma_D_Actl", "AhbcRampingV_D_Rq",
      "LaDenyStats_B_Dsply", "CamraDefog_B_Req", "CamraStats_D_Dsply", "DasAlrtLvl_D_Dsply",
      "DasStats_D_Dsply", "DasWarn_D_Dsply", "AhbHiBeam_D_Rq", "Passthru_63", "Passthru_48",
    )}
    fordcan.create_lkas_ui_msg(FakePacker(), can_bus, True, True, False, hud, stock_lkas, bp_per_line=True)
    # Left visible (1) + Right suppressed (10) = 11
    self.assertEqual(captured["IPMA_Data"]["LaActvStats_D_Dsply"], 11)

  def test_aviator_longitudinal_fixes_stopped_lead_creep_comp_and_ki(self):
    from types import SimpleNamespace
    from opendbc.car.ford.carcontroller import apply_creep_compensation
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR
    from openpilot.starpilot.car.ford.stopped_lead import owner_for

    # 1. Aviator must NOT use Mach-E's 8.5 m RollingStoppedLead trap
    cp_av = SimpleNamespace(
      brand="ford", carFingerprint=CAR.LINCOLN_AVIATOR_MK2,
      openpilotLongitudinalControl=True, passive=False, dashcamOnly=False, notCar=False,
    )
    self.assertIsNone(owner_for(cp_av, 5.5))

    # 2. Rolling creep compensation is gentle (0.20 below 0.5 m/s, 0 at >=2.0 m/s, 0 at accel>=0.10)
    # even during distance-controlled stopping while moving (>=0.3 m/s), while full -0.60 uphill hold
    # latches once actually at rest (standstill or v_ego < 0.3 m/s).
    self.assertAlmostEqual(apply_creep_compensation(-0.01, 0.80, CAR.LINCOLN_AVIATOR_MK2, standstill=False, stopping=False), -0.17, places=2)
    self.assertAlmostEqual(apply_creep_compensation(-0.80, 1.50, CAR.LINCOLN_AVIATOR_MK2, standstill=False, stopping=True), -0.867, places=2)
    self.assertAlmostEqual(apply_creep_compensation(-1.02, 2.06, CAR.LINCOLN_AVIATOR_MK2, standstill=False, stopping=False), -1.02, places=3)
    self.assertAlmostEqual(apply_creep_compensation(0.12, 0.0, CAR.LINCOLN_AVIATOR_MK2, standstill=True, stopping=False), 0.12, places=3)
    self.assertAlmostEqual(apply_creep_compensation(-2.0, 0.0, CAR.LINCOLN_AVIATOR_MK2, standstill=True, stopping=True), -2.6, places=3)
    self.assertAlmostEqual(apply_creep_compensation(-2.0, 0.2, CAR.LINCOLN_AVIATOR_MK2, standstill=False, stopping=True), -2.6, places=3)

    # 3. City/suburban kiV stays smooth at 0.35 up to 22 m/s (49 mph), only gently lifting for highway hills
    fp = {b: {} for b in range(7)}
    fp[0][0x5A] = 8
    cp = CarInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp, [], True, False, False)
    self.assertEqual(list(cp.longitudinalTuning.kiBP), [22.0, 32.0])
    self.assertEqual([round(v, 3) for v in cp.longitudinalTuning.kiV], [0.35, 0.48])

  def test_ford_explorer_mk6_has_full_cd6_parity_while_preserving_vehicle_specs(self):
    from opendbc.bluepilot_lateral.core.values_ext import (
      ANGLE_GAIN_LINCOLN_AVIATOR_CARS, FORD_CD6_CARS, FORD_PINION_GEOMETRY_INDEX,
      FordSafetyFlagsSP, ford_safety_param,
    )
    from opendbc.car.ford.carcontroller import apply_creep_compensation
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR

    self.assertIn(CAR.FORD_EXPLORER_MK6, FORD_CD6_CARS)
    self.assertIn(CAR.LINCOLN_AVIATOR_MK2, FORD_CD6_CARS)
    self.assertIn("FORD_EXPLORER_MK6", ANGLE_GAIN_LINCOLN_AVIATOR_CARS)

    fp = {b: {} for b in range(7)}
    fp[0][0x5A] = 8
    cp_exp = CarInterface.get_params(CAR.FORD_EXPLORER_MK6, fp, [], True, False, False)
    cp_avi = CarInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp, [], True, False, False)

    # Shared CD6 control parameters (identical Nexteer T3T6 PSCM + 10R60 transmission)
    self.assertAlmostEqual(cp_exp.steerActuatorDelay, 0.24, places=3)
    self.assertEqual(list(cp_exp.longitudinalTuning.kiBP), [22.0, 32.0])
    self.assertEqual([round(v, 3) for v in cp_exp.longitudinalTuning.kiV], [0.35, 0.48])
    self.assertAlmostEqual(
      apply_creep_compensation(-0.01, 0.80, CAR.FORD_EXPLORER_MK6, standstill=False, stopping=False),
      apply_creep_compensation(-0.01, 0.80, CAR.LINCOLN_AVIATOR_MK2, standstill=False, stopping=False),
      places=4,
    )

    # Genuine vehicle-specific physical differences preserved (mass, CoG, Panda pinion index)
    self.assertLess(cp_exp.mass, cp_avi.mass)
    self.assertAlmostEqual(cp_exp.centerToFront / cp_exp.wheelbase, 0.44, places=3)
    self.assertAlmostEqual(cp_avi.centerToFront / cp_avi.wheelbase, 0.48, places=3)

    # Both encode their geometry index into Panda SP safety param even when pinion mode is off (100 Hz active)
    sp_exp = ford_safety_param(cp_exp, {"disable_BP_lat_UI": "0", "FordPrefSteerAngleCurvature": "0"})
    self.assertEqual(sp_exp, FordSafetyFlagsSP.BP_LATERAL | (FORD_PINION_GEOMETRY_INDEX["FORD_EXPLORER_MK6"] << 1))
    sp_avi = ford_safety_param(cp_avi, {"disable_BP_lat_UI": "0", "FordPrefSteerAngleCurvature": "0"})
    self.assertEqual(sp_avi, FordSafetyFlagsSP.BP_LATERAL | (FORD_PINION_GEOMETRY_INDEX["LINCOLN_AVIATOR_MK2"] << 1))

  def test_cd6_low_speed_pscm_veff_floor_and_proactive_handoff_blip(self):
    from types import SimpleNamespace
    from opendbc.bluepilot_lateral.core.carcontroller_ext import SharedLateralState
    from opendbc.bluepilot_lateral.host_types import MODEL_T_IDXS
    from openpilot.starpilot.car.ford.starpilot_controller import StarPilotFordController

    def make_ctrl(fp_name: str):
      cp = SimpleNamespace(carFingerprint=fp_name, steerRatio=16.8, wheelbase=3.025)
      model = SimpleNamespace(
        orientationRate=SimpleNamespace(z=[0.0] * len(MODEL_T_IDXS)),
        position=SimpleNamespace(x=[float(i) for i in range(len(MODEL_T_IDXS))]),
        laneLines=[SimpleNamespace(y=[0.0]), SimpleNamespace(y=[1.8]), SimpleNamespace(y=[-1.8])],
        laneLineProbs=[0.0, 0.9, 0.9],
        meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0),
      )
      inputs = SimpleNamespace(
        model=model, lp=SimpleNamespace(steerRatio=16.8), lateral_delay=0.40,
        get_current_curvature=lambda _cs: 0.0,
      )
      ctrl = StarPilotFordController(cp, inputs, SharedLateralState())
      ctrl.use_nextgen_control = False
      ctrl.micro_trim = None
      return ctrl

    def make_cs(v_ego: float, pressed: bool = False):
      return SimpleNamespace(
        out=SimpleNamespace(
          vEgoRaw=v_ego, aEgo=0.0, steeringAngleDeg=0.0, steeringTorque=0.0,
          steeringPressed=pressed, canValid=True, canTimeout=False,
          steerFaultTemporary=False, steerFaultPermanent=False, vehicleSensorsInvalid=False,
        ),
        lat_ctl_lim_stat=0, lat_ctl_ste_stat=2, lat_ctl_telemetry_seen=True,
        eps_current_amps=1.0, chassis_drive_mode=0,
      )

    cc = SimpleNamespace(latActive=True)
    # 1. Low-speed PSCM floor lifts 15 mph (6.7 m/s) curve path_angle vs naive v_ego while keeping 18 m/s unchanged
    for fp_name in ("LINCOLN_AVIATOR_MK2", "FORD_EXPLORER_MK6"):
      ctrl = make_ctrl(fp_name)
      cs_low = make_cs(6.7)
      act = SimpleNamespace(curvature=0.005)
      # Ramp through soft ROC for 20 ticks (0.20 s) so path_angle settles to steady output
      res = None
      for _ in range(20):
        res = ctrl.update_angle_strategy(cc, cs_low, act)
      # Naive v_ego=6.7 * 0.005 * 1.41 = 0.047 rad; with CD6 v_eff=12.43, path_angle >= 0.080 rad
      self.assertGreater(res.path_angle, 0.080, f"{fp_name} low-speed path_angle too weak")
      self.assertLess(res.path_angle, 0.120)

    # 2. Ordinary healthy press-release (lat_ctl_ste_stat=2) must NOT trigger a blind Mode-0 dropout;
    #    genuine closed-loop 0x417 RampOut (lat_ctl_ste_stat=3) triggers the 300 ms pulse + ramp_type=3.
    ctrl = make_ctrl("FORD_EXPLORER_MK6")
    act_zero = SimpleNamespace(curvature=0.0)
    for _ in range(55):  # 0.55 s sustained press @ 100 Hz
      ctrl.update_angle_strategy(cc, make_cs(28.0, pressed=True), act_zero)
    res_rel = ctrl.update_angle_strategy(cc, make_cs(28.0, pressed=False), SimpleNamespace(curvature=0.001))
    self.assertFalse(ctrl.angle_stall_blip_active)
    self.assertGreater(res_rel.path_angle, 0.0)

    # Now simulate genuine PSCM RampOut (0x417 LatCtlSte_D_Stat == 3) while stalled hands-free:
    cs_rampout = make_cs(12.0, pressed=False)
    cs_rampout.lat_ctl_ste_stat = 3
    for _ in range(30):  # 0.25 s @ 100 Hz (2x RampOut acceleration -> arms 300 ms blip)
      res_ro = ctrl.update_angle_strategy(cc, cs_rampout, SimpleNamespace(curvature=0.002))
      if ctrl.angle_stall_blip_active:
        break
    self.assertTrue(ctrl.angle_stall_blip_active)
    self.assertEqual(res_ro.path_angle, 0.0)
    # Run through remaining blip frames -> next frame uses ramp_type=3 (Immediate)
    for _ in range(ctrl.stall_blip_frames_left):
      ctrl.update_angle_strategy(cc, make_cs(12.0, pressed=False), act_zero)
    res_rec = ctrl.update_angle_strategy(cc, make_cs(12.0, pressed=False), SimpleNamespace(curvature=0.001))
    self.assertFalse(ctrl.angle_stall_blip_active)
    self.assertEqual(res_rec.ramp_type, 3)

  def test_cd6_force_stop_distance_control_enabled_for_aviator_and_explorer(self):
    from types import SimpleNamespace
    from openpilot.starpilot.longitudinal.enhanced_stop import vehicle_tune
    from openpilot.starpilot.longitudinal.enhanced_stop_braking import eligible

    for fp_name in ("LINCOLN_AVIATOR_MK2", "FORD_EXPLORER_MK6"):
      tune = vehicle_tune(fp_name)
      self.assertFalse(tune.distance_control)
      self.assertTrue(tune.distance_handoff)
      cp = SimpleNamespace(
        carFingerprint=fp_name, openpilotLongitudinalControl=True,
        passive=False, dashcamOnly=False, notCar=False, longitudinalActuatorDelay=0.15,
      )
      self.assertTrue(eligible(cp))
      cp_no_long = SimpleNamespace(**{**vars(cp), "openpilotLongitudinalControl": False})
      self.assertFalse(eligible(cp_no_long))

  def test_delphi_mrr_publishes_both_scan_pairs_at_16hz(self):
    from types import SimpleNamespace
    from opendbc.car import structs
    from opendbc.car.ford.radar_interface import (
      DELPHI_MRR_RADAR_MSG_COUNT,
      DELPHI_MRR_RADAR_RANGE_COVERAGE,
      RadarInterface,
    )

    ri = object.__new__(RadarInterface)
    ri.pts = {}
    ri.points = []
    ri.clusters = []
    ri.track_id = 1
    ri.scan_index_invalid_cnt = 0
    ri.radar_unavailable_cnt = 0
    ri.prev_headerScanIndex = 3
    ri.radar_unavailable_hold_frames = 0

    vl = {
      "MRR_Header_InformationDetections": {"CAN_SCAN_INDEX": 0},
      "MRR_Header_SensorCoverage": {"CAN_RANGE_COVERAGE": 42},
    }
    for i in range(1, DELPHI_MRR_RADAR_MSG_COUNT + 1):
      vl[f"MRR_Detection_{i:03d}"] = {
        f"CAN_SCAN_INDEX_2LSB_{i:02d}": 0,
        f"CAN_DET_VALID_LEVEL_{i:02d}": 0,
        f"CAN_DET_RANGE_{i:02d}": 0.0,
        f"CAN_DET_AZIMUTH_{i:02d}": 0.0,
        f"CAN_DET_RANGE_RATE_{i:02d}": 0.0,
      }
    ri.rcp = SimpleNamespace(vl=vl)

    published_scans = []
    track_ids = []
    for si in (0, 1, 2, 3, 0, 1):
      vl["MRR_Header_InformationDetections"]["CAN_SCAN_INDEX"] = si
      vl["MRR_Header_SensorCoverage"]["CAN_RANGE_COVERAGE"] = DELPHI_MRR_RADAR_RANGE_COVERAGE[si]
      # Inject a steady 18 m short-range lead on scans 0 & 2, and a 55 m far lead on scans 1 & 3
      d1 = vl["MRR_Detection_001"]
      d1["CAN_SCAN_INDEX_2LSB_01"] = si
      d1["CAN_DET_VALID_LEVEL_01"] = 1
      d1["CAN_DET_RANGE_01"] = 18.0 if si in (0, 2) else 55.0
      d1["CAN_DET_AZIMUTH_01"] = 0.0
      d1["CAN_DET_RANGE_RATE_01"] = -1.0
      ret = structs.RadarData()
      if ri._update_delphi_mrr(ret):
        published_scans.append(si)
        self.assertFalse(ret.errors.wrongConfig)
        self.assertEqual(len(ri.pts), 2)
        near = min(ri.pts.values(), key=lambda p: p.dRel)
        self.assertAlmostEqual(near.dRel, 18.0, delta=0.1)
        track_ids.append(near.trackId)

    self.assertEqual(published_scans, [1, 3, 1])
    self.assertEqual(len(set(track_ids)), 1, f"Track ID flickered across scan pairs: {track_ids}")

  def test_mass_scaled_curve_speed_and_cd6_existing_brake(self):
    from types import SimpleNamespace
    from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, MAX_LAT_ACCEL, lat_accel_limit_for_mass
    from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

    self.assertAlmostEqual(lat_accel_limit_for_mass(0.0), MAX_LAT_ACCEL)
    self.assertAlmostEqual(lat_accel_limit_for_mass(1400.0), MAX_LAT_ACCEL)
    self.assertAlmostEqual(lat_accel_limit_for_mass(2050.0), 2.12, delta=0.02)
    self.assertAlmostEqual(lat_accel_limit_for_mass(2220.0), 1.95, delta=0.01)

    model = SimpleNamespace(
      position=SimpleNamespace(t=[0.0, 1.0, 2.0, 3.0]),
      velocity=SimpleNamespace(x=[18.0, 18.0, 18.0, 18.0]),
      orientationRate=SimpleNamespace(z=[0.0, 0.05, 0.12, 0.05]),  # peak 2.16 m/s^2
    )
    compact = CurveSpeed(0.05, max_lat_accel=lat_accel_limit_for_mass(1400.0))
    aviator = CurveSpeed(0.05, max_lat_accel=lat_accel_limit_for_mass(2220.0))
    self.assertEqual(compact.update(model, 0.0), 0.0)
    self.assertLess(aviator.update(model, 0.0), 0.0)

    cp = SimpleNamespace(
      carFingerprint="LINCOLN_AVIATOR_MK2", brand="ford", mass=2220.0,
      openpilotLongitudinalControl=True, passive=False, dashcamOnly=False, notCar=False,
      longitudinalActuatorDelay=0.4, vEgoStopping=0.5, steerRatio=16.8, wheelbase=3.025,
      longitudinalTuning=SimpleNamespace(kiBP=[0.0], kiV=[0.35]),
      safetyConfigs=[SimpleNamespace(safetyParam=0)], alternativeExperience=0,
    )
    lp = LongitudinalPlanner(cp)
    self.assertTrue(lp.cd6_distance_braking)
    self.assertAlmostEqual(lp.curve_speed.max_lat_accel, 1.95, delta=0.01)

  def test_universal_force_stop_distance_braking_and_ford_mild_brake_rate(self):
    from types import SimpleNamespace
    from opendbc.car.ford.carcontroller import apply_brake_rate_limit
    from opendbc.car.ford.values import CAR
    from openpilot.starpilot.longitudinal.enhanced_stop_braking import eligible

    for fp, pcm in (("FORD_F_150_MK14", False), ("TOYOTA_COROLLA_TSS2", False), ("HONDA_CIVIC", True)):
      cp = SimpleNamespace(
        carFingerprint=fp, openpilotLongitudinalControl=True, pcmCruise=pcm,
        passive=False, dashcamOnly=False, notCar=False, longitudinalActuatorDelay=0.25,
      )
      self.assertTrue(eligible(cp), f"{fp} should qualify for universal ForceStop distance braking")
      self.assertFalse(eligible(SimpleNamespace(**{**vars(cp), "openpilotLongitudinalControl": False})))

    # Mild brake onset (-2.0 m/s^3) now applies cleanly across all Ford/Lincoln vehicles, not only Mach-E/CD6
    accel, gas = apply_brake_rate_limit(
      -0.8, -0.8, 0.0, 15.0, CAR.FORD_F_150_MK14, stopping=False, standstill=False, fcw=False,
    )
    self.assertAlmostEqual(accel, -0.04, places=3)
    self.assertAlmostEqual(gas, -0.04, places=3)
    # Moderate braking (-1.0 m/s^2) drops immediately below 0 at -3.5 m/s^3 (zero positive-to-negative hang!)
    accel_mod, _ = apply_brake_rate_limit(
      -1.0, -1.0, 2.0, 15.0, CAR.FORD_F_150_MK14, stopping=False, standstill=False, fcw=False,
    )
    self.assertAlmostEqual(accel_mod, -0.07, places=3)
    # Urgent non-FCW braking (-2.0 / -3.0 m/s^2) opens progressively (up to 14.0 m/s^3) to preserve stopping clearance
    accel_hard, _ = apply_brake_rate_limit(
      -2.0, -2.0, 2.0, 15.0, CAR.FORD_F_150_MK14, stopping=False, standstill=False, fcw=False,
    )
    self.assertAlmostEqual(accel_hard, -0.1657, places=3)
    accel_urg, _ = apply_brake_rate_limit(
      -3.0, -3.0, 2.0, 15.0, CAR.FORD_F_150_MK14, stopping=False, standstill=False, fcw=False,
    )
    self.assertAlmostEqual(accel_urg, -0.28, places=3)
    # Emergency FCW/AEB passes full braking through immediately with zero rate throttling!
    accel_fcw, gas_fcw = apply_brake_rate_limit(
      -3.0, -3.0, 2.0, 15.0, CAR.FORD_F_150_MK14, stopping=False, standstill=False, fcw=True,
    )
    self.assertAlmostEqual(accel_fcw, -3.0, places=3)
    self.assertAlmostEqual(gas_fcw, -3.0, places=3)

  def test_pid_tracks_shrinking_pos_limit_and_ford_takeoff_limit_tapers_with_speed(self):
    from types import SimpleNamespace
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR, CarControllerParams
    from openpilot.common.pid import PIDController

    # 1. Ford ICE automatics (Aviator, F-150) stay capped at CarControllerParams.ACCEL_MAX (2.0 m/s^2)
    #    even with faster_takeoffs=True so the 10R60/10R80 never enters WOT 1st-gear shift-hold;
    #    single-speed Ford EVs (Mach-E, Lightning) retain the 3.5 -> 2.0 takeoff taper.
    for ice_fp in (CAR.LINCOLN_AVIATOR_MK2, CAR.FORD_F_150_MK14):
      cp_ice = SimpleNamespace(carFingerprint=ice_fp)
      self.assertEqual(CarInterface.get_pid_accel_limits(cp_ice, 0.0, 20.0, faster_takeoffs=True)[1],
                       CarControllerParams.ACCEL_MAX)
      self.assertEqual(CarInterface.get_pid_accel_limits(cp_ice, 5.0, 20.0, faster_takeoffs=True)[1],
                       CarControllerParams.ACCEL_MAX)
      self.assertAlmostEqual(CarInterface.get_pid_accel_limits(cp_ice, 19.6, 20.0, faster_takeoffs=True)[1], 0.2, places=4)
    for ev_fp in (CAR.FORD_MUSTANG_MACH_E_MK1, CAR.FORD_F_150_LIGHTNING_MK1):
      cp_ev = SimpleNamespace(carFingerprint=ev_fp)
      self.assertEqual(CarInterface.get_pid_accel_limits(cp_ev, 0.0, 20.0, faster_takeoffs=True)[1], 3.5)
      self.assertEqual(CarInterface.get_pid_accel_limits(cp_ev, 5.0, 20.0, faster_takeoffs=True)[1], 3.5)
      self.assertAlmostEqual(CarInterface.get_pid_accel_limits(cp_ev, 10.0, 20.0, faster_takeoffs=True)[1],
                             CarControllerParams.ACCEL_MAX, places=4)
      self.assertAlmostEqual(CarInterface.get_pid_accel_limits(cp_ev, 19.6, 20.0, faster_takeoffs=True)[1], 0.2, places=4)

    # 1b. Hardware RPM shift-hold failsafe: leaves normal shifts (<= 3500 RPM), EVs, and highway (>= 22 m/s)
    #     untouched, and feathers AccPrpl_A_Rq down to 0.25 m/s^2 by 4200 RPM on low/mid-speed ICE holds.
    from opendbc.car.ford.carcontroller import apply_ford_ice_rpm_shift_guard
    self.assertAlmostEqual(apply_ford_ice_rpm_shift_guard(1.8, 2800.0, 10.0, CAR.LINCOLN_AVIATOR_MK2), 1.8, places=4)
    self.assertAlmostEqual(apply_ford_ice_rpm_shift_guard(1.8, 3500.0, 10.0, CAR.LINCOLN_AVIATOR_MK2), 1.8, places=4)
    self.assertLess(apply_ford_ice_rpm_shift_guard(1.8, 3900.0, 12.0, CAR.LINCOLN_AVIATOR_MK2), 1.1)
    self.assertAlmostEqual(apply_ford_ice_rpm_shift_guard(1.8, 4500.0, 13.0, CAR.LINCOLN_AVIATOR_MK2), 0.25, places=4)
    self.assertAlmostEqual(apply_ford_ice_rpm_shift_guard(1.8, 4500.0, 25.0, CAR.LINCOLN_AVIATOR_MK2), 1.8, places=4)
    self.assertAlmostEqual(apply_ford_ice_rpm_shift_guard(1.8, 4500.0, 12.0, CAR.FORD_MUSTANG_MACH_E_MK1), 1.8, places=4)

    # 2. PIDController must never trap stale positive integrator above a dynamically lowered pos_limit
    pid = PIDController(0.0, ([22.0, 32.0], [0.35, 0.48]), pos_limit=3.5, neg_limit=-3.5, rate=100)
    for _ in range(500):
      pid.update(error=1.5, speed=15.0, feedforward=0.5)
    self.assertGreater(pid.i, 1.5)
    # Approach cruise speed -> pos_limit drops to 0.20; integrator tracks down cleanly without staying trapped
    pid.set_limits(pos_limit=0.20, neg_limit=-3.5)
    out_cruise = pid.update(error=0.40, speed=19.3, feedforward=0.40)
    self.assertLessEqual(pid.i, 0.20 + 1e-9)
    self.assertAlmostEqual(out_cruise, 0.20, places=4)
    # Planner immediately asks for -0.32 m/s^2 braking -> output turns negative on the very first frame (no 6s cliff!)
    out_brake = pid.update(error=-0.32, speed=19.3, feedforward=-0.32)
    self.assertLess(out_brake, -0.10)

  def test_cd6_highway_smoother_releases_throttle_immediately_and_preserves_close_braking(self):
    from types import SimpleNamespace
    from opendbc.bluepilot_lateral.hosts.starpilot.lateral import FrameInputs
    from opendbc.car import structs
    from opendbc.car.ford.carcontroller import CarController
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR, DBC

    fp = {b: {} for b in range(7)}
    fp[0][0x5A] = 8
    cp = CarInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp, [], True, False, False)
    cc_ctrl = CarController(DBC[CAR.LINCOLN_AVIATOR_MK2], cp)
    cc_ctrl.bp_speed_allow = True
    cc_ctrl.bp_accel_last = 0.66
    cc_ctrl.accel = 0.66
    cc_ctrl.bluepilot_inputs = SimpleNamespace(update=lambda: FrameInputs(), lead_one=(75.0, -5.0, 25.0))  # ttc=15s, headway=2.5s

    def make_inputs(v_ego: float, accel_req: float):
      CC = structs.CarControl.new_message()
      CC.enabled = True
      CC.longActive = True
      CC.orientationNED = [0.0, 0.0, 0.0]
      CC.actuators.accel = accel_req
      CC.actuators.longControlState = structs.CarControl.Actuators.LongControlState.pid
      cs_out = structs.CarState.new_message()
      cs_out.vEgo = v_ego
      cs_out.vEgoRaw = v_ego
      cs_out.canValid = True
      cs_out.gearShifter = structs.CarState.GearShifter.drive
      cs_out.cruiseState.available = True
      cs_out.cruiseState.enabled = True
      CS = SimpleNamespace(
        out=cs_out.as_reader(),
        buttons_stock_values={k: 0 for k in (
          "CcAslButtnCnclPress", "CcAslButtnCnclResPress", "CcAslButtnDeny_B_Actl", "CcAslButtnIndxDecPress",
          "CcAslButtnIndxIncPress", "CcAslButtnOffCnclPress", "CcAslButtnOnOffCncl", "CcAslButtnOnPress",
          "CcAslButtnResDecPress", "CcAslButtnResIncPress", "CcAslButtnResPress", "CcAslButtnSetDecPress",
          "CcAslButtnSetIncPress", "CcAslButtnSetPress", "CcButtnOffPress", "CcButtnOnOffPress",
          "CcButtnOnPress", "LaSwtchPos_D_Stat", "TjaButtnOnOffPress",
        )},
        acc_tja_status_stock_values={"Tja_D_Stat": 0, **{k: 0 for k in (
          "HaDsply_No_Cs", "HaDsply_No_Cnt", "AccStopStat_D_Dsply", "AccTrgDist2_D_Dsply",
          "AccStopRes_B_Dsply", "TjaWarn_D_Rq", "TjaMsgTxt_D_Dsply", "IaccLamp_D_Rq",
          "AccMsgTxt_D2_Rq", "FcwDeny_B_Dsply", "FcwMemStat_B_Actl", "AccTGap_B_Dsply",
          "CadsAlignIncplt_B_Actl", "AccFllwMde_B_Dsply", "CadsRadrBlck_B_Actl",
          "CmbbPostEvnt_B_Dsply", "AccStopMde_B_Dsply", "FcwMemSens_D_Actl", "FcwMsgTxt_D_Rq",
          "AccWarn_D_Dsply", "FcwVisblWarn_B_Rq", "FcwAudioWarn_B_Rq", "AccTGap_D_Dsply",
          "AccMemEnbl_B_RqDrv", "FdaMem_B_Stat",
        )}},
        lkas_status_stock_values={k: 0 for k in (
          "FeatConfigIpmaActl", "FeatNoIpmaActl", "PersIndexIpma_D_Actl", "AhbcRampingV_D_Rq",
          "LaDenyStats_B_Dsply", "CamraDefog_B_Req", "CamraStats_D_Dsply", "DasAlrtLvl_D_Dsply",
          "DasStats_D_Dsply", "DasWarn_D_Dsply", "AhbHiBeam_D_Rq", "Passthru_63", "Passthru_48",
        )},
        lateral_motion_control=None,
      )
      return CC.as_reader(), CS

    # 1. Lifting from +0.66 to -0.50 on highway (ttc=15s, headway=2.5s): drops immediately below 0.0 (no +0.66 hang!)
    cc_ctrl.frame = 0
    CC, CS = make_inputs(30.0, -0.50)
    out, _ = cc_ctrl.update(CC, CS, 0)
    self.assertLess(out.accel, 0.0)
    self.assertAlmostEqual(out.accel, -0.016, places=4)

    # 2. Close headway (0.9s, SEG 11 case) bypasses smoother completely (only normal -2.0 m/s^3 mild brake limit applies)
    cc_ctrl.bp_accel_last = 0.0
    cc_ctrl.accel = 0.0
    cc_ctrl.bluepilot_inputs.lead_one = (21.6, -1.5, 22.5)  # headway=0.9s <= 1.2s
    cc_ctrl.frame = 0
    CC, CS = make_inputs(24.0, -0.70)
    out_close, _ = cc_ctrl.update(CC, CS, 0)
    self.assertAlmostEqual(out_close.accel, -0.04, places=4)

    # 3. Strong braking (-1.2 m/s^2) bypasses both mild limit and highway smoother (-3.5 m/s^3 step = -0.07)
    cc_ctrl.bp_accel_last = 0.0
    cc_ctrl.accel = 0.0
    cc_ctrl.bluepilot_inputs.lead_one = (75.0, -5.0, 25.0)
    cc_ctrl.frame = 0
    CC, CS = make_inputs(30.0, -1.20)
    out_hard, _ = cc_ctrl.update(CC, CS, 0)
    self.assertAlmostEqual(out_hard.accel, -0.07, places=4)

    # 4. Signaling to pass bypasses highway gas=0 cap so LaneChangeGap can accelerate smoothly
    cc_ctrl.bp_accel_last = 0.0
    cc_ctrl.accel = 0.0
    cc_ctrl.bluepilot_inputs.lead_one = (30.0, -0.5, 29.5)  # v_rel < -0.1, headway = 1.0s < 1.5s
    cc_ctrl.frame = 0
    CC, CS = make_inputs(30.0, 0.50)
    out_nosig, _ = cc_ctrl.update(CC, CS, 0)
    self.assertEqual(out_nosig.gas, 0.0)
    cc_ctrl.frame = 0
    cs_sig = CS.out.as_builder()
    cs_sig.leftBlinker = True
    CS.out = cs_sig.as_reader()
    out_sig, _ = cc_ctrl.update(CC, CS, 0)
    self.assertAlmostEqual(out_sig.gas, 0.50, places=3)

  def test_f150_lightning_and_mache_full_aviator_parity(self):
    from collections import defaultdict
    from types import SimpleNamespace
    from opendbc.bluepilot_lateral.core.carcontroller_ext import SharedLateralState
    from opendbc.bluepilot_lateral.host_types import MODEL_T_IDXS
    from opendbc.bluepilot_lateral.hosts.starpilot.lateral import FrameInputs
    from opendbc.car import structs
    from opendbc.car.ford import fordcan
    from opendbc.car.ford.carcontroller import CarController, apply_creep_compensation
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR, DBC
    from openpilot.starpilot.car.ford.starpilot_controller import StarPilotFordController
    from openpilot.starpilot.lateral.lane_clearance import interface_dimensions
    from openpilot.starpilot.longitudinal.enhanced_stop import vehicle_tune

    fp = {b: {} for b in range(7)}
    fp[0][0x5A] = 8
    fp[2].update({0x3D6: 8, 0x186: 8})

    # 1. Body clearance dimensions (including Mustang Mach-E), EV vs 10R80 longitudinal kiV, and ForceStop distance_control
    me_body = interface_dimensions(CarInterface, SimpleNamespace(carFingerprint=CAR.FORD_MUSTANG_MACH_E_MK1))
    self.assertIsNotNone(me_body)
    self.assertTrue(me_body.valid)
    self.assertAlmostEqual(me_body.width, 1.882, places=3)

    cp_f150 = CarInterface.get_params(CAR.FORD_F_150_MK14, fp, [], True, False, False)
    cp_light = CarInterface.get_params(CAR.FORD_F_150_LIGHTNING_MK1, fp, [], True, False, False)
    cp_mache = CarInterface.get_params(CAR.FORD_MUSTANG_MACH_E_MK1, fp, [], True, False, False)

    self.assertEqual([round(v, 3) for v in cp_light.longitudinalTuning.kiBP], [10.0, 20.0])
    self.assertEqual([round(v, 3) for v in cp_light.longitudinalTuning.kiV], [0.42, 0.5])
    self.assertEqual([round(v, 3) for v in cp_mache.longitudinalTuning.kiV], [0.3])
    self.assertAlmostEqual(cp_mache.steerActuatorDelay, 0.10, places=3)
    self.assertEqual([round(v, 3) for v in cp_f150.longitudinalTuning.kiBP], [22.0, 32.0])
    self.assertEqual([round(v, 3) for v in cp_f150.longitudinalTuning.kiV], [0.35, 0.48])

    for name in ("FORD_F_150_MK14", "FORD_F_150_LIGHTNING_MK1", "FORD_MUSTANG_MACH_E_MK1"):
      self.assertTrue(vehicle_tune(name).distance_handoff, name)
      self.assertFalse(vehicle_tune(name).distance_control, name)

    # 2. Gentle 10R80 rolling creep on F-150; EVs skip rolling creep while holding at standstill
    self.assertAlmostEqual(apply_creep_compensation(-0.01, 0.80, CAR.FORD_F_150_MK14, standstill=False, stopping=False), -0.17, places=2)
    self.assertAlmostEqual(apply_creep_compensation(-0.01, 0.80, CAR.FORD_F_150_LIGHTNING_MK1, standstill=False, stopping=False), -0.01, places=4)
    self.assertAlmostEqual(apply_creep_compensation(-0.01, 0.0, CAR.FORD_F_150_LIGHTNING_MK1, standstill=True, stopping=True), -0.61, places=4)

    # 3. 20 Hz Next-Gen lateral enabled on F-150, Lightning, and Mach-E with c3 strictly 0.0
    def make_ctrl(cp):
      model = SimpleNamespace(
        orientationRate=SimpleNamespace(z=[0.004 * 18.0] * len(MODEL_T_IDXS)),
        position=SimpleNamespace(x=[18.0 * t for t in MODEL_T_IDXS]),
        laneLines=[SimpleNamespace(y=[0.0]), SimpleNamespace(y=[1.8]), SimpleNamespace(y=[-1.8])],
        laneLineProbs=[0.0, 0.9, 0.9],
        meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0),
      )
      inputs = SimpleNamespace(
        model=model, lp=SimpleNamespace(steerRatio=cp.steerRatio), lateral_delay=0.38,
        get_current_curvature=lambda _cs: 0.0030,  # 25% understeer
      )
      return StarPilotFordController(cp, inputs, SharedLateralState())

    for cp in (cp_f150, cp_light, cp_mache):
      ctrl = make_ctrl(cp)
      self.assertIsNotNone(ctrl.nextgen, str(cp.carFingerprint))
      self.assertTrue(ctrl.use_nextgen_control, str(cp.carFingerprint))
      self.assertAlmostEqual(ctrl._steer_dt, 0.05, places=4)
      cc = structs.CarControl.new_message(enabled=True, latActive=True)
      cc.actuators.curvature = 0.0040
      cs_out = structs.CarState.new_message(canValid=True, vEgo=18.0, vEgoRaw=18.0, yawRate=-0.0030 * 18.0)
      CS = SimpleNamespace(
        out=cs_out.as_reader(),
        lat_ctl_lim_stat=0, lat_ctl_ste_stat=2, lat_ctl_telemetry_seen=True,
        eps_current_amps=55.0 if cp.carFingerprint == CAR.FORD_MUSTANG_MACH_E_MK1 else 10.0,
        chassis_drive_mode=0,
      )
      for _ in range(40):  # 2.0 s @ 20 Hz
        res = ctrl.update_angle_strategy(cc.as_reader(), CS, cc.as_reader().actuators)
        self.assertEqual(res.curvature_rate, 0.0, f"{cp.carFingerprint} must keep c3 == 0 on CAN-FD")
      # Smith Predictor must actively close the 25% curve understeer on all 3 platforms (even with Mach-E 0x082=55A)
      self.assertGreater(ctrl.nextgen.last_smith_trim, 0.0002, f"Smith inactive on {cp.carFingerprint}")

    # 4. Ordinary press-release does NOT drop steering on F-150 / Lightning; genuine 0x3CC RampOut does
    for cp in (cp_f150, cp_light):
      ctrl = make_ctrl(cp)
      cc_zero = structs.CarControl.new_message(enabled=True, latActive=True)
      cc_zero.actuators.curvature = 0.0
      cs_press = SimpleNamespace(
        out=structs.CarState.new_message(canValid=True, vEgo=26.0, vEgoRaw=26.0, steeringPressed=True).as_reader(),
        lat_ctl_lim_stat=0, lat_ctl_ste_stat=2, lat_ctl_telemetry_seen=True, eps_current_amps=5.0, chassis_drive_mode=0,
      )
      cs_rel = SimpleNamespace(
        out=structs.CarState.new_message(canValid=True, vEgo=26.0, vEgoRaw=26.0, steeringPressed=False).as_reader(),
        lat_ctl_lim_stat=0, lat_ctl_ste_stat=2, lat_ctl_telemetry_seen=True, eps_current_amps=5.0, chassis_drive_mode=0,
      )
      for _ in range(12):  # 0.60 s @ 20 Hz
        ctrl.update_angle_strategy(cc_zero.as_reader(), cs_press, cc_zero.as_reader().actuators)
      ctrl.update_angle_strategy(cc_zero.as_reader(), cs_rel, cc_zero.as_reader().actuators)
      self.assertFalse(ctrl.angle_stall_blip_active, f"{cp.carFingerprint} must not blind-drop on healthy release")

      # Genuine 0x3CC RampOut (LatCtlSte_D_Stat == 3) triggers closed-loop 300 ms recovery blip
      cs_ro = SimpleNamespace(
        out=structs.CarState.new_message(canValid=True, vEgo=14.0, vEgoRaw=14.0, steeringPressed=False).as_reader(),
        lat_ctl_lim_stat=0, lat_ctl_ste_stat=3, lat_ctl_telemetry_seen=True, eps_current_amps=5.0, chassis_drive_mode=0,
      )
      cc_turn = structs.CarControl.new_message(enabled=True, latActive=True)
      cc_turn.actuators.curvature = 0.002
      res_blip = None
      for _ in range(10):
        res_blip = ctrl.update_angle_strategy(cc_turn.as_reader(), cs_ro, cc_turn.as_reader().actuators)
        if ctrl.angle_stall_blip_active:
          break
      self.assertTrue(ctrl.angle_stall_blip_active, str(cp.carFingerprint))
      self.assertEqual(res_blip.path_angle, 0.0)

    # 5. Mach-E gets highway following smoother + split precharge/brake hysteresis + clean no-nag cluster HUD
    cc_me = CarController(DBC[CAR.FORD_MUSTANG_MACH_E_MK1], cp_mache)
    cc_me.bluepilot_inputs = SimpleNamespace(update=lambda: FrameInputs(), lead_one=(50.0, 0.0, 28.0))
    cc_me.bp.update = lambda *a, **k: False
    cc_msg = structs.CarControl.new_message(enabled=True, longActive=True, latActive=False)
    cc_msg.actuators.accel = 0.6
    cs_me = SimpleNamespace(
      out=structs.CarState.new_message(vEgo=28.0, vEgoRaw=28.0, canValid=True).as_reader(),
      buttons_stock_values=defaultdict(int),
      acc_tja_status_stock_values=defaultdict(int, TjaWarn_D_Rq=4, TjaMsgTxt_D_Dsply=1),
      lkas_status_stock_values=defaultdict(int),
    )
    cc_me.frame = 0
    cc_me.update(cc_msg.as_reader(), cs_me, 0)
    self.assertTrue(cc_me.bp_speed_allow)
    self.assertAlmostEqual(cc_me.gas, 0.2, places=3)

    captured = {}
    class _FakePacker:
      def make_can_msg(self, name, bus, values):
        captured[name] = dict(values)
        return (0, b"", bus)
    hud = SimpleNamespace(leftLaneDepart=False, rightLaneDepart=False, leftLaneVisible=True, rightLaneVisible=False, leadVisible=True, leadDistanceBars=3)
    for cp in (cp_f150, cp_light, cp_mache):
      fordcan.create_acc_ui_msg(_FakePacker(), SimpleNamespace(main=0), cp, True, True, True, False, True, hud,
                                defaultdict(int, TjaWarn_D_Rq=4, TjaMsgTxt_D_Dsply=1))
      self.assertEqual(captured["ACCDATA_3"]["TjaWarn_D_Rq"], 0, str(cp.carFingerprint))
      self.assertEqual(captured["ACCDATA_3"]["TjaMsgTxt_D_Dsply"], 0, str(cp.carFingerprint))
      self.assertEqual(captured["ACCDATA_3"]["FcwAudioWarn_B_Rq"], 1, str(cp.carFingerprint))

  def test_stratosphere_lane_change_keeps_precision_and_preserves_curve_curvature(self):
    from types import SimpleNamespace
    from opendbc.car import structs
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR
    from openpilot.starpilot.car.ford.starpilot_controller import StarPilotFordController

    fp = {b: {} for b in range(7)}
    cp_av = FordInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp, [], False, False, False)
    v = 27.0  # ~60 mph right curve (road_k = +0.0012) + right lane change (req = +0.0017)
    inputs = SimpleNamespace(
      model=SimpleNamespace(
        meta=SimpleNamespace(laneChangeState=2, laneChangeDirection=2),
        orientationRate=SimpleNamespace(z=[0.0012 * v] * 33),
        position=SimpleNamespace(x=[float(i) for i in range(33)]),
      ),
      lp=SimpleNamespace(steeringAngleOffsetDeg=0.0),
      lateral_delay=0.24,
      get_current_curvature=lambda _cs: 0.0012,
    )
    shared = SimpleNamespace(
      path_angle_last=0.032,
      precision_type=1,
      bp_curvature_deviation_limited=False,
      human_turn_detector=SimpleNamespace(update=lambda *a, **k: False, reset=lambda: None),
    )
    ctrl = StarPilotFordController(cp_av, inputs, shared)
    # Even if a user manually lowered lane_change_factor_high_ang to 0.85, Stratosphere keeps
    # precision=1 and only scales the +0.0005 lane-change delta, preserving 100% of +0.0012 road curve.
    ctrl.lane_change_factor_high_ang = 0.85
    cc = structs.CarControl.new_message(enabled=True, latActive=True)
    cc.actuators.curvature = 0.0017
    cs_out = structs.CarState.new_message(canValid=True, vEgo=v, vEgoRaw=v, steeringTorque=0.0)
    cs = SimpleNamespace(
      out=cs_out.as_reader(), eps_current_amps=5.0, lat_ctl_telemetry_seen=False,
      lat_ctl_ste_stat=0, lat_ctl_lim_stat=0, chassis_drive_mode=1,
    )
    res = ctrl.update_angle_strategy(cc.as_reader(), cs, cc.as_reader().actuators)
    self.assertEqual(res.precision_type, 1)
    # Preserved curvature must be ~0.0012 + 0.0005 * 0.905 = 0.00165 (NOT 0.0017 * 0.85 = 0.00144!)
    self.assertGreater(ctrl.bp_kappa_cmd, 0.00160)

  def test_angle_smoother_bypassed_on_all_angle_fords_and_preserved_on_fallback(self):
    from types import SimpleNamespace
    from opendbc.car import structs
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR, FORD_ANGLE_CARS
    from openpilot.starpilot.car.ford.starpilot_controller import StarPilotFordController

    fp = {b: {} for b in range(7)}
    v = 25.0

    def run_small_step(car_fp, *, force_legacy: bool = False):
      cp = FordInterface.get_params(car_fp, fp, [], False, False, False)
      inputs = SimpleNamespace(
        model=SimpleNamespace(
          meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0),
          orientationRate=SimpleNamespace(z=[0.0] * 33),
          position=SimpleNamespace(x=[float(i) for i in range(33)]),
        ),
        lp=SimpleNamespace(steeringAngleOffsetDeg=0.0),
        lateral_delay=0.24,
        get_current_curvature=lambda _cs: 0.0,
      )
      shared = SimpleNamespace(
        path_angle_last=0.0,
        precision_type=1,
        bp_curvature_deviation_limited=False,
        human_turn_detector=SimpleNamespace(update=lambda *a, **k: False, reset=lambda: None),
      )
      ctrl = StarPilotFordController(cp, inputs, shared)
      if force_legacy:
        ctrl.use_nextgen_control = False
      ctrl.smoother.configure(True, 2.0)  # 0.0005 rad wire deadband
      cs = SimpleNamespace(
        out=structs.CarState.new_message(canValid=True, vEgo=v, vEgoRaw=v, steeringTorque=0.0).as_reader(),
        eps_current_amps=5.0, lat_ctl_telemetry_seen=False, lat_ctl_ste_stat=0, lat_ctl_lim_stat=0, chassis_drive_mode=1,
      )
      cc0 = structs.CarControl.new_message(enabled=True, latActive=True)
      cc0.actuators.curvature = 0.0
      ctrl.update_angle_strategy(cc0.as_reader(), cs, cc0.as_reader().actuators)
      # Small 0.0003 rad target (< 0.0005 rad wire deadband): Next-Gen passes smoothly, Legacy fallback holds at 0.0
      cc1 = structs.CarControl.new_message(enabled=True, latActive=True)
      cc1.actuators.curvature = 0.000012
      res = ctrl.update_angle_strategy(cc1.as_reader(), cs, cc1.as_reader().actuators)
      return ctrl.use_nextgen_control, res.path_angle

    # All 15 angle/curvature Fords run Stratosphere Next-Gen and bypass AngleSmoother.wire deadband
    for ng_car in FORD_ANGLE_CARS:
      is_ng, pa = run_small_step(ng_car)
      self.assertTrue(is_ng, str(ng_car))
      self.assertGreater(pa, 0.0, f"{ng_car} must bypass AngleSmoother.wire deadband")

    # Non-Next-Gen fallback (e.g. Transit LKA / unknown fingerprint or forced legacy) preserves AngleSmoother.wire hold
    for legacy_car, force_legacy in ((CAR.FORD_TRANSIT_MK5, False), (CAR.FORD_ESCAPE_MK4, True)):
      is_ng, pa = run_small_step(legacy_car, force_legacy=force_legacy)
      self.assertFalse(is_ng, str(legacy_car))
      self.assertEqual(pa, 0.0, f"{legacy_car} must preserve BluePilot #171 AngleSmoother.wire hold")

  def test_mach_e_baseline_gain_and_angle_car_flm_skip(self):
    from types import SimpleNamespace
    from opendbc.bluepilot_lateral.core.values_ext import ANGLE_GAIN_CANFD_SUV, ANGLE_GAIN_MACH_E
    from opendbc.car import structs
    from opendbc.car.ford.values import CAR, FordFlags
    from openpilot.common.params import Params
    from openpilot.common.prefix import OpenpilotPrefix
    from openpilot.starpilot.car.ford.starpilot_controller import StarPilotFordController
    from openpilot.system.manager.process_config import steering_learning

    def gains_for(car_fp):
      cp = SimpleNamespace(carFingerprint=car_fp, flags=int(FordFlags.CANFD), wheelbase=2.984)
      ctrl = StarPilotFordController(cp, SimpleNamespace(), SimpleNamespace())
      ctrl.update_angle_params(None)
      return (ctrl.path_angle_gain_lowC_highV, ctrl.path_angle_gain_highC_highV)

    self.assertEqual(gains_for(CAR.FORD_MUSTANG_MACH_E_MK1), ANGLE_GAIN_MACH_E)
    self.assertEqual(ANGLE_GAIN_MACH_E, (0.92, 1.10))
    self.assertEqual(gains_for(CAR.FORD_ESCAPE_MK4_5), ANGLE_GAIN_CANFD_SUV)
    self.assertEqual(ANGLE_GAIN_CANFD_SUV, (1.00, 1.05))

    with OpenpilotPrefix():
      params = Params()
      cp_angle = structs.CarParams.new_message(
        brand="ford", carFingerprint="FORD_MUSTANG_MACH_E_MK1",
        steerControlType=structs.CarParams.SteerControlType.angle,
      )
      cp_torque = structs.CarParams.new_message(
        brand="hyundai", carFingerprint="HYUNDAI_IONIQ_6",
        steerControlType=structs.CarParams.SteerControlType.torque,
      )
      self.assertFalse(steering_learning(False, params, cp_angle))
      self.assertFalse(steering_learning(True, params, cp_angle))
      self.assertTrue(steering_learning(False, params, cp_torque))
      self.assertTrue(steering_learning(True, params, cp_torque))

  def test_nextgen_lead_pole_calms_20hz_jitter_and_cd6_highway_sweeper_gain(self):
    from types import SimpleNamespace
    from opendbc.bluepilot_lateral.core.carcontroller_ext import SharedLateralState
    from opendbc.bluepilot_lateral.host_types import MODEL_T_IDXS
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR
    from openpilot.starpilot.car.ford.aviator_nextgen_control import (
      AviatorNextGenLateral, CANFD_BOF_PLANT_CONFIG, CANFD_SUV_PLANT_CONFIG, CAN_C2_PLANT_CONFIG, DEFAULT_AVIATOR_PLANT_CONFIG,
    )
    from openpilot.starpilot.car.ford.starpilot_controller import StarPilotFordController

    # 1. All 4 Next-Gen configs speed-schedule lead pole (0.03 city -> 0.06 hwy) & responsive highway preview LPF
    for cfg in (DEFAULT_AVIATOR_PLANT_CONFIG, CANFD_BOF_PLANT_CONFIG, CANFD_SUV_PLANT_CONFIG, CAN_C2_PLANT_CONFIG):
      self.assertAlmostEqual(cfg.lead_pole_city_tau_s, 0.03, places=4)
      self.assertAlmostEqual(cfg.lead_pole_hwy_tau_s, 0.06, places=4)
      self.assertLessEqual(cfg.preview_lpf_hwy_tau_s, 0.065)

    # 20 Hz step input into 100 Hz Next-Gen conditioner stays calm (< 1.75x step height) while leading curves
    ng = AviatorNextGenLateral(dt=0.01, config=DEFAULT_AVIATOR_PLANT_CONFIG)
    zeros = [0.0] * 33
    for _ in range(20):
      ng.condition_command(0.0, 29.0, zeros, 0.44, bypass=False, lane_centering_enabled=True)
    peak = max(
      ng.condition_command(0.0002, 29.0, zeros, 0.44, bypass=False, lane_centering_enabled=True)
      for _ in range(5)
    )
    self.assertGreater(peak, 0.00020)
    self.assertLess(peak, 0.00035)

    # Smooth highway curve ramp must produce genuine POSITIVE phase lead (output ahead of input, never lagging!)
    ng_ramp = AviatorNextGenLateral(dt=0.01, config=DEFAULT_AVIATOR_PLANT_CONFIG)
    for step in range(80):
      t_s = step * 0.01
      k_in = 0.0010 * min(1.0, t_s / 0.80)
      yr = [min(0.0012, k_in + 0.0010 * (tt / 0.80)) * 29.5 for tt in MODEL_T_IDXS]
      out = ng_ramp.condition_command(k_in, 29.5, yr, 0.43, bypass=False, lane_centering_enabled=True)
      if step == 50:
        self.assertGreater(out, k_in + 0.00005, "Highway ramp must lead desired curvature, not lag behind it")

    # 2. CD6 highway sweeper mid-breakpoint tightens at 60+ mph while keeping straights & city unchanged
    fp = gen_empty_fingerprint()
    cp_av = CarInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp, [], True, False, False)
    cp_f150 = CarInterface.get_params(CAR.FORD_F_150_MK14, fp, [], True, False, False)

    def eval_gain(cp, v_ego, k):
      model = SimpleNamespace(
        meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0),
        orientationRate=SimpleNamespace(z=[k * v_ego] * 33),
        position=SimpleNamespace(x=[float(i) for i in range(33)]),
      )
      inputs = SimpleNamespace(
        model=model, lp=SimpleNamespace(steeringAngleOffsetDeg=0.0), lateral_delay=0.44,
        get_current_curvature=lambda _cs: k,
      )
      ctrl = StarPilotFordController(cp, inputs, SharedLateralState())
      ctrl.autotuner = None
      ctrl.update_angle_params(None)
      cc = structs.CarControl.new_message(enabled=True, latActive=True)
      cc.actuators.curvature = k
      cs = SimpleNamespace(
        out=structs.CarState.new_message(canValid=True, vEgo=v_ego, vEgoRaw=v_ego).as_reader(),
        eps_current_amps=6.0, lat_ctl_telemetry_seen=True, lat_ctl_ste_stat=2, lat_ctl_lim_stat=0, chassis_drive_mode=1,
      )
      ctrl.update_angle_strategy(cc.as_reader(), cs, cc.as_reader().actuators)
      return ctrl.curvature_factor

    # Decoded Ford CD6 Pure-Pursuit Lookahead Inverse M_eff(v, |kappa|) using exact C2 marginal-gain integral:
    # - Highway straight at 66 mph (<= 0.00038 rad/m): ~26.42 m -> 0.896x v_ego (0.97-0.99x small-signal M_plant)
    self.assertAlmostEqual(eval_gain(cp_av, 29.5, 0.00025), 26.4200 / 29.5, places=3)
    # - Highway gentle sweeper (0.00075 rad/m): C2 integral blends smoothly with zero product-rule cliff
    g_mid = eval_gain(cp_av, 29.5, 0.00075)
    self.assertGreater(g_mid, 26.4200 / 29.5)
    self.assertLess(g_mid, 32.2867 / 29.5)
    # - Highway curve at 66 mph (0.0015 rad/m): C2 integral approaches curve lookahead smoothly without overshoot
    g_hi = eval_gain(cp_av, 29.5, 0.0015)
    self.assertGreater(g_hi, g_mid)
    self.assertLess(g_hi, 32.2867 / 29.5)
    # - High-speed Autobahn continuity (> 32 m/s): linear constant-time lookahead (no endpoint dropoff!)
    self.assertAlmostEqual(eval_gain(cp_av, 38.0, 0.00020), 0.860, places=3)
    self.assertGreater(eval_gain(cp_av, 38.0, 0.00150), 0.960)
    self.assertLess(eval_gain(cp_av, 38.0, 0.00150), 1.085)
    # - City speed (12.0 m/s): calm ~18.2 m on-center -> crisp curve lookahead (smooth C2 integral)
    g_city_str = eval_gain(cp_av, 12.0, 0.00020)
    g_city_crv = eval_gain(cp_av, 12.0, 0.00250)
    self.assertAlmostEqual(g_city_str * 12.0, 18.20, delta=0.15)
    self.assertGreater(g_city_crv * 12.0, 19.50)
    self.assertLess(g_city_crv * 12.0, 21.10)
    self.assertLess(abs(g_city_crv - g_city_str), 0.25)
    # Non-CD6 Next-Gen highway C2 marginal-gain integral:
    # - BOF (F-150 0.95/0.95) stays flat at 0.95 across straight & highway curves
    # - Mach-E (0.92/1.10) & C2/CD4 (Escape MK4 1.00/1.15) stay calm on straights (<=0.0005),
    #   rise monotonically without any +k*dM/dk mid-curve cliff, and approach highC asymptotically!
    f150_g = eval_gain(cp_f150, 29.5, 0.0015)
    self.assertAlmostEqual(f150_g, 0.95, places=3)
    cp_me = CarInterface.get_params(CAR.FORD_MUSTANG_MACH_E_MK1, fp, [], True, False, False)
    self.assertAlmostEqual(eval_gain(cp_me, 29.5, 0.0004), 0.92, places=3)
    me_mid = eval_gain(cp_me, 29.5, 0.0014)
    me_hi = eval_gain(cp_me, 29.5, 0.0026)
    self.assertGreater(me_mid, 0.92)
    self.assertGreater(me_hi, me_mid)
    self.assertLess(me_hi, 1.10)
    cp_esc = CarInterface.get_params(CAR.FORD_ESCAPE_MK4, fp, [], True, False, False)
    self.assertAlmostEqual(eval_gain(cp_esc, 29.5, 0.0004), 1.00, places=3)
    esc_mid = eval_gain(cp_esc, 29.5, 0.0014)
    esc_hi = eval_gain(cp_esc, 29.5, 0.0026)
    self.assertGreater(esc_mid, 1.00)
    self.assertGreater(esc_hi, esc_mid)
    self.assertLess(esc_hi, 1.15)
    # City speed (<= 13.5 m/s) preserves smooth C2 city progression (1.00 -> monotonic -> asymptotic 1.30)
    self.assertAlmostEqual(eval_gain(cp_esc, 12.0, 0.0007), 1.00, places=3)
    esc_c_mid = eval_gain(cp_esc, 12.0, 0.0025)
    esc_c_hi = eval_gain(cp_esc, 12.0, 0.0060)
    self.assertGreater(esc_c_mid, 1.00)
    self.assertGreater(esc_c_hi, esc_c_mid)
    self.assertLess(esc_c_hi, 1.30)

  def test_lead_conditioner_exact_advance_opposing_torque_sign_and_autotuner_pinion_delay(self):
    from types import SimpleNamespace
    from opendbc.bluepilot_lateral.core.carcontroller_ext import SharedLateralState
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR
    from openpilot.starpilot.car.ford.starpilot_controller import StarPilotFordController

    # 1. Exact backward-Euler AviatorLeadConditioner ramp advance = (TAU_LEAD - TAU_POLE) = 0.08 s
    #    at BOTH 100 Hz (dt=0.01) and 20 Hz (dt=0.05) on an unsaturated ramp!
    slope = 0.0025  # rad/m/s -> TAU_LEAD * slope = 0.000275 < MAX_LEAD (0.0005)
    for dt in (0.01, 0.05):
      cond = AviatorLeadConditioner(dt=dt)
      out = 0.0
      target = 0.0
      for step in range(int(round(1.5 / dt))):
        target = slope * step * dt
        out = cond.update(target, speed=20.0, bypass=False)
      self.assertAlmostEqual(out - target, (AviatorLeadConditioner.TAU_LEAD - AviatorLeadConditioner.TAU_POLE) * slope,
                             delta=2e-6, msg=f"AviatorLeadConditioner ramp advance wrong at dt={dt}")

    # 2. opposing_tq sign check: internal path_angle is +right while CS.out.steeringTorque is +left (CCW).
    #    Opposing torque (steeringTorque > 0 when turning right, or < 0 when turning left) MUST throttle ROC,
    #    while helping torque MUST NOT throttle ROC!
    fp = gen_empty_fingerprint()
    cp_av = CarInterface.get_params(CAR.LINCOLN_AVIATOR_MK2, fp, [], True, False, False)

    def run_torque_step(delta_dir: float, steer_tq: float):
      v = 28.0
      model = SimpleNamespace(
        meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0),
        orientationRate=SimpleNamespace(z=[0.0] * 33),
        position=SimpleNamespace(x=[float(i) for i in range(33)]),
        laneLines=[], laneLineProbs=[],
      )
      inputs = SimpleNamespace(
        model=model, lp=SimpleNamespace(steeringAngleOffsetDeg=0.0), lateral_delay=0.43,
        bp_pinion_curvature_enabled=True,
        get_current_curvature=lambda _cs: 0.0,
      )
      shared = SharedLateralState()
      ctrl = StarPilotFordController(cp_av, inputs, shared)
      ctrl.use_nextgen_control = False
      ctrl.micro_trim = None
      ctrl.autotuner = None
      cc = structs.CarControl.new_message(enabled=True, latActive=True)
      cc.actuators.curvature = delta_dir * 0.0015
      cs = SimpleNamespace(
        out=structs.CarState.new_message(
          canValid=True, vEgo=v, vEgoRaw=v, steeringTorque=steer_tq, steeringPressed=False,
        ).as_reader(),
        eps_current_amps=5.0, lat_ctl_telemetry_seen=True, lat_ctl_ste_stat=2, lat_ctl_lim_stat=0, chassis_drive_mode=1,
      )
      res = ctrl.update_angle_strategy(cc.as_reader(), cs, cc.as_reader().actuators)
      return abs(res.path_angle)

    # Turning right (+1): opposing torque is +3.5 Nm (pulling left); helping torque is -3.5 Nm (pulling right)
    step_right_opp = run_torque_step(+1.0, +3.5)
    step_right_help = run_torque_step(+1.0, -3.5)
    self.assertLess(step_right_opp, step_right_help * 0.85, "Opposing left torque failed to throttle right turn ROC")
    # Turning left (-1): opposing torque is -3.5 Nm (pulling right); helping torque is +3.5 Nm (pulling left)
    step_left_opp = run_torque_step(-1.0, -3.5)
    step_left_help = run_torque_step(-1.0, +3.5)
    self.assertLess(step_left_opp, step_left_help * 0.85, "Opposing right torque failed to throttle left turn ROC")

    # 3. Autotuner transport dead-time L alignment (paired with RACK_LPF_TAU_S=0.18 s inside autotuner):
    #    pinion mode shifts valid lagd by -0.27 s (fallback 0.16 s); yaw mode shifts by -0.15 s (fallback 0.28 s).
    for pinion_en, raw_delay, expected_delay in (
      (True, 0.43, 0.16), (True, 0.0, 0.16), (False, 0.43, 0.28), (False, 0.0, 0.28),
    ):
      seen_delays = []
      model = SimpleNamespace(
        meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0),
        orientationRate=SimpleNamespace(z=[0.0] * 33),
        position=SimpleNamespace(x=[float(i) for i in range(33)]),
        laneLines=[], laneLineProbs=[],
      )
      inputs = SimpleNamespace(
        model=model, lp=SimpleNamespace(steeringAngleOffsetDeg=0.0), lateral_delay=raw_delay,
        bp_pinion_curvature_enabled=pinion_en,
        get_current_curvature=lambda _cs: 0.0,
      )
      ctrl = StarPilotFordController(cp_av, inputs, SharedLateralState())
      ctrl.autotuner = SimpleNamespace(observe=lambda **kw: seen_delays.append(kw["lateral_delay_s"]), enabled=False)
      cc = structs.CarControl.new_message(enabled=True, latActive=True)
      cs = SimpleNamespace(
        out=structs.CarState.new_message(canValid=True, vEgo=25.0, vEgoRaw=25.0).as_reader(),
        eps_current_amps=5.0, lat_ctl_telemetry_seen=True, lat_ctl_ste_stat=2, lat_ctl_lim_stat=0, chassis_drive_mode=1,
      )
      for _ in range(5):  # 5 * 10 ms = 50 ms decimation tick
        ctrl.update_angle_strategy(cc.as_reader(), cs, cc.as_reader().actuators)
      self.assertTrue(seen_delays)
      self.assertAlmostEqual(seen_delays[-1], expected_delay, places=3)

  def test_mache_legacy_stranded_auto_heal_and_city_dampening_isolation(self):
    import json
    from pathlib import Path
    import tempfile
    from types import SimpleNamespace
    from opendbc.bluepilot_lateral.core.carcontroller_ext import SharedLateralState
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR
    from openpilot.common.params import Params
    from openpilot.common.prefix import OpenpilotPrefix
    from openpilot.starpilot.car.ford.aviator_autotune import (
      KEY_HIGH_DAMPENING,
      KEY_HIGH_SPEED,
      KEY_LANE_CHANGE,
      KEY_LOW_SPEED,
      format_param,
    )
    from openpilot.starpilot.car.ford.bluepilot import AVIATOR_HISTORY_FILENAME, heal_legacy_stranded_autotune
    from openpilot.starpilot.car.ford.starpilot_controller import StarPilotFordController

    # 1. Exact Issue #5/#6 Mach-E state: dampening stranded at 0.52 by old auto bug + cross-contaminated
    #    1.35/1.19/1.35 curve/lane-change factors -> auto-heals cleanly back to 1.0 defaults on boot.
    with OpenpilotPrefix(), tempfile.TemporaryDirectory() as tmpdir:
      root = Path(tmpdir)
      params = Params()
      disk = {
        KEY_HIGH_DAMPENING: 0.52,
        KEY_HIGH_SPEED: 1.35,
        KEY_LOW_SPEED: 1.19,
        KEY_LANE_CHANGE: 1.35,
      }
      last_raw = {}
      hist_lines = []
      for k, v in disk.items():
        params.put(k, v, block=True)
        last_raw[k] = format_param(v)
        hist_lines.append(json.dumps({"ts": 100.0, "key": k, "old": 1.0, "new": v, "reason": "auto", "source": "auto"}))
      (root / AVIATOR_HISTORY_FILENAME).write_text("\n".join(hist_lines) + "\n", encoding="utf-8")

      parsed = dict(disk)
      healed = heal_legacy_stranded_autotune(
        params, parsed_factors=parsed, last_raw_factors=last_raw, authorized=lambda: True, storage_root=root,
      )
      self.assertEqual(set(healed.keys()), set(disk.keys()))
      for k in disk:
        self.assertEqual(parsed[k], 1.0)
        self.assertAlmostEqual(float(params.get(k)), 1.0, places=4)

      # Manual user edit (0.60, not matching auto history 0.52) MUST be strictly preserved!
      params.put(KEY_HIGH_DAMPENING, 0.60, block=True)
      parsed_man = {KEY_HIGH_DAMPENING: 0.60, KEY_LOW_SPEED: 1.19}
      last_raw_man = {KEY_HIGH_DAMPENING: format_param(0.60), KEY_LOW_SPEED: format_param(1.19)}
      healed_man = heal_legacy_stranded_autotune(
        params, parsed_factors=parsed_man, last_raw_factors=last_raw_man, authorized=lambda: True, storage_root=root,
      )
      self.assertEqual(healed_man, {})
      self.assertAlmostEqual(float(params.get(KEY_HIGH_DAMPENING)), 0.60, places=4)

    # 2. Non-CD6 Next-Gen (Mach-E): low highway dampening (0.52) must NOT drag down city/suburban speeds (16 m/s)
    #    while still applying cleanly at highway speed (29.5 m/s).
    cp_me = CarInterface.get_params(CAR.FORD_MUSTANG_MACH_E_MK1, gen_empty_fingerprint(), [], True, False, False)

    def eval_me(v_ego, k, damp):
      model = SimpleNamespace(
        meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0),
        orientationRate=SimpleNamespace(z=[k * v_ego] * 33),
        position=SimpleNamespace(x=[float(i) for i in range(33)]),
      )
      inputs = SimpleNamespace(
        model=model, lp=SimpleNamespace(steeringAngleOffsetDeg=0.0), lateral_delay=0.31,
        get_current_curvature=lambda _cs: k,
      )
      ctrl = StarPilotFordController(cp_me, inputs, SharedLateralState())
      ctrl.autotuner = None
      ctrl.update_angle_params(None)
      ctrl.user_dampening_factor = damp
      cc = structs.CarControl.new_message(enabled=True, latActive=True)
      cc.actuators.curvature = k
      cs = SimpleNamespace(
        out=structs.CarState.new_message(canValid=True, vEgo=v_ego, vEgoRaw=v_ego).as_reader(),
        eps_current_amps=0.0, lat_ctl_telemetry_seen=False, lat_ctl_ste_stat=0, lat_ctl_lim_stat=0, chassis_drive_mode=0,
      )
      ctrl.update_angle_strategy(cc.as_reader(), cs, cc.as_reader().actuators)
      return ctrl.curvature_factor

    self.assertAlmostEqual(eval_me(16.0, 0.0012, 0.52), eval_me(16.0, 0.0012, 1.00), places=4)
    self.assertAlmostEqual(eval_me(29.5, 0.0004, 0.52), 0.92 * 0.52, places=3)
    # And Mach-E StarPilotFordController instantiates a non-CD6 autotuner (is_cd6=False)
    ctrl_me_at = StarPilotFordController(cp_me, SimpleNamespace(), SharedLateralState())
    self.assertIsNotNone(ctrl_me_at.autotuner)
    self.assertFalse(ctrl_me_at.autotuner._is_cd6)

  def test_curved_lane_change_temporal_fopdt_ff_assists_entry_and_unwind(self):
    # During a highway curved lane change, modelV2's future horizon decays toward road curvature
    # (k_adv < k_now). ExactFopdtInverseFF must use temporal rack-pole lead (tau * df/dt) so FF
    # ASSISTS lane-change entry (+FF when ramping right) and ASSISTS counter-steer exit (-FF when
    # unwinding left), never fighting the maneuver with wrong-sign spatial preview.
    from openpilot.starpilot.car.ford.stratosphere_controller import ExactFopdtInverseFF, MODEL_CD6_100HZ
    ff = ExactFopdtInverseFF(dt=0.01, model=MODEL_CD6_100HZ)
    v_ego = 29.0
    # Decaying spatial horizon (k_now=+0.0030 -> k_far=+0.0010 road curve)
    yaw_decay = [v_ego * (0.0010 + 0.0020 * math.exp(-0.25 * i)) for i in range(33)]
    # Prime at steady curve +0.0010, then ramp right into lane change (+0.0010 -> +0.0032)
    for _ in range(20):
      ff.update(0.0010, v_ego, yaw_decay, 0.35, lane_change=True)
    for step in range(1, 35):
      k_ref = 0.0010 + 0.0022 * (step / 34.0)
      ff.update(k_ref, v_ego, yaw_decay, 0.35, lane_change=True, inward_ff_scale=1.0)
    self.assertGreater(ff.last_total_ff, 0.00005, "Entry FF must assist right lane change, not fight it")

    # Near EPS limit (inward_ff_scale=0.0):
    # 1) Unwinding back toward 0 (+0.0032 -> +0.0006) stays active to prevent lane-change overshoot.
    for step in range(1, 28):
      k_ref = 0.0032 - 0.0026 * (step / 27.0)
      ff.update(k_ref, v_ego, yaw_decay, 0.35, lane_change=True, inward_ff_scale=0.0)
    self.assertLess(ff.last_total_ff, -0.00005, "Unwinding FF must stay active to prevent lane-change overshoot")
    # 2) Pushing inward past 0 (-0.0006 -> -0.0020) is strictly zeroed when inward_ff_scale=0.0!
    for step in range(1, 20):
      k_ref = -0.0006 - 0.0014 * (step / 19.0)
      ff.update(k_ref, v_ego, yaw_decay, 0.35, lane_change=True, inward_ff_scale=0.0)
    self.assertAlmostEqual(ff.last_total_ff, 0.0, places=6)

  def test_smooth_ford_ice_creep_ramp_and_low_speed_fcw_brake_feathering(self):
    from opendbc.car.ford.carcontroller import apply_brake_rate_limit, apply_creep_compensation
    from opendbc.car.ford.values import CAR

    # 1. Stopping creep compensation ramps smoothly across 0.50 -> 0.20 m/s (no -0.40 m/s^2 step cliff at 0.30 m/s)
    c_hi = apply_creep_compensation(-0.20, 0.31, CAR.LINCOLN_AVIATOR_MK2, standstill=False, stopping=True)
    c_lo = apply_creep_compensation(-0.20, 0.29, CAR.LINCOLN_AVIATOR_MK2, standstill=False, stopping=True)
    self.assertLess(abs(c_hi - c_lo), 0.04, f"Discontinuous creep cliff across 0.30 m/s: {c_hi} vs {c_lo}")
    # Rolling queue pull-up (< 0.50 m/s, stopping=False) smoothly increases creep offset up to 0.45 at 0.0 m/s
    c_roll = apply_creep_compensation(-0.20, 0.25, CAR.LINCOLN_AVIATOR_MK2, standstill=False, stopping=False)
    self.assertAlmostEqual(c_roll, -0.20 - 0.325, places=3)

    # 2. Low-speed creeping FCW (< 2.0 m/s, mild accel > -1.8) stays smoothly rate-limited (-3.5 m/s^3),
    #    while real-speed FCW (>= 2.0 m/s) or urgent braking (<= -1.8 m/s^2) bypasses instantly!
    a_slow, _ = apply_brake_rate_limit(-0.80, -0.80, -0.10, 0.30, CAR.LINCOLN_AVIATOR_MK2,
                                       stopping=True, standstill=False, fcw=True)
    self.assertGreater(a_slow, -0.25)
    a_fast, _ = apply_brake_rate_limit(-0.80, -0.80, -0.10, 10.0, CAR.LINCOLN_AVIATOR_MK2,
                                       stopping=False, standstill=False, fcw=True)
    self.assertAlmostEqual(a_fast, -0.80, places=4)
    a_emerg, _ = apply_brake_rate_limit(-2.50, -2.50, -0.10, 0.50, CAR.LINCOLN_AVIATOR_MK2,
                                        stopping=True, standstill=False, fcw=True)
    self.assertAlmostEqual(a_emerg, -2.50, places=4)


if __name__ == "__main__":
  unittest.main()
