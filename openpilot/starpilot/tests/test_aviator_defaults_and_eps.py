import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from openpilot.common.params import Params
from openpilot.starpilot.aviator_defaults import (
  CD6_FORD_DEFAULTS,
  SHIPPED_LANE_CHANGE_POLICY,
  SHIPPED_SENTRY_PREFERENCES,
  UNIVERSAL_SCALAR_DEFAULTS,
  enroll_aviator_defaults,
  enroll_cd6_ford_defaults,
  enroll_cd6_ford_defaults_from_persistent_cp,
)
from openpilot.starpilot.lateral import lane_change_preferences as lc_prefs
from openpilot.starpilot.sentry_mode import preferences as sentry_prefs
from openpilot.starpilot.speed_limits import offset_document as slc_offsets


class AviatorDefaultsAndCrossPlatformEpsTest(unittest.TestCase):
  def test_universal_defaults_enroll_once_and_preserve_later_user_edits(self):
    with tempfile.TemporaryDirectory() as root_str:
      root = Path(root_str)
      params_dir = root / "params"
      storage_dir = root / "storage"
      params_dir.mkdir()
      params = Params(str(params_dir))

      self.assertTrue(enroll_aviator_defaults(params, storage_dir))
      for key, target, _ in UNIVERSAL_SCALAR_DEFAULTS:
        self.assertEqual(Path(params.get_param_path(key)).read_bytes(), target, key)

      # Standard personality and stock 100% LaneCenteringStrength (1.5) stay untouched across all brands
      self.assertFalse(Path(params.get_param_path("LongitudinalPersonality")).exists())
      self.assertFalse(Path(params.get_param_path("LaneCenteringStrength")).exists())
      # Car-specific / personal settings are never enrolled universally
      for excluded in (
        "FordPrefLateralControl", "FordPrefSteerAngleCurvature",
        "FordLowSpeedFactor_ang", "FordHighSpeedDampening_ang",
        "lane_change_factor_high_ang", "AlphaLongitudinalEnabled", "VASMPreferences",
      ):
        self.assertFalse(Path(params.get_param_path(excluded)).exists(), excluded)

      # JSON preferences decode cleanly to expected values
      lc_saved = lc_prefs.read_saved(params)
      self.assertTrue(lc_saved.valid)
      self.assertEqual(lc_saved.policy, SHIPPED_LANE_CHANGE_POLICY)

      sentry_saved = sentry_prefs.read_preferences(params)
      self.assertTrue(sentry_saved.valid)
      self.assertEqual(sentry_saved.preferences, SHIPPED_SENTRY_PREFERENCES)

      slc_doc = slc_offsets.decode(Path(params.get_param_path("SLCOffsetSchedule")).read_bytes())
      self.assertEqual(slc_doc.bounds_mps, slc_offsets.IMPERIAL_BOUNDS)
      self.assertAlmostEqual(slc_doc.offsets_mps[0], 5.0 * slc_offsets.MPH_TO_MPS, places=5)
      self.assertAlmostEqual(slc_doc.offsets_mps[1], 6.0 * slc_offsets.MPH_TO_MPS, places=5)

      # User turns settings back off -> second startup must NEVER overwrite them
      params.put_bool("LaneCentering", False, block=True)
      params.put_bool("LoudBlindspotAlert", False, block=True)
      params.put_bool("CurveSpeedController", False, block=True)
      params.put_bool("ShowCSCStatus", False, block=True)
      self.assertFalse(enroll_aviator_defaults(params, storage_dir))
      self.assertFalse(params.get_bool("LaneCentering"))
      self.assertFalse(params.get_bool("LoudBlindspotAlert"))
      self.assertFalse(params.get_bool("CurveSpeedController"))
      self.assertFalse(params.get_bool("ShowCSCStatus"))

      # Existing upgraded install (aviator-defaults-once already complete, no csc marker) enrolls CSC once
      csc_marker_dir = storage_dir / "aviator-csc-defaults-once"
      for marker_file in csc_marker_dir.glob("*.json"):
        marker_file.unlink()
      self.assertTrue(enroll_aviator_defaults(params, storage_dir))
      self.assertTrue(params.get_bool("CurveSpeedController"))
      self.assertTrue(params.get_bool("ShowCSCStatus"))
      # Existing user LaneCentering=False stays untouched because aviator-defaults-once was already complete!
      self.assertFalse(params.get_bool("LaneCentering"))
      # Turning CSC back Off after additive enrollment is preserved forever.
      params.put_bool("CurveSpeedController", False, block=True)
      self.assertFalse(enroll_aviator_defaults(params, storage_dir))
      self.assertFalse(params.get_bool("CurveSpeedController"))

      # Existing upgraded install (legacy StarPilot b"0" or missing ConvergeToSetSpeed & no v2 marker):
      # upgrades once to b"1", while preserving any subsequent user opt-out (b"0") forever.
      params.put_bool("ConvergeToSetSpeed", False, block=True)
      conv_marker_dir = storage_dir / "aviator-converge-v2-once"
      for marker_file in conv_marker_dir.glob("*.json"):
        marker_file.unlink()
      self.assertTrue(enroll_aviator_defaults(params, storage_dir))
      self.assertEqual(Path(params.get_param_path("ConvergeToSetSpeed")).read_bytes(), b"1")
      # Subsequent explicit user opt-out b"0" is preserved once v2 marker is complete.
      params.put_bool("ConvergeToSetSpeed", False, block=True)
      self.assertFalse(enroll_aviator_defaults(params, storage_dir))
      self.assertEqual(Path(params.get_param_path("ConvergeToSetSpeed")).read_bytes(), b"0")

      # Shipped LaneChangePolicy enables Always-On Lateral auto lane changes (auto_requires_cruise=False)
      # and upgrades prior shipped auto_requires_cruise=True installs once without clobbering custom policies.
      from openpilot.starpilot.state_migration import canonical_json
      self.assertFalse(SHIPPED_LANE_CHANGE_POLICY.auto_requires_cruise)
      prior_policy = lc_prefs.LaneChangePolicy(
        auto_lane_change=True,
        auto_requires_cruise=True,
        close_gap=True,
        duration_s=SHIPPED_LANE_CHANGE_POLICY.duration_s,
      )
      lc_path = Path(params.get_param_path(lc_prefs.KEY))
      lc_path.write_bytes(canonical_json(lc_prefs.to_value(prior_policy)))
      lc_marker_dir = storage_dir / "aviator-lc-aol-defaults-once"
      for marker_file in lc_marker_dir.glob("*.json"):
        marker_file.unlink()
      self.assertTrue(enroll_aviator_defaults(params, storage_dir))
      self.assertFalse(lc_prefs.read_saved(params).policy.auto_requires_cruise)
      # Subsequent user opt-in back to auto_requires_cruise=True stays preserved forever.
      lc_path.write_bytes(canonical_json(lc_prefs.to_value(prior_policy)))
      self.assertFalse(enroll_aviator_defaults(params, storage_dir))
      self.assertTrue(lc_prefs.read_saved(params).policy.auto_requires_cruise)
      # Custom user LaneChangePolicy is never overwritten even if migration marker hasn't run.
      custom_policy = lc_prefs.LaneChangePolicy(auto_lane_change=False, auto_delay_s=2.5)
      lc_path.write_bytes(canonical_json(lc_prefs.to_value(custom_policy)))
      for marker_file in lc_marker_dir.glob("*.json"):
        marker_file.unlink()
      self.assertFalse(enroll_aviator_defaults(params, storage_dir))
      self.assertEqual(lc_prefs.read_saved(params).policy, custom_policy)

  def test_universal_defaults_upgrade_stock_values_but_preserve_custom_and_metric(self):
    with tempfile.TemporaryDirectory() as root_str:
      root = Path(root_str)
      params_dir = root / "params"
      storage_dir = root / "storage"
      params_dir.mkdir()
      params = Params(str(params_dir))

      # Simulate existing StarPilot install with untouched stock LaneCentering=0, custom Strength=0.9, and Metric=1
      params.put_bool("LaneCentering", False, block=True)
      params.put("LaneCenteringStrength", 0.9, block=True)
      params.put_bool("IsMetric", True, block=True)

      self.assertTrue(enroll_aviator_defaults(params, storage_dir))
      self.assertTrue(params.get_bool("LaneCentering"))  # untouched stock b"0" upgraded
      self.assertAlmostEqual(params.get("LaneCenteringStrength"), 0.9, places=4)  # custom value preserved!

      slc_doc = slc_offsets.decode(Path(params.get_param_path("SLCOffsetSchedule")).read_bytes())
      self.assertEqual(slc_doc.bounds_mps, slc_offsets.METRIC_BOUNDS)
      self.assertAlmostEqual(slc_doc.offsets_mps[0], 8.0 * slc_offsets.KPH_TO_MPS, places=5)
      self.assertAlmostEqual(slc_doc.offsets_mps[1], 10.0 * slc_offsets.KPH_TO_MPS, places=5)

  def test_cd6_ford_defaults_enroll_only_on_aviator_and_explorer(self):
    with tempfile.TemporaryDirectory() as root_str:
      root = Path(root_str)
      params_dir = root / "params"
      storage_dir = root / "storage"
      params_dir.mkdir()
      params = Params(str(params_dir))

      # Non-CD6 vehicles must not enroll Ford CD6 settings or write CD6 marker
      for other_fp in ("FORD_F_150_MK14", "FORD_MUSTANG_MACH_E_MK1", "CHEVROLET_SILVERADO"):
        self.assertFalse(enroll_cd6_ford_defaults(params, SimpleNamespace(carFingerprint=other_fp), storage_dir))
        self.assertFalse(Path(params.get_param_path("FordPrefLateralControl")).exists())
        self.assertFalse(Path(params.get_param_path("FordPrefSteerAngleCurvature")).exists())

      # Lincoln Aviator / Ford Explorer CD6 enrolls StarPilot Controller (3) + Pinion Curvature (1) once
      self.assertTrue(enroll_cd6_ford_defaults(params, SimpleNamespace(carFingerprint="LINCOLN_AVIATOR_MK2"), storage_dir))
      for key, target, _ in CD6_FORD_DEFAULTS:
        self.assertEqual(Path(params.get_param_path(key)).read_bytes(), target, key)
      # Personal Aviator feel factors remain untouched
      self.assertFalse(Path(params.get_param_path("FordLowSpeedFactor_ang")).exists())
      self.assertFalse(Path(params.get_param_path("FordHighSpeedDampening_ang")).exists())

      # User opts back out of pinion yaw sensor -> never clobbered on future drives
      params.put_bool("FordPrefSteerAngleCurvature", False, block=True)
      self.assertFalse(enroll_cd6_ford_defaults(params, SimpleNamespace(carFingerprint="LINCOLN_AVIATOR_MK2"), storage_dir))
      self.assertFalse(params.get_bool("FordPrefSteerAngleCurvature"))

    # Also verify CarParamsPersistent offroad cache path enrolls CD6 cleanly
    with tempfile.TemporaryDirectory() as root_str:
      from opendbc.car import structs
      from openpilot.starpilot.schema_cache import put_cache

      root = Path(root_str)
      params_dir = root / "params"
      storage_dir = root / "storage"
      params_dir.mkdir()
      params = Params(str(params_dir))
      cp = structs.CarParams.new_message(carFingerprint="FORD_EXPLORER_MK6")
      put_cache(params, "CarParamsPersistent", cp, block=True)
      self.assertTrue(enroll_cd6_ford_defaults_from_persistent_cp(params, storage_dir))
      self.assertEqual(params.get("FordPrefLateralControl"), 3)
      self.assertTrue(params.get_bool("FordPrefSteerAngleCurvature"))

  def test_cycle13_autotune_reset_once_clears_auto_learned_and_preserves_manual(self):
    import json
    from openpilot.starpilot.aviator_defaults import AUTOTUNE_HISTORY_FILENAME, AVIATOR_REVIEW_CACHE_FILENAME

    # 1. Existing AviatorPilot Ford install upgrading to Cycle-13:
    #    auto-learned Ford feel sliders, LaneCenteringStrength, LiveDelay, and review cache all reset once,
    #    while an explicit source=="manual" Galaxy slider edit is strictly preserved!
    with tempfile.TemporaryDirectory() as root_str:
      root = Path(root_str)
      params_dir = root / "params"
      storage_dir = root / "storage"
      params_dir.mkdir()
      params = Params(str(params_dir))

      # Simulate prior pre-Cycle-13 enrollment (all prior markers done, no c13 marker yet)
      self.assertTrue(enroll_aviator_defaults(params, storage_dir))
      c13_dir = storage_dir / "aviator-c13-autotune-reset-once"
      for mf in c13_dir.glob("*.json"):
        mf.unlink()

      # Write auto-learned params + 1 explicit manual edit + stale LiveDelay + review cache
      params.put("FordLowSpeedFactor_ang", 1.07, block=True)
      params.put("FordHighSpeedFactor_ang", 1.01, block=True)
      params.put("FordHighSpeedDampening_ang", 0.99, block=True)
      params.put("lane_change_factor_high_ang", 1.15, block=True)  # manual edit below!
      params.put("LaneCenteringStrength", 1.515, block=True)
      live_delay = Path(params.get_param_path("LiveDelay"))
      live_delay.write_bytes(b"stale-live-delay")
      review_cache = storage_dir / AVIATOR_REVIEW_CACHE_FILENAME
      review_cache.write_text("{}", encoding="utf-8")
      hist = storage_dir / AUTOTUNE_HISTORY_FILENAME
      hist.write_text("\n".join([
        json.dumps({"ts": 100.0, "key": "FordLowSpeedFactor_ang", "old": 1.0, "new": 1.07, "source": "auto"}),
        json.dumps({"ts": 101.0, "key": "FordHighSpeedFactor_ang", "old": 1.0, "new": 1.01, "source": "auto"}),
        json.dumps({"ts": 102.0, "key": "FordHighSpeedDampening_ang", "old": 1.0, "new": 0.99, "source": "auto"}),
        json.dumps({"ts": 103.0, "key": "lane_change_factor_high_ang", "old": 1.0, "new": 1.15, "source": "manual"}),
        json.dumps({"ts": 104.0, "key": "LaneCenteringStrength", "old": 1.5, "new": 1.515, "source": "auto"}),
      ]) + "\n", encoding="utf-8")

      self.assertTrue(enroll_aviator_defaults(params, storage_dir))
      self.assertAlmostEqual(params.get("FordLowSpeedFactor_ang"), 1.0, places=4)
      self.assertAlmostEqual(params.get("FordHighSpeedFactor_ang"), 1.0, places=4)
      self.assertAlmostEqual(params.get("FordHighSpeedDampening_ang"), 1.0, places=4)
      self.assertAlmostEqual(params.get("LaneCenteringStrength"), 1.5, places=4)
      # Manual Galaxy edit stays strictly preserved!
      self.assertAlmostEqual(params.get("lane_change_factor_high_ang"), 1.15, places=4)
      self.assertFalse(live_delay.exists())
      self.assertFalse(review_cache.exists())
      # Reset activity logged in history
      lines = [json.loads(l) for l in hist.read_text(encoding="utf-8").splitlines() if l.strip()]
      reset_keys = {r["key"] for r in lines if r.get("reason") == "cycle13_autotune_reset"}
      self.assertEqual(reset_keys, {
        "FordLowSpeedFactor_ang", "FordHighSpeedFactor_ang",
        "FordHighSpeedDampening_ang", "LaneCenteringStrength",
      })

      # Subsequent learning after Cycle-13 boot MUST NEVER be wiped on next reboot!
      params.put("FordLowSpeedFactor_ang", 1.03, block=True)
      live_delay.write_bytes(b"fresh-c13-delay")
      self.assertFalse(enroll_aviator_defaults(params, storage_dir))
      self.assertAlmostEqual(params.get("FordLowSpeedFactor_ang"), 1.03, places=4)
      self.assertTrue(live_delay.exists())

    # 2. Existing non-Ford AviatorPilot install (no JSONL history, UniversalLaneStrengthAutoTuner drifted to 1.65):
    #    resets cleanly to 1.5 while leaving out-of-envelope custom values (e.g. 0.9) alone.
    with tempfile.TemporaryDirectory() as root_str:
      root = Path(root_str)
      params_dir = root / "params"
      storage_dir = root / "storage"
      params_dir.mkdir()
      params = Params(str(params_dir))
      self.assertTrue(enroll_aviator_defaults(params, storage_dir))
      for mf in (storage_dir / "aviator-c13-autotune-reset-once").glob("*.json"):
        mf.unlink()
      params.put("LaneCenteringStrength", 1.65, block=True)
      self.assertTrue(enroll_aviator_defaults(params, storage_dir))
      self.assertAlmostEqual(params.get("LaneCenteringStrength"), 1.5, places=4)

  def test_gm_t1xx_eps_slew_limit_tmp_limit_recovery_and_strict_vehicle_gating(self):
    from opendbc.car import structs
    from opendbc.car.gm.carcontroller import CarController, gm_eps_slew_limit
    from opendbc.car.gm.interface import CarInterface
    from opendbc.car.gm.values import CAR, DBC, GM_NEXTEER_T1XX_CARS

    # 0. Strict verified T1XX platform allowlist only
    self.assertEqual(GM_NEXTEER_T1XX_CARS, frozenset({CAR.CHEVROLET_SILVERADO, CAR.CHEVROLET_SILVERADO_CC}))

    # 1. Nexteer GM CF010A GmTqArbn.c RampVal speed-dependent slew ceiling
    self.assertGreaterEqual(gm_eps_slew_limit(25.0, 3), 15)  # 90 kph -> 24 counts/step (> STEER_DELTA_DOWN=15)
    self.assertEqual(gm_eps_slew_limit(50.0, 3), 9)          # 180 kph -> 3.0 Nm/s -> 9 counts/step
    self.assertLess(gm_eps_slew_limit(45.0, 3), 15)          # 162 kph -> tighter than STEER_DELTA_DOWN=15

    # 2. Verified T1XX models get 0.2s steerActuatorDelay; unverified K2XX/D2XX/E2XX stay untouched at upstream 0.1s
    fp = {b: {} for b in range(7)}
    for verified_t1xx in (CAR.CHEVROLET_SILVERADO, CAR.CHEVROLET_SILVERADO_CC):
      cp = CarInterface.get_params(verified_t1xx, fp, [], False, False, False)
      self.assertAlmostEqual(cp.steerActuatorDelay, 0.2, places=4, msg=str(verified_t1xx))
    for unverified_gm in (CAR.CHEVROLET_EQUINOX, CAR.CHEVROLET_EQUINOX_CC, CAR.CADILLAC_ESCALADE, CAR.BUICK_LACROSSE):
      cp = CarInterface.get_params(unverified_gm, fp, [], False, False, False)
      self.assertAlmostEqual(cp.steerActuatorDelay, 0.1, places=4, msg=str(unverified_gm))

    # 3. Verified T1XX: LKASTTMPLIMD (lkas_status==2) clears at active STEER_STEP (30ms)
    cp_silv = CarInterface.get_params(CAR.CHEVROLET_SILVERADO, fp, [], False, False, False)
    cc_ctrl = CarController(DBC[CAR.CHEVROLET_SILVERADO], cp_silv)
    cc_ctrl.frame = 3
    cc_ctrl.last_steer_frame = 0

    CC = structs.CarControl.new_message()
    CC.enabled = False
    CC.latActive = False
    cs_out = structs.CarState.new_message()
    cs_out.vEgo = 25.0
    cs_out.canValid = True
    CS = SimpleNamespace(
      out=cs_out.as_reader(),
      lkas_status=2,
      steering_authority=SimpleNamespace(latched=False, command=lambda *a: None),
      loopback_lka_steering_cmd_ts_nanos=1_000_000_000,
      loopback_lka_steering_cmd_updated=True,
      pt_lka_steering_cmd_counter=0,
      cam_lka_steering_cmd_counter=0,
      bolt_steering_pending=None,
      pscm_status={},
    )
    _, sends_tmp = cc_ctrl.update(CC.as_reader(), CS, 1_030_000_000)
    self.assertTrue(any(addr == 0x180 for addr, _, _ in sends_tmp), "Expected 30ms clearing frame on verified T1XX")

    # Unverified GM (Equinox D2XX): must NOT use T1XX 30ms clearing cadence or T1XX slew cap
    cp_eq = CarInterface.get_params(CAR.CHEVROLET_EQUINOX, fp, [], False, False, False)
    cc_eq = CarController(DBC[CAR.CHEVROLET_EQUINOX], cp_eq)
    cc_eq.frame = 3
    cc_eq.last_steer_frame = 0
    CS_eq = SimpleNamespace(
      out=cs_out.as_reader(),
      lkas_status=2,
      steering_authority=SimpleNamespace(latched=False, command=lambda *a: None),
      loopback_lka_steering_cmd_ts_nanos=1_000_000_000,
      loopback_lka_steering_cmd_updated=True,
      pt_lka_steering_cmd_counter=0,
      cam_lka_steering_cmd_counter=3,
      bolt_steering_pending=None,
      pscm_status={},
    )
    _, sends_eq = cc_eq.update(CC.as_reader(), CS_eq, 1_030_000_000)
    self.assertFalse(any(addr == 0x180 for addr, _, _ in sends_eq), "Unverified GM must keep 100ms inactive cadence")

    # Normal inactive on T1XX (lkas_status==0) keeps 100ms INACTIVE_STEER_STEP cadence
    cc_ctrl2 = CarController(DBC[CAR.CHEVROLET_SILVERADO], cp_silv)
    cc_ctrl2.frame = 3
    cc_ctrl2.last_steer_frame = 0
    CS.lkas_status = 0
    CS.cam_lka_steering_cmd_counter = 3  # in sync with counter=0
    _, sends_idle = cc_ctrl2.update(CC.as_reader(), CS, 1_030_000_000)
    self.assertFalse(any(addr == 0x180 for addr, _, _ in sends_idle))

  def test_ford_nexteer_t3t6_cd6_eps_guards_strictly_gated_to_verified_platforms(self):
    from opendbc.car import structs
    from opendbc.car.ford.interface import CarInterface
    from opendbc.car.ford.values import CAR, FORD_NEXTEER_T3T6_CD6_CARS
    from openpilot.starpilot.car.ford.starpilot_controller import StarPilotFordController

    # Exact forensically verified Nexteer T3T6/CD6 platform set
    self.assertEqual(FORD_NEXTEER_T3T6_CD6_CARS, frozenset({
      CAR.LINCOLN_AVIATOR_MK2,
      CAR.FORD_EXPLORER_MK6,
      CAR.FORD_F_150_MK14,
      CAR.FORD_F_150_LIGHTNING_MK1,
      CAR.FORD_EXPEDITION_MK4,
      CAR.LINCOLN_NAVIGATOR_MK4,
      CAR.FORD_RANGER_MK2,
    }))

    fp = {b: {} for b in range(7)}

    def make_ctrl(model_car):
      cp = CarInterface.get_params(model_car, fp, [], False, False, False)
      inputs = SimpleNamespace(
        model=SimpleNamespace(
          meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0),
          orientationRate=SimpleNamespace(z=[0.0] * 33),
          position=SimpleNamespace(x=[float(i) for i in range(33)]),
        ),
        lp=SimpleNamespace(steeringAngleOffsetDeg=0.0),
        lateral_delay=0.2,
        get_current_curvature=lambda _cs: 0.0,
      )
      shared = SimpleNamespace(
        path_angle_last=0.0,
        precision_type=1,
        bp_curvature_deviation_limited=False,
        human_turn_detector=SimpleNamespace(update=lambda *a, **k: False, reset=lambda: None),
      )
      return StarPilotFordController(cp, inputs, shared)

    CC = structs.CarControl.new_message()
    CC.enabled = True
    CC.latActive = True
    CC.actuators.curvature = 0.015
    cc_r = CC.as_reader()

    cs_stressed = structs.CarState.new_message()
    cs_stressed.canValid = True
    cs_stressed.vEgo = 28.0
    cs_stressed.vEgoRaw = 28.0
    cs_stressed.steeringTorque = 3.0  # Opposing right turn (+left CCW torque opposes +right curvature)
    CS_stressed = SimpleNamespace(
      out=cs_stressed.as_reader(),
      eps_current_amps=55.0,
      lat_ctl_telemetry_seen=True,
      lat_ctl_ste_stat=3,
      lat_ctl_lim_stat=0,
      chassis_drive_mode=0,
    )

    cs_plain = structs.CarState.new_message()
    cs_plain.canValid = True
    cs_plain.vEgo = 28.0
    cs_plain.vEgoRaw = 28.0
    cs_plain.steeringTorque = 0.0
    CS_plain = SimpleNamespace(
      out=cs_plain.as_reader(),
      eps_current_amps=10.0,
      lat_ctl_telemetry_seen=False,
      lat_ctl_ste_stat=0,
      lat_ctl_lim_stat=0,
      chassis_drive_mode=0,
    )

    # Verified non-CD6 T3T6 Fords (F-150, Ranger, Expedition, Lightning) MUST apply Nexteer guards
    for verified_car in (CAR.FORD_F_150_MK14, CAR.FORD_F_150_LIGHTNING_MK1, CAR.FORD_EXPEDITION_MK4, CAR.FORD_RANGER_MK2):
      c1 = make_ctrl(verified_car)
      c2 = make_ctrl(verified_car)
      self.assertFalse(c1._is_aviator)
      self.assertTrue(c1._is_nexteer_eps, str(verified_car))
      res_guarded = c1.update_angle_strategy(cc_r, CS_stressed, cc_r.actuators)
      res_plain = c2.update_angle_strategy(cc_r, CS_plain, cc_r.actuators)
      self.assertGreater(abs(res_plain.path_angle), 0.0)
      self.assertLess(abs(res_guarded.path_angle), abs(res_plain.path_angle), str(verified_car))

    # Unverified C2/GE1 Fords (Escape, Bronco Sport, Mach-E) MUST NOT apply Nexteer T3T6/CD6 guards
    for unverified_car in (CAR.FORD_ESCAPE_MK4, CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_MUSTANG_MACH_E_MK1):
      c1 = make_ctrl(unverified_car)
      c2 = make_ctrl(unverified_car)
      self.assertFalse(c1._is_aviator)
      self.assertFalse(c1._is_nexteer_eps, str(unverified_car))
      res_stressed = c1.update_angle_strategy(cc_r, CS_stressed, cc_r.actuators)
      res_plain = c2.update_angle_strategy(cc_r, CS_plain, cc_r.actuators)
      self.assertAlmostEqual(res_stressed.path_angle, res_plain.path_angle, places=9, msg=str(unverified_car))

  def test_verified_ford_t3t6_and_gm_t1xx_controller_upgrades(self):
    from opendbc.car import structs
    from opendbc.car.ford.carcontroller import CarController as FordCarController, apply_creep_compensation
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR as FORD_CAR, DBC as FORD_DBC, FORD_NEXTEER_T3T6_CD6_CARS
    from opendbc.car.gm.interface import CarInterface as GMInterface
    from opendbc.car.gm.values import CAR as GM_CAR, GM_NEXTEER_T1XX_CARS
    from openpilot.starpilot.car.ford.controller_selection import FordController, default_controller
    from openpilot.starpilot.car.ford.starpilot_controller import StarPilotFordController
    from openpilot.starpilot.lateral.lane_clearance import interface_dimensions

    # 1. All angle-steering Ford & Lincoln platforms default to Stratosphere Controller (FordController.STARPILOT)
    for car_fp in FORD_NEXTEER_T3T6_CD6_CARS:
      self.assertEqual(default_controller(SimpleNamespace(brand="ford", carFingerprint=car_fp)), FordController.STARPILOT, str(car_fp))
    for c2_fp in (FORD_CAR.FORD_ESCAPE_MK4, FORD_CAR.FORD_BRONCO_SPORT_MK1, FORD_CAR.FORD_FOCUS_MK4, FORD_CAR.FORD_MAVERICK_MK1):
      self.assertEqual(default_controller(SimpleNamespace(brand="ford", carFingerprint=c2_fp)), FordController.STARPILOT, str(c2_fp))

    # 2. Official OEM exterior body dimensions valid for ALL 16 Ford/Lincoln platforms & verified GM T1XX
    for car_fp in FORD_CAR:
      body = interface_dimensions(FordInterface, SimpleNamespace(carFingerprint=car_fp))
      self.assertIsNotNone(body, str(car_fp))
      self.assertTrue(body.valid, str(car_fp))
      self.assertGreaterEqual(body.width, 1.8)

    for gm_fp in GM_NEXTEER_T1XX_CARS:
      body = interface_dimensions(GMInterface, SimpleNamespace(carFingerprint=gm_fp))
      self.assertIsNotNone(body, str(gm_fp))
      self.assertTrue(body.valid, str(gm_fp))
      self.assertAlmostEqual(body.width, 2.063, places=3)
    self.assertIsNone(interface_dimensions(GMInterface, SimpleNamespace(carFingerprint=GM_CAR.CHEVROLET_EQUINOX)))

    # 3. Dynamic LatCtlRampType_D_Rq (Medium=1 straight highway, Fast=2 curve, Immediate=3 recovery) on verified T3T6
    fp = {b: {} for b in range(7)}

    def make_ford_ctrl(car_fp):
      cp = FordInterface.get_params(car_fp, fp, [], False, False, False)
      inputs = SimpleNamespace(
        model=SimpleNamespace(
          meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0),
          orientationRate=SimpleNamespace(z=[0.0] * 33),
          position=SimpleNamespace(x=[float(i) for i in range(33)]),
        ),
        lp=SimpleNamespace(steeringAngleOffsetDeg=0.0),
        lateral_delay=0.2,
        get_current_curvature=lambda _cs: 0.0,
      )
      shared = SimpleNamespace(
        path_angle_last=0.0,
        precision_type=1,
        bp_curvature_deviation_limited=False,
        human_turn_detector=SimpleNamespace(update=lambda *a, **k: False, reset=lambda: None),
      )
      return StarPilotFordController(cp, inputs, shared)

    cs_hwy_out = structs.CarState.new_message(canValid=True, vEgo=26.0, vEgoRaw=26.0, steeringTorque=0.0)
    CS_hwy = SimpleNamespace(out=cs_hwy_out.as_reader(), eps_current_amps=5.0, lat_ctl_telemetry_seen=False,
                             lat_ctl_ste_stat=0, lat_ctl_lim_stat=0, chassis_drive_mode=0)
    cc_straight = structs.CarControl.new_message(enabled=True, latActive=True)
    cc_straight.actuators.curvature = 0.0
    cc_curve = structs.CarControl.new_message(enabled=True, latActive=True)
    cc_curve.actuators.curvature = 0.005

    # 3. LatCtlRampType_D_Rq stays Fast (2) across normal straight/curve driving (no 0.0006 chatter),
    #    uses Medium (1) in CD6 Slippery/Deep Conditions, and Immediate (3) on T3T6 recovery blips.
    c_f150 = make_ford_ctrl(FORD_CAR.FORD_F_150_MK14)
    self.assertEqual(c_f150.update_angle_strategy(cc_straight.as_reader(), CS_hwy, cc_straight.as_reader().actuators).ramp_type, 2)
    self.assertEqual(c_f150.update_angle_strategy(cc_curve.as_reader(), CS_hwy, cc_curve.as_reader().actuators).ramp_type, 2)
    c_f150.recovery_ramp_frames_left = 3
    self.assertEqual(c_f150.update_angle_strategy(cc_straight.as_reader(), CS_hwy, cc_straight.as_reader().actuators).ramp_type, 3)

    c_av = make_ford_ctrl(FORD_CAR.LINCOLN_AVIATOR_MK2)
    CS_slip = SimpleNamespace(out=cs_hwy_out.as_reader(), eps_current_amps=5.0, lat_ctl_telemetry_seen=False,
                              lat_ctl_ste_stat=0, lat_ctl_lim_stat=0, chassis_drive_mode=7)
    self.assertEqual(c_av.update_angle_strategy(cc_straight.as_reader(), CS_hwy, cc_straight.as_reader().actuators).ramp_type, 2)
    self.assertEqual(c_av.update_angle_strategy(cc_straight.as_reader(), CS_slip, cc_straight.as_reader().actuators).ramp_type, 1)

    c_esc = make_ford_ctrl(FORD_CAR.FORD_ESCAPE_MK4)
    self.assertEqual(c_esc.update_angle_strategy(cc_straight.as_reader(), CS_hwy, cc_straight.as_reader().actuators).ramp_type, 2)
    c_esc.recovery_ramp_frames_left = 3
    self.assertEqual(c_esc.update_angle_strategy(cc_straight.as_reader(), CS_hwy, cc_straight.as_reader().actuators).ramp_type, 2)

    # 4. F-150 Lightning (EV) skips ICE rolling creep subtraction, keeps standstill hold
    self.assertAlmostEqual(apply_creep_compensation(-0.2, 1.5, FORD_CAR.FORD_F_150_LIGHTNING_MK1, standstill=False, stopping=False), -0.2, places=4)
    self.assertAlmostEqual(apply_creep_compensation(-0.2, 0.0, FORD_CAR.FORD_F_150_LIGHTNING_MK1, standstill=True, stopping=True), -0.8, places=4)
    self.assertLess(apply_creep_compensation(-0.2, 1.5, FORD_CAR.FORD_F_150_MK14, standstill=False, stopping=False), -0.2)

    # 5. Highway smoother & BluePilot 7.1 split brake hysteresis run on F-150 & Mach-E
    cp_f150 = FordInterface.get_params(FORD_CAR.FORD_F_150_MK14, fp, [], True, False, False)
    cc_f150 = FordCarController(FORD_DBC[FORD_CAR.FORD_F_150_MK14], cp_f150)
    cc_f150.bluepilot_inputs = SimpleNamespace(update=lambda: None, radar_valid=True, lead_one=(50.0, 0.0, 28.0))
    cc_f150.bp.update = lambda *a, **k: False
    cc_msg = structs.CarControl.new_message(enabled=True, longActive=True, latActive=False)
    cc_msg.actuators.accel = 0.6
    cs_msg = structs.CarState.new_message(vEgo=28.0, vEgoRaw=28.0, canValid=True)
    from collections import defaultdict
    CS_f150 = SimpleNamespace(
      out=cs_msg.as_reader(),
      buttons_stock_values=defaultdict(int),
      acc_tja_status_stock_values=defaultdict(int),
      lkas_status_stock_values=defaultdict(int),
    )
    cc_f150.frame = 0
    cc_f150.update(cc_msg.as_reader(), CS_f150, 0)
    self.assertTrue(cc_f150.bp_speed_allow)
    self.assertAlmostEqual(cc_f150.gas, 0.2, places=3)  # smoothed steady-speed highway cap behind matching-speed lead
    # Mild negative accel (-0.12) coasts cleanly on CAN-FD F-150 (-0.14 precharge / -0.18 brake / -0.06 release)
    cc_f150.bluepilot_inputs.lead_one = None
    cc_msg2 = structs.CarControl.new_message(enabled=True, longActive=True, latActive=False, orientationNED=[0., 0., 0.])
    cc_msg2.actuators.accel = -0.12
    cc_msg2.actuators.longControlState = 'pid'
    cc_f150.frame = 2
    cc_f150.update(cc_msg2.as_reader(), CS_f150, 20_000_000)
    self.assertFalse(cc_f150.precharge_request)
    self.assertFalse(cc_f150.brake_request)
    # Stronger decel (-0.22) engages both precharge and hydraulic brake cleanly
    cc_f150.accel = -0.20
    cc_msg3 = structs.CarControl.new_message(enabled=True, longActive=True, latActive=False, orientationNED=[0., 0., 0.])
    cc_msg3.actuators.accel = -0.22
    cc_msg3.actuators.longControlState = 'pid'
    cc_f150.frame = 4
    cc_f150.update(cc_msg3.as_reader(), CS_f150, 40_000_000)
    self.assertTrue(cc_f150.precharge_request)
    self.assertTrue(cc_f150.brake_request)

  def test_universal_ford_angle_live_autotune_and_ui_learning_toggle(self):
    from unittest.mock import patch
    from opendbc.can import CANPacker
    from opendbc.car import Bus, gen_empty_fingerprint, structs
    from opendbc.car.ford.fordcan import CanBus
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR as FORD_CAR, DBC as FORD_DBC, FORD_ANGLE_CARS
    from opendbc.bluepilot_lateral.core.carcontroller_ext import InputTracker, SharedLateralState
    from opendbc.bluepilot_lateral.host_types import LateralInputs
    from opendbc.bluepilot_lateral.hosts.starpilot.lateral import FrameInputs
    from opendbc.bluepilot_lateral.hosts.starpilot.safety_param import bp_safety_param, init_ford_safety_param_starpilot
    from openpilot.starpilot.car.ford.aviator_autotune import KEY_LOW_SPEED
    from openpilot.starpilot.car.ford.bluepilot import BluePilotInputs, FordBluePilotController, is_ford_angle_car
    from openpilot.starpilot.car.ford.controller_selection import FordController
    from openpilot.starpilot.car.ford.starpilot_controller import StarPilotFordController
    from openpilot.starpilot.ui.controller_feature import ControllerFeature

    def make_frame_inputs(v_ego: float, curvature: float) -> FrameInputs:
      xs = [float(i) for i in range(33)]
      li = LateralInputs(
        valid=True,
        pathYawRate=[curvature * v_ego] * 33,
        pathX=xs,
        pathY=[0.0] * 33,
        laneLineLeftX=xs,
        laneLineLeftY=[-1.8] * 33,
        laneLineRightX=xs,
        laneLineRightY=[1.8] * 33,
        laneLineProbs=[0.0, 0.9, 0.9, 0.0],
        laneLineStds=[0.1, 0.1, 0.1, 0.1],
        steerRatio=16.7,
        stiffnessFactor=1.0,
        roll=0.0,
        angleOffsetDeg=0.0,
        lateralDelay=0.25,
      )
      return FrameInputs(
        lateralInputs=li,
        params=[
          FrameInputs.Param("disable_BP_lat_UI", b"0"),
          FrameInputs.Param("FordPrefLateralControl", b"1"),
        ],
      )

    # 1. FORD_ANGLE_CARS includes all 15 angle/curvature Fords and strictly excludes Transit MK5 (LKA_STEERING)
    self.assertEqual(len(FORD_ANGLE_CARS), 15)
    self.assertNotIn(FORD_CAR.FORD_TRANSIT_MK5, FORD_ANGLE_CARS)
    for model in (FORD_CAR.FORD_F_150_MK14, FORD_CAR.FORD_ESCAPE_MK4, FORD_CAR.FORD_MUSTANG_MACH_E_MK1,
                  FORD_CAR.LINCOLN_AVIATOR_MK2, FORD_CAR.LINCOLN_NAVIGATOR_MK4):
      self.assertIn(model, FORD_ANGLE_CARS)

    fp = gen_empty_fingerprint()
    startup_on = {"disable_BP_lat_UI": "0", "FordPrefSteerAngleCurvature": "0"}

    # 2. StarPilot Controller live auto-tuning adapts on non-CD6 Ford (Mach-E) and ignores non-Nexteer 0x082 current
    cp_me = FordInterface.get_params(FORD_CAR.FORD_MUSTANG_MACH_E_MK1, fp, [], False, False, False)
    init_ford_safety_param_starpilot(cp_me, startup_on)
    inputs_me = InputTracker(cp_me, bp_safety_param(cp_me))
    inputs_me.update(make_frame_inputs(14.0, 0.004).lateralInputs)
    ctrl_me = StarPilotFordController(cp_me, inputs_me, SharedLateralState())
    ctrl_me.update_angle_params(None)
    self.assertIsNotNone(ctrl_me.autotuner)
    self.assertFalse(ctrl_me._is_nexteer_eps)
    cc_me = structs.CarControl.new_message(enabled=True, latActive=True)
    cc_me.actuators.curvature = 0.004
    cs_me_out = structs.CarState.new_message(canValid=True, vEgo=14.0, vEgoRaw=14.0, yawRate=-0.0032 * 14.0)
    CS_me = SimpleNamespace(
      out=cs_me_out.as_reader(),
      lat_ctl_lim_stat=0,
      eps_current_amps=55.0,  # Must NOT block learning on non-Nexteer GE1 Mach-E!
      chassis_drive_mode=0,
    )
    for _ in range(120):  # 6.0 s @ 20 Hz (> 1.5 s settle + 3.5 s curve window)
      ctrl_me.update_angle_strategy(cc_me.as_reader(), CS_me, cc_me.as_reader().actuators)
    self.assertGreater(ctrl_me.autotuner.get_targets()[KEY_LOW_SPEED], 1.0)
    ctrl_me.sync_autotuned_factors()
    self.assertGreater(ctrl_me.low_speed_curv_factor, 1.0)

    # 3. BluePilot Angle mode live auto-tuning adapts on C2 Ford (Escape MK4) and syncs directly to LateralAngleExt
    cp_esc = FordInterface.get_params(FORD_CAR.FORD_ESCAPE_MK4, fp, [], False, False, False)
    init_ford_safety_param_starpilot(cp_esc, startup_on)
    packer_esc = CANPacker(FORD_DBC[FORD_CAR.FORD_ESCAPE_MK4][Bus.pt])
    source_esc = SimpleNamespace(
      controller_choice=FordController.BLUEPILOT_ANGLE,
      current_inputs_valid=True,
      auto_learn_enabled=True,
      lane_centering_enabled=False,
      lane_center_offset_m=0.0,
      _latest_saved_factors={},
      aviator_autotuner=None,
    )
    bp_esc = FordBluePilotController(cp_esc, packer_esc, CanBus(cp_esc), source_esc)
    frame_in = make_frame_inputs(14.0, 0.004)
    cs_esc_out = structs.CarState.new_message(canValid=True, vEgo=14.0, vEgoRaw=14.0, yawRate=-0.0032 * 14.0)
    CS_esc = SimpleNamespace(out=cs_esc_out.as_reader(), lat_ctl_lim_stat=0, eps_current_amps=55.0)
    cc_esc = structs.CarControl.new_message(enabled=True, latActive=True)
    cc_esc.actuators.curvature = 0.004
    for frame in range(0, 600, 5):  # 6.0 s @ 20 Hz (> 1.5 s settle + 3.5 s curve window)
      bp_esc.update(frame_in, frame)
      bp_esc.step_lateral(cc_esc.as_reader(), CS_esc, cc_esc.as_reader().actuators, 0.0)
    bp_esc.update(frame_in, 500)
    self.assertIs(source_esc.aviator_autotuner, bp_esc._bp_angle_autotuner)
    self.assertGreater(bp_esc._bp_angle_autotuner.get_targets()[KEY_LOW_SPEED], 1.0)
    self.assertGreater(bp_esc.angle.low_speed_curv_factor, 1.0)

    # 4. BluePilotInputs + ControllerFeature enable Auto Learn across all angle Fords, pause in Curvature, exclude Transit
    with tempfile.TemporaryDirectory() as tmp:
      params = Params(tmp)
      cp_f150 = FordInterface.get_params(FORD_CAR.FORD_F_150_MK14, fp, [], False, False, False)
      cp_transit = FordInterface.get_params(FORD_CAR.FORD_TRANSIT_MK5, fp, [], False, False, False)
      self.assertTrue(is_ford_angle_car(cp_f150))
      self.assertTrue(is_ford_angle_car(cp_esc))
      self.assertFalse(is_ford_angle_car(cp_transit))

      with patch("openpilot.starpilot.car.ford.bluepilot.messaging.SubMaster"):
        inp_f150 = BluePilotInputs(params, cp_f150)
        self.assertTrue(inp_f150.auto_learn_enabled)
        inp_esc = BluePilotInputs(params, cp_esc)
        self.assertTrue(inp_esc.auto_learn_enabled)
        inp_transit = BluePilotInputs(params, cp_transit)
        self.assertFalse(inp_transit.auto_learn_enabled)

        # Legacy saved BluePilot Curvature (b"2") migrates onto Stratosphere Controller with Auto-Learn active;
        # corrupt saved values fail closed and pause auto-learn.
        Path(params.get_param_path("FordPrefLateralControl")).write_bytes(b"2")
        inp_esc.read_settings()
        self.assertTrue(inp_esc.auto_learn_enabled)
        Path(params.get_param_path("FordPrefLateralControl")).write_bytes(b"bad")
        inp_esc.read_settings()
        self.assertFalse(inp_esc.auto_learn_enabled)

      # Settings UI Auto Learn toggle shown on F-150 / Mach-E / Escape and hidden on Transit MK5
      for car_cp, expect_toggle in ((cp_f150, True), (cp_me, True), (cp_esc, True), (cp_transit, False)):
        owner = SimpleNamespace(
          params=params,
          authority=lambda _g: True,
          vehicle_fingerprint=lambda c=car_cp: str(c.carFingerprint),
          vehicle_params=lambda c=car_cp: c,
        )
        row = ControllerFeature(owner).learning_row(car_cp)
        if expect_toggle:
          self.assertIsNotNone(row, str(car_cp.carFingerprint))
          self.assertEqual(row.label, "Stratosphere Auto-Tune")
        else:
          self.assertIsNone(row, str(car_cp.carFingerprint))

  def test_all_15_angle_fords_longitudinal_cluster_and_force_stop_parity(self):
    from collections import defaultdict
    from opendbc.car import gen_empty_fingerprint, structs
    from opendbc.car.ford import fordcan
    from opendbc.car.ford.carcontroller import CarController as FordCarController
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR as FORD_CAR, DBC as FORD_DBC, FORD_ANGLE_CARS, FORD_EV_CARS
    from openpilot.starpilot.longitudinal.enhanced_stop import vehicle_tune

    fp = gen_empty_fingerprint()
    captured = {}

    class _FakePacker:
      def make_can_msg(self, name, bus, values):
        captured[name] = dict(values)
        return (0, b"", bus)

    hud = SimpleNamespace(
      leftLaneDepart=False, rightLaneDepart=False, leftLaneVisible=True, rightLaneVisible=False,
      leadVisible=True, leadDistanceBars=3,
    )

    for car_fp in FORD_CAR:
      cp = FordInterface.get_params(car_fp, fp, [], True, False, False)
      # 1. Smooth speed-scheduled kiV on non-EV Fords, 0.42->0.50 on Lightning (Issue #16), 0.3 on Mach-E
      if car_fp == FORD_CAR.FORD_MUSTANG_MACH_E_MK1:
        self.assertEqual(len(cp.longitudinalTuning.kiV), 1, str(car_fp))
        self.assertAlmostEqual(cp.longitudinalTuning.kiV[0], 0.3, places=5, msg=str(car_fp))
        self.assertAlmostEqual(cp.steerActuatorDelay, 0.10, places=5, msg=str(car_fp))
      elif car_fp == FORD_CAR.FORD_F_150_LIGHTNING_MK1:
        self.assertEqual(list(cp.longitudinalTuning.kiBP), [10., 20.], str(car_fp))
        self.assertEqual(len(cp.longitudinalTuning.kiV), 2, str(car_fp))
        self.assertAlmostEqual(cp.longitudinalTuning.kiV[0], 0.42, places=5, msg=str(car_fp))
        self.assertAlmostEqual(cp.longitudinalTuning.kiV[1], 0.50, places=5, msg=str(car_fp))
      else:
        self.assertEqual(list(cp.longitudinalTuning.kiBP), [22., 32.], str(car_fp))
        self.assertEqual(len(cp.longitudinalTuning.kiV), 2, str(car_fp))
        self.assertAlmostEqual(cp.longitudinalTuning.kiV[0], 0.35, places=5, msg=str(car_fp))
        self.assertAlmostEqual(cp.longitudinalTuning.kiV[1], 0.48, places=5, msg=str(car_fp))

      # 2. Clean cluster HUD & ForceStop distance_handoff on all 15 FORD_ANGLE_CARS; Transit stays stock
      fordcan.create_acc_ui_msg(
        _FakePacker(), SimpleNamespace(main=0), cp, True, True, True, False, True, hud,
        defaultdict(int, TjaWarn_D_Rq=4, TjaMsgTxt_D_Dsply=1, FcwAudioWarn_B_Rq=0),
      )
      if car_fp in FORD_ANGLE_CARS:
        self.assertEqual(captured["ACCDATA_3"]["TjaWarn_D_Rq"], 0, str(car_fp))
        self.assertEqual(captured["ACCDATA_3"]["TjaMsgTxt_D_Dsply"], 0, str(car_fp))
        self.assertEqual(captured["ACCDATA_3"]["FcwAudioWarn_B_Rq"], 1, str(car_fp))
        if car_fp == FORD_CAR.FORD_F_150_LIGHTNING_MK1:
          self.assertIsNotNone(vehicle_tune(str(car_fp)).approach_profile, str(car_fp))
        else:
          self.assertTrue(vehicle_tune(str(car_fp)).distance_handoff, str(car_fp))
      else:
        self.assertEqual(captured["ACCDATA_3"]["TjaWarn_D_Rq"], 4, str(car_fp))
        self.assertEqual(captured["ACCDATA_3"]["FcwAudioWarn_B_Rq"], 0, str(car_fp))
        self.assertFalse(vehicle_tune(str(car_fp)).distance_handoff, str(car_fp))

    # 3. Classic CAN C2/CD4 (Escape MK4, Edge MK2) now get split precharge/brake hysteresis (-0.12 coasts, -0.22 brakes)
    for c2_car in (FORD_CAR.FORD_ESCAPE_MK4, FORD_CAR.FORD_BRONCO_SPORT_MK1, FORD_CAR.FORD_EDGE_MK2):
      cp = FordInterface.get_params(c2_car, fp, [], True, False, False)
      cc_ctrl = FordCarController(FORD_DBC[c2_car], cp)
      cc_ctrl.bp.update = lambda *a, **k: False
      cs_msg = structs.CarState.new_message(vEgo=20.0, vEgoRaw=20.0, canValid=True)
      CS = SimpleNamespace(
        out=cs_msg.as_reader(),
        buttons_stock_values=defaultdict(int),
        acc_tja_status_stock_values=defaultdict(int),
        lkas_status_stock_values=defaultdict(int),
      )
      cc_coast = structs.CarControl.new_message(enabled=True, longActive=True, latActive=False, orientationNED=[0., 0., 0.])
      cc_coast.actuators.accel = -0.12
      cc_coast.actuators.longControlState = 'pid'
      cc_ctrl.frame = 2
      cc_ctrl.update(cc_coast.as_reader(), CS, 20_000_000)
      self.assertFalse(cc_ctrl.precharge_request, str(c2_car))
      self.assertFalse(cc_ctrl.brake_request, str(c2_car))
      cc_ctrl.accel = -0.20
      cc_brake = structs.CarControl.new_message(enabled=True, longActive=True, latActive=False, orientationNED=[0., 0., 0.])
      cc_brake.actuators.accel = -0.22
      cc_brake.actuators.longControlState = 'pid'
      cc_ctrl.frame = 4
      cc_ctrl.update(cc_brake.as_reader(), CS, 40_000_000)
      self.assertTrue(cc_ctrl.precharge_request, str(c2_car))
      self.assertTrue(cc_ctrl.brake_request, str(c2_car))

  def test_issue19_ford_ev_abs_blip_debounced_while_real_esp_and_ice_trip(self):
    from collections import defaultdict
    from opendbc.car import Bus
    from opendbc.car.ford.carstate import CarState as FordCarState
    from opendbc.car.ford.interface import CarInterface as FordInterface
    from opendbc.car.ford.values import CAR as FORD_CAR

    fp = {b: {} for b in range(7)}

    def make_parsers(abs_active: int):
      vl = defaultdict(lambda: defaultdict(float))
      vl["DesiredTorqBrk"]["AbsActv_B_Actl"] = abs_active
      vl["SteeringPinion_Data"]["StePinCompAnEst_D_Qf"] = 3
      vl["Yaw_Data_FD1"]["VehYawWActl_D_Qf"] = 3
      vl["Lane_Assist_Data3_FD1"]["LatCtlSte_D_Stat"] = 2
      vl["EPAS_INFO"]["SteMdule_D_Stat"] = 2
      ts = defaultdict(lambda: defaultdict(int))
      cp = SimpleNamespace(vl=vl, ts_nanos=ts, dbc=SimpleNamespace(name_to_msg={}), _last_update_nanos=0)
      return {Bus.pt: cp, Bus.cam: cp}

    # Ford EVs (Mach-E & F-150 Lightning): brief 1-19 frame (10-190 ms) undulation/regen blips do NOT false-trigger espActive
    for ev_car in (FORD_CAR.FORD_MUSTANG_MACH_E_MK1, FORD_CAR.FORD_F_150_LIGHTNING_MK1):
      cp_ev = FordInterface.get_params(ev_car, fp, [], True, False, False)
      cs_ev = FordCarState(cp_ev)
      for _ in range(19):
        self.assertFalse(cs_ev.update(make_parsers(1)).espActive, str(ev_car))
      # A single clear frame resets the debounce counter cleanly
      self.assertFalse(cs_ev.update(make_parsers(0)).espActive, str(ev_car))
      for _ in range(19):
        self.assertFalse(cs_ev.update(make_parsers(1)).espActive, str(ev_car))
      # Real sustained ABS/ESC event (>= 200 ms = 20 frames @ 100 Hz) trips espActive promptly
      self.assertTrue(cs_ev.update(make_parsers(1)).espActive, str(ev_car))
      self.assertFalse(cs_ev.update(make_parsers(0)).espActive, str(ev_car))

    # Non-EV ICE/hybrid Ford (Lincoln Aviator): preserves immediate single-frame espActive trip
    cp_ice = FordInterface.get_params(FORD_CAR.LINCOLN_AVIATOR_MK2, fp, [], True, False, False)
    cs_ice = FordCarState(cp_ice)
    self.assertTrue(cs_ice.update(make_parsers(1)).espActive)

  def test_default_model_chronos_migration_updates_once_and_preserves_later_choice(self):
    from openpilot.starpilot.models.catalog import DEFAULT_SMALL
    from openpilot.starpilot.models.manager import atomic_json, preferences

    self.assertEqual(DEFAULT_SMALL, "chronos")
    with tempfile.TemporaryDirectory() as root_str:
      root = Path(root_str)
      params_dir = root / "params"
      storage_dir = root / "storage"
      model_root = root / "models_v26"
      params_dir.mkdir()
      params = Params(str(params_dir))

      # Simulate existing install previously on Smoked Cheddar (ch2) with userFavorites preserved
      atomic_json(model_root / "preferences.json", {
        "small": "ch2",
        "big": "",
        "userFavorites": ["spz_polaris_vega"],
        "sortMode": "name",
        "randomizer": False,
        "blacklistedModels": [],
      })

      self.assertTrue(enroll_aviator_defaults(params, storage_dir, model_root=model_root))
      import json as _json
      raw_saved = _json.loads((model_root / "preferences.json").read_text(encoding="utf-8"))
      self.assertEqual(raw_saved["small"], "chronos")
      self.assertEqual(raw_saved["userFavorites"], ["spz_polaris_vega"])
      self.assertEqual(preferences(model_root)["small"], "chronos")

      # Subsequent manual choice by the driver MUST stay preserved forever once migration marker completes
      raw_saved["small"] = "ch2"
      atomic_json(model_root / "preferences.json", raw_saved)
      self.assertFalse(enroll_aviator_defaults(params, storage_dir, model_root=model_root))
      self.assertEqual(preferences(model_root)["small"], "ch2")


if __name__ == "__main__":
  unittest.main()
