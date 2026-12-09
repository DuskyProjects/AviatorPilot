#!/usr/bin/env python3
"""Unit tests for universal auto-mount and radar geometry calibration."""
import math
from pathlib import Path
import tempfile
import unittest

from openpilot.starpilot.lateral.mount_calibration import (
  CALIB_SHIFT_RESET_RAD,
  CAMERA_Y_FULL_SAMPLES,
  CAMERA_Y_MIN_INTERVAL_S,
  CAMERA_Y_WARMUP_SAMPLES,
  DEFAULT_RADAR_TO_CAMERA_M,
  DX_FULL_SAMPLES,
  DX_WARMUP_SAMPLES,
  MAX_CAMERA_Y_OFFSET_M,
  MAX_RADAR_TO_CAMERA_M,
  MAX_RADAR_Y_OFFSET_M,
  MAX_RADAR_YAW_RAD,
  MIN_RADAR_TO_CAMERA_M,
  RADAR_ALIGN_FULL_SAMPLES,
  CachedMountOffsetReader,
  MountGeometryLearner,
  load_geometry,
)


class TestMountCalibration(unittest.TestCase):
  def setUp(self):
    self._tmp = tempfile.TemporaryDirectory()
    self.path = Path(self._tmp.name) / 'mount_geometry.json'

  def tearDown(self):
    self._tmp.cleanup()

  def test_learns_longitudinal_radar_to_camera_and_rejects_outliers(self):
    learner = MountGeometryLearner(fingerprint='FORD_F_150_MK14', vin='1FTFW1E80NFA00001',
                                   path=self.path, async_save=False)
    self.assertAlmostEqual(learner.geometry.effective_radar_to_camera_m, DEFAULT_RADAR_TO_CAMERA_M)

    # Feed 25 clean samples (below warmup -> stays at stock 1.52 m)
    for i in range(25):
      learner.observe_radar_vision_lead(
        v_ego=20.0, steering_angle_deg=0.5, yaw_rate=0.001,
        raw_radar_d_rel=22.0 + (i % 10), raw_radar_y_rel=0.0, v_lead=20.0,
        model_x=22.0 + (i % 10) + 2.25, model_y=0.0, model_prob=0.95,
      )
    self.assertAlmostEqual(learner.geometry.effective_radar_to_camera_m, DEFAULT_RADAR_TO_CAMERA_M)

    # Inject huge outliers (should be ignored)
    for bad_dx in (0.1, 6.5, float('nan')):
      learner.observe_radar_vision_lead(
        v_ego=20.0, steering_angle_deg=0.5, yaw_rate=0.001,
        raw_radar_d_rel=25.0, raw_radar_y_rel=0.0, v_lead=20.0,
        model_x=25.0 + bad_dx, model_y=0.0, model_prob=0.95,
      )

    # Complete warmup + full blend within steady 8-28 m range
    for i in range(DX_FULL_SAMPLES):
      d = 12.0 + (i % 15)
      learner.observe_radar_vision_lead(
        v_ego=22.0, steering_angle_deg=0.2, yaw_rate=0.001,
        raw_radar_d_rel=d, raw_radar_y_rel=0.0, v_lead=22.0,
        model_x=d + 2.25, model_y=0.0, model_prob=0.95,
      )
    self.assertAlmostEqual(learner.geometry.effective_radar_to_camera_m, 2.25, delta=0.03)

    # Verify clamp on extreme synthetic hood
    learner_extreme = MountGeometryLearner(fingerprint='TEST_TRUCK', path=self.path.with_name('ext.json'), async_save=False)
    for _ in range(DX_FULL_SAMPLES + 20):
      learner_extreme.observe_radar_vision_lead(
        v_ego=20.0, steering_angle_deg=0.0, yaw_rate=0.0,
        raw_radar_d_rel=20.0, raw_radar_y_rel=0.0, v_lead=20.0,
        model_x=20.0 + 3.30, model_y=0.0, model_prob=0.95,
      )
    self.assertLessEqual(learner_extreme.geometry.effective_radar_to_camera_m, MAX_RADAR_TO_CAMERA_M)
    self.assertGreaterEqual(learner_extreme.geometry.effective_radar_to_camera_m, MIN_RADAR_TO_CAMERA_M)

  def test_learns_radar_lateral_offset_and_yaw_independently(self):
    learner = MountGeometryLearner(fingerprint='LINCOLN_AVIATOR_MK2', vin='5LM5J7XC0LGL00001',
                                   path=self.path, async_save=False)
    true_y0 = -0.14    # radar shifted 14 cm relative to camera (+left frame)
    true_yaw = -0.008  # ~ -0.46 deg radar yaw misalignment

    for i in range(600):
      d = 12.0 + (i % 34)  # 12..45 m spread
      raw_radar_y = 0.05 * math.sin(i * 0.1)
      model_y = -(raw_radar_y + true_y0 + d * true_yaw)
      learner.observe_radar_vision_lead(
        v_ego=25.0, steering_angle_deg=0.1, yaw_rate=0.001,
        raw_radar_d_rel=d, raw_radar_y_rel=raw_radar_y, v_lead=24.0,
        model_x=d + 1.57, model_y=model_y, model_prob=0.94,
      )

    g = learner.geometry
    self.assertGreaterEqual(g.radar_align_samples, RADAR_ALIGN_FULL_SAMPLES)
    self.assertAlmostEqual(g.radar_y_offset_m, true_y0, delta=0.05)
    self.assertAlmostEqual(g.radar_yaw_rad, true_yaw, delta=0.0025)

    # Verify align_radar_y brings raw radar point right onto -model_y at both near and far distances
    for d in (15.0, 35.0):
      raw_y = 0.10
      expected_cam_left = raw_y + true_y0 + d * true_yaw
      self.assertAlmostEqual(g.align_radar_y(d, raw_y), expected_cam_left, delta=0.04)

    self.assertLessEqual(abs(g.radar_y_offset_m), MAX_RADAR_Y_OFFSET_M)
    self.assertLessEqual(abs(g.radar_yaw_rad), MAX_RADAR_YAW_RAD)

  def test_learns_camera_lateral_mount_offset_only_when_disengaged_and_straight(self):
    learner = MountGeometryLearner(fingerprint='FORD_EXPLORER_MK6', path=self.path, async_save=False)

    # Engaged frames MUST be ignored (zero closed-loop feedback with LaneCentering)
    for i in range(150):
      learner.observe_straight_lanes(
        now_s=float(i), lat_active=True, v_ego=25.0, steering_angle_deg=0.0, yaw_rate=0.0,
        left_blinker=False, right_blinker=False, lane_change_active=False,
        left_y=-1.95, right_y=1.65, left_prob=0.95, right_prob=0.95, left_std=0.08, right_std=0.08,
      )
    self.assertEqual(learner.geometry.camera_y_samples, 0)
    self.assertAlmostEqual(learner.geometry.effective_camera_y_offset_m, 0.0)

    # Curves, blinkers, low speed, and lane changes MUST be ignored
    for kwargs in (
      {'v_ego': 10.0}, {'steering_angle_deg': 8.0}, {'yaw_rate': 0.02},
      {'left_blinker': True}, {'lane_change_active': True}, {'left_prob': 0.5},
    ):
      base = dict(
        now_s=200.0, lat_active=False, v_ego=25.0, steering_angle_deg=0.0, yaw_rate=0.0,
        left_blinker=False, right_blinker=False, lane_change_active=False,
        left_y=-1.88, right_y=1.72, left_prob=0.95, right_prob=0.95, left_std=0.08, right_std=0.08,
      )
      base.update(kwargs)
      learner.observe_straight_lanes(**base)
    self.assertEqual(learner.geometry.camera_y_samples, 0)

    # Clean disengaged straight human driving with camera mounted +8 cm to the RIGHT of center:
    # centered car sees left_y = -1.88, right_y = +1.72  =>  lane_mid = -0.08  =>  camera_y_offset = +0.08
    t = 300.0
    for i in range(CAMERA_Y_FULL_SAMPLES + 10):
      t += CAMERA_Y_MIN_INTERVAL_S + 0.1
      jitter = 0.01 * math.sin(i * 0.3)
      learner.observe_straight_lanes(
        now_s=t, lat_active=False, v_ego=25.0, steering_angle_deg=0.2, yaw_rate=0.001,
        left_blinker=False, right_blinker=False, lane_change_active=False,
        left_y=-1.88 + jitter, right_y=1.72 + jitter,
        left_prob=0.92, right_prob=0.92, left_std=0.09, right_std=0.09,
      )
    eff = learner.geometry.effective_camera_y_offset_m
    self.assertAlmostEqual(eff, 0.08, delta=0.01)
    # End-to-end sign check matching lane_centering.py line 221:
    # target_y = (left + right) * 0.5 + eff == 0.0 when car is physically centered!
    self.assertAlmostEqual(0.5 * (-1.88 + 1.72) + eff, 0.0, delta=0.01)

  def test_rejects_erratic_weaving_during_camera_y_warmup(self):
    learner = MountGeometryLearner(fingerprint='TEST_CAR', path=self.path, async_save=False)
    t = 0.0
    for i in range(CAMERA_Y_WARMUP_SAMPLES + 20):
      t += CAMERA_Y_MIN_INTERVAL_S + 0.1
      # Alternating +-0.28 m weaving -> IQR > 0.12 m -> must refuse to commit
      mid = 0.28 if (i % 2 == 0) else -0.28
      learner.observe_straight_lanes(
        now_s=t, lat_active=False, v_ego=22.0, steering_angle_deg=0.0, yaw_rate=0.0,
        left_blinker=False, right_blinker=False, lane_change_active=False,
        left_y=-1.8 + mid, right_y=1.8 + mid,
        left_prob=0.95, right_prob=0.95, left_std=0.08, right_std=0.08,
      )
    self.assertAlmostEqual(learner.geometry.effective_camera_y_offset_m, 0.0)
    self.assertLessEqual(abs(learner.geometry.camera_y_offset_m), MAX_CAMERA_Y_OFFSET_M)

  def test_persists_atomically_and_resets_on_remount_or_vehicle_change(self):
    learner = MountGeometryLearner(fingerprint='LINCOLN_AVIATOR_MK2', vin='VIN_A',
                                   path=self.path, async_save=False)
    learner.observe_calibration(0.015, 0.020, valid=True)
    for i in range(DX_FULL_SAMPLES + 5):
      d = 12.0 + (i % 15)
      learner.observe_radar_vision_lead(
        v_ego=20.0, steering_angle_deg=0.0, yaw_rate=0.0,
        raw_radar_d_rel=d, raw_radar_y_rel=0.0, v_lead=20.0,
        model_x=d + 1.95, model_y=0.0, model_prob=0.95,
      )
    self.assertTrue(learner.maybe_save(force=True))

    # Reload same vehicle + cached reader
    reloaded = load_geometry(self.path, fingerprint='LINCOLN_AVIATOR_MK2', vin='VIN_A')
    self.assertAlmostEqual(reloaded.effective_radar_to_camera_m, 1.95, delta=0.03)
    reader = CachedMountOffsetReader(self.path, refresh_s=0.0)
    self.assertAlmostEqual(reader.read(now_s=1.0).effective_radar_to_camera_m, 1.95, delta=0.03)

    # Different vehicle or VIN resets to stock defaults
    other_car = load_geometry(self.path, fingerprint='TOYOTA_COROLLA_TSS2', vin='VIN_B')
    self.assertAlmostEqual(other_car.effective_radar_to_camera_m, DEFAULT_RADAR_TO_CAMERA_M)
    self.assertEqual(other_car.radar_to_camera_samples, 0)

    # Physical remount (> CALIB_SHIFT_RESET_RAD shift) resets cleanly
    shifted = learner.observe_calibration(0.015 + CALIB_SHIFT_RESET_RAD + 0.01, 0.020, valid=True)
    self.assertTrue(shifted)
    self.assertEqual(learner.geometry.radar_to_camera_samples, 0)
    self.assertAlmostEqual(learner.geometry.effective_radar_to_camera_m, DEFAULT_RADAR_TO_CAMERA_M)

  def test_disabled_learner_makes_no_updates(self):
    learner = MountGeometryLearner(fingerprint='LINCOLN_AVIATOR_MK2', path=self.path,
                                   enabled=False, async_save=False)
    for i in range(DX_FULL_SAMPLES + 10):
      learner.observe_radar_vision_lead(
        v_ego=20.0, steering_angle_deg=0.0, yaw_rate=0.0,
        raw_radar_d_rel=20.0, raw_radar_y_rel=0.0, v_lead=20.0,
        model_x=22.4, model_y=0.1, model_prob=0.95,
      )
    self.assertEqual(learner.geometry.radar_to_camera_samples, 0)
    self.assertFalse(learner.maybe_save(force=True))

  def test_warmup_buffers_persist_across_restarts_and_overrides_never_poison_camera_offset(self):
    from openpilot.starpilot.lateral.mount_calibration import (
      reset_saved_geometry, snapshot_geometry,
    )
    learner1 = MountGeometryLearner(fingerprint='HONDA_CIVIC', vin='VIN_CIVIC',
                                    path=self.path, async_save=False)
    # Engaged manual steering overrides MUST NEVER poison camera_y_offset_m (drivers override to
    # correct drift or move away from trucks, which creates false off-center mount readings).
    t = 10.0
    for _ in range(30):
      t += CAMERA_Y_MIN_INTERVAL_S + 0.1
      learner1.observe_straight_lanes(
        now_s=t, lat_active=True, steering_pressed=True, v_ego=22.0, steering_angle_deg=0.1, yaw_rate=0.001,
        left_blinker=False, right_blinker=False, lane_change_active=False,
        left_y=-1.60, right_y=2.00, left_prob=0.95, right_prob=0.95, left_std=0.08, right_std=0.08,
      )
    self.assertEqual(learner1.geometry.camera_y_samples, 0)
    self.assertAlmostEqual(learner1.geometry.effective_camera_y_offset_m, 0.0)

    # Angled lane crossing (heading_drift_m > 0.15 m) MUST also be rejected
    t += 5.0
    for _ in range(10):
      t += CAMERA_Y_MIN_INTERVAL_S + 0.1
      learner1.observe_straight_lanes(
        now_s=t, lat_active=False, v_ego=22.0, steering_angle_deg=0.1, yaw_rate=0.001,
        left_blinker=False, right_blinker=False, lane_change_active=False,
        left_y=-1.86, right_y=1.74, left_prob=0.95, right_prob=0.95, left_std=0.08, right_std=0.08,
        heading_drift_m=0.25,
      )
    self.assertEqual(learner1.geometry.camera_y_samples, 0)

    # Accumulate 18 clean disengaged samples, persist partial warmup buffer across restart
    for _ in range(18):
      t += CAMERA_Y_MIN_INTERVAL_S + 0.1
      learner1.observe_straight_lanes(
        now_s=t, lat_active=False, v_ego=22.0, steering_angle_deg=0.1, yaw_rate=0.001,
        left_blinker=False, right_blinker=False, lane_change_active=False,
        left_y=-1.86, right_y=1.74, left_prob=0.95, right_prob=0.95, left_std=0.08, right_std=0.08,
      )
    self.assertGreaterEqual(learner1.geometry.camera_y_samples, 18)
    self.assertTrue(learner1.maybe_save(force=True))

    # Restart on next drive: warmup buffer restores cleanly and finishes warmup instead of resetting to 1
    learner2 = MountGeometryLearner(fingerprint='HONDA_CIVIC', vin='VIN_CIVIC',
                                    path=self.path, async_save=False)
    t = 1000.0
    for _ in range(CAMERA_Y_FULL_SAMPLES):
      t += CAMERA_Y_MIN_INTERVAL_S + 0.1
      learner2.observe_straight_lanes(
        now_s=t, lat_active=False, v_ego=22.0, steering_angle_deg=0.1, yaw_rate=0.001,
        left_blinker=False, right_blinker=False, lane_change_active=False,
        left_y=-1.86, right_y=1.74, left_prob=0.95, right_prob=0.95, left_std=0.08, right_std=0.08,
      )
    self.assertAlmostEqual(learner2.geometry.effective_camera_y_offset_m, 0.06, delta=0.01)
    self.assertTrue(learner2.maybe_save(force=True))

    snap = snapshot_geometry(self.path)
    self.assertTrue(snap['hasData'])
    self.assertAlmostEqual(snap['cameraMount']['effectiveYOffsetCm'], 6.0, delta=1.0)
    cleared = reset_saved_geometry(self.path)
    self.assertFalse(cleared['hasData'])
    self.assertEqual(cleared['cameraMount']['samples'], 0)

  def test_radard_mount_helper_uses_bias_free_curvature_yaw_when_can_yaw_biased(self):
    # Reproduces Aviator CAN Yaw_Data_FD1 -0.010 rad/s zero-offset bias: straight driving
    # has cs.yawRate = -0.010 rad/s (> 0.005 gate) while controlsState.curvature = 0.0.
    from types import SimpleNamespace
    try:
      from openpilot.selfdrive.controls.radard import RadarD
    except ImportError:
      self.skipTest('radard requires numpy/cereal runtime')

    learner = MountGeometryLearner(fingerprint='LINCOLN_AVIATOR_MK2', path=self.path, async_save=False)
    rd = object.__new__(RadarD)
    rd.mount_learner = learner
    rd.ready = True
    rd.radar_state = None
    rd.tracks = {}

    class FakeSM:
      def __init__(self, data):
        self._data = data
        self.updated = {'extrinsicsCalibration': False}
        self.seen = {k: True for k in data}
      def __getitem__(self, k):
        return self._data[k]

    lane_l = SimpleNamespace(y=[-1.84])
    lane_r = SimpleNamespace(y=[1.76])
    md = SimpleNamespace(
      leadsV3=[],
      orientationRate=SimpleNamespace(z=[0.0]),
      laneLines=[SimpleNamespace(y=[0.0]), lane_l, lane_r],
      laneLineProbs=[0.0, 0.95, 0.95],
      laneLineStds=[0.0, 0.08, 0.08],
      meta=SimpleNamespace(laneChangeState='off'),
    )
    cs = SimpleNamespace(
      canValid=True, canTimeout=False, vEgo=26.0, steeringAngleDeg=0.1,
      yawRate=-0.0102,  # biased CAN yaw sensor that previously rejected 100% of straight roads
      steeringPressed=False, leftBlinker=False, rightBlinker=False,
      gasPressed=False, brakePressed=False,
    )
    sm = FakeSM({
      'carState': cs,
      'modelV2': md,
      'carControl': SimpleNamespace(latActive=False),
      'controlsState': SimpleNamespace(curvature=0.0),
    })
    learner._last_camera_y_s = -1e9
    rd._update_mount_geometry(sm)
    self.assertEqual(learner.geometry.camera_y_samples, 1)

  def test_learned_radar_to_camera_matches_tracks_without_breaking_vision_lead_horizon(self):
    from types import SimpleNamespace
    try:
      from openpilot.cereal import log
      from openpilot.selfdrive.controls.radard import KalmanParams, RADAR_TO_CAMERA, Track, get_lead
      from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LEAD_T_IDXS_MODEL, lead_horizon_matches
    except ImportError:
      self.skipTest('radard/long_mpc require Linux capnp runtime')

    # Learned long-hood offset (2.25 m vs stock 1.52 m):
    learned_dx = 2.25
    model_lead = SimpleNamespace(
      prob=0.95,
      x=[float(25.0 + learned_dx + 20.0 * t) for t in LEAD_T_IDXS_MODEL],
      y=[0.0] * len(LEAD_T_IDXS_MODEL),
      v=[20.0] * len(LEAD_T_IDXS_MODEL),
      a=[0.0] * len(LEAD_T_IDXS_MODEL),
      t=list(LEAD_T_IDXS_MODEL),
      xStd=[1.0] * len(LEAD_T_IDXS_MODEL),
      yStd=[1.0] * len(LEAD_T_IDXS_MODEL),
      vStd=[1.0] * len(LEAD_T_IDXS_MODEL),
    )

    # 1. With radar tracks present, match_vision_to_track uses learned 2.25 m offset accurately
    trk = Track(7, 20.0, KalmanParams(0.05))
    trk.update(25.0, 0.0, 0.0, 20.0)
    matched = get_lead(20.0, True, {7: trk}, model_lead, 20.0, 0.95, low_speed_override=False, radar_to_camera=learned_dx)
    self.assertTrue(matched['radar'])
    self.assertEqual(matched['radarTrackId'], 7)

    # 2. When radar drops out (vision-only fallback), dRel keeps canonical RADAR_TO_CAMERA so
    # long_mpc.lead_horizon_matches() continues to pass instead of dropping model lead forecasts.
    vision_dict = get_lead(20.0, True, {}, model_lead, 20.0, 0.95, low_speed_override=False, radar_to_camera=learned_dx)
    self.assertFalse(vision_dict['radar'])
    self.assertAlmostEqual(vision_dict['dRel'], model_lead.x[0] - RADAR_TO_CAMERA, places=6)
    vision_lead = log.RadarState.LeadData.new_message(**vision_dict)
    self.assertTrue(lead_horizon_matches(model_lead, vision_lead, 20.0, 20.0))

  def test_consistent_offcenter_mount_with_realistic_iqr_converges_while_weaving_rejected(self):
    # Route 2d mount_geometry.json regression: 39/40 consistent same-sign negative manual samples
    # (median ~ -0.22 m, IQR ~ 0.14 m) must converge to bounded -0.12 m, while erratic 50/50 weaving
    # with similar IQR stays rejected at 0.0 m.
    learner_ok = MountGeometryLearner(fingerprint='LINCOLN_AVIATOR_MK2', vin='VIN_OK',
                                      path=self.path, async_save=False)
    t = 10.0
    # 40 samples where centered driving sees lane_mid in [+0.14, +0.28] (sample = -lane_mid in [-0.28, -0.14],
    # IQR ~ 0.14 m, 100% negative -> consistent left-of-center mount) -> converges to bounded -0.12 m.
    for i in range(CAMERA_Y_FULL_SAMPLES):
      t += CAMERA_Y_MIN_INTERVAL_S + 0.1
      mid = 0.28 - 0.14 * ((i % 4) / 3.0)  # lane_mid in {0.28, 0.233, 0.187, 0.14} -> sample = -mid, IQR=0.14
      learner_ok.observe_straight_lanes(
        now_s=t, lat_active=False, v_ego=25.0, steering_angle_deg=0.1, yaw_rate=0.001,
        left_blinker=False, right_blinker=False, lane_change_active=False,
        left_y=mid - 1.80, right_y=mid + 1.80, left_prob=0.95, right_prob=0.95, left_std=0.06, right_std=0.06,
      )
    self.assertAlmostEqual(learner_ok.geometry.effective_camera_y_offset_m, -0.12, delta=0.01)

    # Erratic weaving: alternating +/-0.09 m (50% positive / 50% negative -> fails 80% same-sign gate)
    path_weave = self.path.parent / 'weave_mount.json'
    learner_w = MountGeometryLearner(fingerprint='LINCOLN_AVIATOR_MK2', vin='VIN_W',
                                     path=path_weave, async_save=False)
    t = 10.0
    for i in range(CAMERA_Y_FULL_SAMPLES):
      t += CAMERA_Y_MIN_INTERVAL_S + 0.1
      mid = -0.09 if (i % 2 == 0) else +0.06  # median = -0.045..0.0, split 50/50 sign -> rejected
      if i % 3 == 0:
        mid = -0.08  # 67% negative < 80% gate with median ~ -0.08 m, IQR = 0.14 m
      learner_w.observe_straight_lanes(
        now_s=t, lat_active=False, v_ego=25.0, steering_angle_deg=0.1, yaw_rate=0.001,
        left_blinker=False, right_blinker=False, lane_change_active=False,
        left_y=mid - 1.80, right_y=mid + 1.80, left_prob=0.95, right_prob=0.95, left_std=0.06, right_std=0.06,
      )
    self.assertAlmostEqual(learner_w.geometry.effective_camera_y_offset_m, 0.0, places=5)

  def test_restored_warmup_buffer_promotes_immediately_above_warmup(self):
    # Reproduces Route 2e mount_geometry.json (39 clean negative samples saved under older warmup=40):
    # restoring with warmup=25 immediately promotes the consistent buffer without throwing away real samples.
    import json
    payload = {
      'version': 1,
      'fingerprint': 'LINCOLN_AVIATOR_MK2',
      'vin': '5LM5J7XCXLGL23388',
      'camera_y_offset_m': 0.0,
      'camera_y_samples': 39,
      'cam_y_buf': [-0.24 + 0.06 * ((i % 4) - 1.5) / 1.5 for i in range(39)],
    }
    self.path.write_text(json.dumps(payload), encoding='utf-8')
    learner = MountGeometryLearner(fingerprint='LINCOLN_AVIATOR_MK2', vin='5LM5J7XCXLGL23388',
                                   path=self.path, async_save=False)
    self.assertEqual(learner.geometry.camera_y_samples, 39)
    self.assertAlmostEqual(learner.geometry.camera_y_offset_m, -0.12, places=3)
    self.assertLess(learner.geometry.effective_camera_y_offset_m, -0.06)


if __name__ == '__main__':
  unittest.main()
