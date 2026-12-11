"""Unit tests for Galaxy AviatorPilot Angle Auto-Tune & Drive Review backend."""
from __future__ import annotations

import json
import math
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest

from openpilot.starpilot.car.ford.aviator_autotune import (
  AUTOTUNE_KEYS,
  KEY_HIGH_DAMPENING,
  KEY_HIGH_SPEED,
  KEY_LANE_CHANGE,
  KEY_LANE_STRENGTH,
  KEY_LOW_SPEED,
)
from openpilot.starpilot.galaxy.aviator_review import (
  AVIATOR_BASELINES,
  AVIATOR_FINGERPRINT,
  FORD_ANGLE_BASELINES,
  AviatorReviewError,
  AviatorReviewManager,
  _detect_vehicle,
  analyze_route_segments,
)


class _FakeParams:
  def __init__(self, initial=None):
    self._store = dict(initial or {})

  def get(self, key, return_default=False):
    return self._store.get(key)

  def get_bool(self, key):
    val = self._store.get(key)
    if isinstance(val, bool):
      return val
    return val in (b"1", "1", 1, "true", "True")

  def put(self, key, value):
    self._store[key] = value


class _FakeEvent:
  def __init__(self, which_name: str, log_mono_time: int, payload):
    self._which = which_name
    self.logMonoTime = log_mono_time
    setattr(self, which_name, payload)

  def which(self) -> str:
    return self._which


def _make_synthetic_segment_events() -> list[_FakeEvent]:
  """Build a clean 40 s Aviator drive segment with curves, lane offset, and 2 AutoTune events."""
  events: list[_FakeEvent] = []
  t0_ns = 1_000_000_000_000
  delay_s = 0.40
  dt = 0.05  # 20 Hz synthetic events

  def curv_profile(t_s: float) -> float:
    if 5.0 <= t_s < 15.0:
      return 0.0010  # gentle
    if 15.0 <= t_s < 25.0:
      return 0.0025  # medium
    if 25.0 <= t_s < 32.0:
      return -0.0050  # sharp
    return 0.0

  events.append(_FakeEvent("lateralDelay", t0_ns, SimpleNamespace(lateralDelay=delay_s)))

  for step in range(int(40.0 / dt)):
    t_s = step * dt
    t_ns = t0_ns + int(t_s * 1e9)
    des = curv_profile(t_s)
    # Actual curvature follows commanded with 0.40 s lag and 0.98 tracking ratio
    act = 0.98 * curv_profile(max(0.0, t_s - delay_s))

    events.append(_FakeEvent("carState", t_ns, SimpleNamespace(
      vEgo=20.0, steeringPressed=False, steerFaultTemporary=False, steerFaultPermanent=False,
    )))
    events.append(_FakeEvent("carControl", t_ns, SimpleNamespace(latActive=True)))
    events.append(_FakeEvent("controlsState", t_ns, SimpleNamespace(
      desiredCurvature=des, curvature=act,
    )))
    events.append(_FakeEvent("pandaStates", t_ns, [SimpleNamespace(faultStatus="none", faults=[])]))
    events.append(_FakeEvent("selfdriveState", t_ns, SimpleNamespace(alertText1="", alertText2="", alertType="")))

    # Clean straightaway lane offset (+4 cm bias, small oscillation below 8 cm ping-pong threshold)
    offset_m = 0.04 + 0.015 * math.sin(2.0 * math.pi * 0.2 * t_s)
    events.append(_FakeEvent("modelV2", t_ns, SimpleNamespace(
      laneLineProbs=[0.0, 0.9, 0.9, 0.0],
      laneLines=[
        SimpleNamespace(y=[0.0]),
        SimpleNamespace(y=[1.8 + offset_m]),
        SimpleNamespace(y=[-1.8 + offset_m]),
        SimpleNamespace(y=[0.0]),
      ],
    )))

  events.append(_FakeEvent("logMessage", t0_ns + int(20 * 1e9), json.dumps({
    "created": 1764500000.0,
    "msg": "AviatorAutoTune persisted FordLowSpeedFactor_ang: 1 -> 1.02 (low_speed_curve_ratio=0.92)",
  })))
  events.append(_FakeEvent("logMessage", t0_ns + int(35 * 1e9), json.dumps({
    "created": 1764500120.0,
    "msg": "AviatorAutoTune persisted LaneCenteringStrength: 1.5 -> 1.425 (lane_ping_pong)",
  })))
  return events


class TestAviatorReview(unittest.TestCase):
  def test_non_aviator_returns_fast_without_scanning(self):
    with tempfile.TemporaryDirectory() as tmp:
      params = _FakeParams({"IsOffroad": True})
      mgr = AviatorReviewManager(
        params=params,
        log_root=Path(tmp),
        cache_path=Path(tmp) / "cache.json",
        history_path=Path(tmp) / "history.jsonl",
        vehicle_detector=lambda _p: (False, "HYUNDAI_IONIQ_6", True, None),
      )
      snap = mgr.snapshot()
      self.assertFalse(snap["isAviator"])
      self.assertEqual(snap["vehicle"], "HYUNDAI_IONIQ_6")
      self.assertNotIn("sliders", snap)

  def test_ford_explorer_mk6_cd6_is_recognized_with_explorer_label(self):
    with tempfile.TemporaryDirectory() as tmp:
      params = _FakeParams({
        "IsOffroad": True,
        "FordPrefLateralControl": 3,
        "FordPrefSteerAngleCurvature": True,
      })
      mgr = AviatorReviewManager(
        params=params,
        log_root=Path(tmp),
        cache_path=Path(tmp) / "cache.json",
        history_path=Path(tmp) / "history.jsonl",
        vehicle_detector=lambda _p: (True, "FORD_EXPLORER_MK6", True, None),
      )
      snap = mgr.snapshot(allow_auto_scan=False)
      self.assertTrue(snap["isAviator"])
      self.assertTrue(snap["isCd6"])
      self.assertEqual(snap["vehicle"], "FORD_EXPLORER_MK6")
      self.assertEqual(snap["vehicleLabel"], "Ford Explorer MK6")
      self.assertEqual(snap["platform"], "CD6")
      self.assertEqual(snap["controller"]["mode"], "Stratosphere Controller (100 Hz)")
      self.assertEqual([s["key"] for s in snap["sliders"]], list(AUTOTUNE_KEYS))

  def test_all_angle_fords_get_ford_baselines_and_transit_is_excluded(self):
    with tempfile.TemporaryDirectory() as tmp:
      # 1. F-150 (CAN-FD verified Nexteer T3T6, defaults to StarPilot Controller 20 Hz + Ford baseline 1.0x / 80%)
      f150_params = _FakeParams({
        "IsOffroad": True,
        KEY_LOW_SPEED: 1.08,
        KEY_HIGH_SPEED: 1.0,
        KEY_HIGH_DAMPENING: 1.0,
        KEY_LANE_CHANGE: 1.0,
        KEY_LANE_STRENGTH: 1.20,
      })
      mgr_f150 = AviatorReviewManager(
        params=f150_params,
        log_root=Path(tmp),
        cache_path=Path(tmp) / "f150_cache.json",
        history_path=Path(tmp) / "f150_history.jsonl",
        vehicle_detector=lambda _p: (True, "FORD_F_150_MK14", True, None),
      )
      snap = mgr_f150.snapshot(allow_auto_scan=False)
      self.assertTrue(snap["isAviator"])
      self.assertFalse(snap["isCd6"])
      self.assertEqual(snap["vehicleLabel"], "Ford F-150 MK14")
      self.assertEqual(snap["platform"], "Ford CAN-FD")
      self.assertEqual(snap["baselineLabel"], "Ford Baseline")
      self.assertEqual(snap["controller"]["mode"], "Stratosphere Controller (20 Hz)")
      self.assertFalse(snap["controller"]["curvatureMode"])
      self.assertTrue(snap["autoLearnEnabled"])
      self.assertIn("20 Hz FOPDT Plant Inverse", snap["controller"]["nextGenFeatures"])
      self.assertIn("Filtered Smith Predictor", snap["controller"]["nextGenFeatures"])
      self.assertIn("Straightaway Anti-Hunt", snap["controller"]["nextGenFeatures"])
      self.assertIn("Verified Nexteer EPS Guards", snap["controller"]["nextGenFeatures"])
      self.assertFalse(snap["allAtBaseline"])

      # Mach-E (CAN-FD unibody EV) gets Next-Gen 20 Hz lateral badges without T3T6 EPS guards
      me_params = _FakeParams({"IsOffroad": True})
      mgr_me = AviatorReviewManager(
        params=me_params,
        log_root=Path(tmp),
        cache_path=Path(tmp) / "me_cache.json",
        history_path=Path(tmp) / "me_history.jsonl",
        vehicle_detector=lambda _p: (True, "FORD_MUSTANG_MACH_E_MK1", True, None),
      )
      snap_me = mgr_me.snapshot(allow_auto_scan=False)
      self.assertTrue(snap_me["isAviator"])
      self.assertFalse(snap_me["isCd6"])
      self.assertEqual(snap_me["controller"]["mode"], "Stratosphere Controller (20 Hz)")
      self.assertIn("Filtered Smith Predictor", snap_me["controller"]["nextGenFeatures"])
      self.assertNotIn("Verified Nexteer EPS Guards", snap_me["controller"]["nextGenFeatures"])

      # Resetting baseline on non-CD6 Ford restores FORD_ANGLE_BASELINES (1.0x dampening, 100% = 1.50 lane centering)
      reset = mgr_f150.reset_baseline()
      self.assertTrue(reset["allAtBaseline"])
      for key, expected in FORD_ANGLE_BASELINES.items():
        self.assertAlmostEqual(float(f150_params.get(key)), expected, places=4)

      # 2. Escape MK4 (C2 classic CAN) uses Stratosphere Controller (20 Hz) with full 20 Hz Next-Gen lateral features
      esc_params = _FakeParams({"IsOffroad": True})
      mgr_esc = AviatorReviewManager(
        params=esc_params,
        log_root=Path(tmp),
        cache_path=Path(tmp) / "esc_cache.json",
        history_path=Path(tmp) / "esc_history.jsonl",
        vehicle_detector=lambda _p: (True, "FORD_ESCAPE_MK4", True, None),
      )
      snap_esc = mgr_esc.snapshot(allow_auto_scan=False)
      self.assertTrue(snap_esc["isAviator"])
      self.assertFalse(snap_esc["isCd6"])
      self.assertEqual(snap_esc["platform"], "Ford CAN")
      self.assertEqual(snap_esc["controller"]["mode"], "Stratosphere Controller (20 Hz)")
      self.assertIn("20 Hz FOPDT Plant Inverse", snap_esc["controller"]["nextGenFeatures"])
      self.assertIn("Filtered Smith Predictor", snap_esc["controller"]["nextGenFeatures"])
      self.assertIn("Straightaway Anti-Hunt", snap_esc["controller"]["nextGenFeatures"])
      self.assertIn("Online Angle Auto-Tune", snap_esc["controller"]["nextGenFeatures"])
      self.assertNotIn("Verified Nexteer EPS Guards", snap_esc["controller"]["nextGenFeatures"])
      self.assertNotIn("c3 Clothoid FF", snap_esc["controller"]["nextGenFeatures"])
      self.assertTrue(snap_esc["autoLearnEnabled"])

      esc_params.put("FordPrefLateralControl", 2)
      snap_migrated = mgr_esc.snapshot(allow_auto_scan=False)
      self.assertEqual(snap_migrated["controller"]["mode"], "Stratosphere Controller (20 Hz)")
      self.assertFalse(snap_migrated["controller"]["curvatureMode"])
      self.assertTrue(snap_migrated["autoLearnEnabled"])

      # 3. Transit MK5 (LKA_STEERING) is strictly excluded by _detect_vehicle fallback and manager
      transit_params = _FakeParams({"IsOffroad": True, "SelectedVehicle": "FORD_TRANSIT_MK5"})
      is_angle, fp, _, _ = _detect_vehicle(transit_params)
      self.assertFalse(is_angle)
      self.assertEqual(fp, "FORD_TRANSIT_MK5")
      f150_fallback = _FakeParams({"IsOffroad": True, "SelectedVehicle": "Ford F-150 Lightning"})
      is_angle_l, fp_l, _, _ = _detect_vehicle(f150_fallback)
      self.assertTrue(is_angle_l)
      self.assertEqual(fp_l, "FORD_F_150_LIGHTNING_MK1")

  def test_slider_grid_snapping_and_reset_baseline(self):
    with tempfile.TemporaryDirectory() as tmp:
      params = _FakeParams({
        "IsOffroad": True,
        "FordPrefLateralControl": 3,
        "FordPrefSteerAngleCurvature": True,
        "LaneCentering": True,
        "LaneCenterOffset": 0.0,
        KEY_LOW_SPEED: 1.0,
        KEY_HIGH_SPEED: 1.0,
        KEY_HIGH_DAMPENING: 1.0,
        KEY_LANE_CHANGE: 1.0,
        KEY_LANE_STRENGTH: 1.50,
      })
      mgr = AviatorReviewManager(
        params=params,
        log_root=Path(tmp),
        cache_path=Path(tmp) / "cache.json",
        history_path=Path(tmp) / "history.jsonl",
        vehicle_detector=lambda _p: (True, AVIATOR_FINGERPRINT, True, None),
      )
      snap = mgr.snapshot(allow_auto_scan=False)
      self.assertTrue(snap["isAviator"])
      self.assertTrue(snap["allAtBaseline"])
      self.assertEqual([s["key"] for s in snap["sliders"]], list(AUTOTUNE_KEYS))

      # LaneCenteringStrength snaps to exact 0.015 grid (83% = 1.245)
      updated = mgr.set_slider(KEY_LANE_STRENGTH, 1.249)
      self.assertAlmostEqual(updated["updated"]["value"], 1.245, places=4)
      self.assertEqual(updated["updated"]["displayValue"], "83%")
      self.assertFalse(updated["allAtBaseline"])
      self.assertEqual(len(updated["history"]), 1)
      self.assertEqual(updated["history"][0]["source"], "manual")

      # Lane change snaps to 0.05 grid
      updated2 = mgr.set_slider(KEY_LANE_CHANGE, 1.13)
      self.assertAlmostEqual(updated2["updated"]["value"], 1.15, places=4)

      # Invalid key / value rejected
      with self.assertRaises(AviatorReviewError):
        mgr.set_slider("UnknownParam", 1.0)
      with self.assertRaises(AviatorReviewError):
        mgr.set_slider(KEY_LOW_SPEED, float("nan"))
      with self.assertRaises(AviatorReviewError):
        mgr.set_slider(KEY_LOW_SPEED, True)

      # Reset baseline restores all 5 keys cleanly
      reset = mgr.reset_baseline()
      self.assertTrue(reset["allAtBaseline"])
      for key, expected in AVIATOR_BASELINES.items():
        self.assertAlmostEqual(float(params.get(key)), expected, places=4)

  def test_analyze_route_segments_extracts_metrics_plots_and_history(self):
    with tempfile.TemporaryDirectory() as tmp:
      seg_file = Path(tmp) / "rlog.zst"
      seg_file.write_bytes(b"fake")
      events = _make_synthetic_segment_events()

      review = analyze_route_segments(
        "00000006--0a842f1747",
        [(0, seg_file)],
        events_loader=lambda _p: events,
      )
      self.assertEqual(review["routeId"], "00000006--0a842f1747")
      self.assertEqual(review["segmentsScanned"], 1)
      self.assertEqual(review["health"]["steerFaults"], 0)
      self.assertEqual(review["health"]["pandaFaults"], 0)
      self.assertEqual(review["health"]["lagAlerts"], 0)
      self.assertAlmostEqual(review["health"]["liveDelayS"], 0.40, places=2)

      # Delay-aligned curve tracking ratio should be close to 0.98 (98%)
      self.assertIsNotNone(review["curves"]["trackingPct"])
      self.assertGreater(review["curves"]["trackingPct"], 94.0)
      self.assertLess(review["curves"]["trackingPct"], 102.0)
      self.assertEqual(review["curves"]["verdict"], "On target")

      # All 3 buckets populated
      by_id = {b["id"]: b for b in review["curves"]["buckets"]}
      self.assertGreater(by_id["gentle"]["samples"], 50)
      self.assertGreater(by_id["medium"]["samples"], 50)
      self.assertGreater(by_id["sharp"]["samples"], 50)

      # Lane centering ~ +4.0 cm bias, 0 ping-pong
      self.assertAlmostEqual(review["laneCentering"]["biasCm"], 4.0, delta=0.5)
      self.assertEqual(review["laneCentering"]["pingPongEpisodes"], 0)

      # Both PlotGraph series populated with expected keys
      self.assertIsNotNone(review["curvatureSeries"])
      self.assertEqual(review["curvatureSeries"]["units"], "1/km")
      self.assertGreater(len(review["curvatureSeries"]["points"]), 20)
      self.assertIn("desired", review["curvatureSeries"]["points"][0])
      self.assertIn("actual", review["curvatureSeries"]["points"][0])

      self.assertIsNotNone(review["laneSeries"])
      self.assertEqual(review["laneSeries"]["units"], "cm")
      self.assertGreater(len(review["laneSeries"]["points"]), 10)
      self.assertIn("offsetCm", review["laneSeries"]["points"][0])

      # Both AutoTune persisted events parsed
      self.assertEqual(len(review["routeAdaptations"]), 2)
      self.assertEqual(review["routeAdaptations"][0]["key"], KEY_LOW_SPEED)
      self.assertEqual(review["routeAdaptations"][1]["key"], KEY_LANE_STRENGTH)

  def test_background_scan_populates_cache_and_merges_history(self):
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp) / "realdata"
      seg_dir = root / "00000006--0a842f1747--0"
      seg_dir.mkdir(parents=True)
      (seg_dir / "rlog.zst").write_bytes(b"fake")

      cache_path = Path(tmp) / "cache.json"
      history_path = Path(tmp) / "history.jsonl"
      params = _FakeParams({"IsOffroad": True, KEY_LOW_SPEED: 1.02})
      events = _make_synthetic_segment_events()

      mgr = AviatorReviewManager(
        params=params,
        log_root=root,
        cache_path=cache_path,
        history_path=history_path,
        events_loader=lambda _p: events,
        vehicle_detector=lambda _p: (True, AVIATOR_FINGERPRINT, True, None),
      )

      # First snapshot triggers background scan without blocking
      mgr.snapshot()
      deadline = time.monotonic() + 5.0
      while time.monotonic() < deadline:
        snap = mgr.snapshot(allow_auto_scan=False)
        if snap["review"] is not None and not snap["scan"]["active"]:
          break
        time.sleep(0.05)

      snap = mgr.snapshot(allow_auto_scan=False)
      self.assertIsNotNone(snap["review"])
      self.assertEqual(snap["review"]["routeId"], "00000006--0a842f1747")
      self.assertEqual(len(snap["history"]), 2)
      self.assertTrue(cache_path.is_file())

      # Adding a newer route preserves Drive 2 metrics under previousDrive for before/after comparison
      seg_dir2 = root / "00000007--bbbbbbbbbb--0"
      seg_dir2.mkdir(parents=True)
      f2 = seg_dir2 / "rlog.zst"
      f2.write_bytes(b"fake2")
      import os
      os.utime(f2, (time.time() + 100, time.time() + 100))

      mgr.trigger_refresh()
      deadline = time.monotonic() + 5.0
      while time.monotonic() < deadline:
        snap2 = mgr.snapshot(allow_auto_scan=False)
        if snap2["review"] and snap2["review"]["routeId"] == "00000007--bbbbbbbbbb" and not snap2["scan"]["active"]:
          break
        time.sleep(0.05)

      snap2 = mgr.snapshot(allow_auto_scan=False)
      self.assertEqual(snap2["review"]["routeId"], "00000007--bbbbbbbbbb")
      self.assertIn("previousDrive", snap2["review"])
      self.assertEqual(snap2["review"]["previousDrive"]["routeId"], "00000006--0a842f1747")
      self.assertIsNotNone(snap2["review"]["previousDrive"]["curveTrackingPct"])

  def test_plots_extract_solid_contiguous_window_without_gaps(self):
    """Plot series must never contain >1200 ms gaps (plots.js breaks polylines at >1500 ms)."""
    def make_choppy_spike_segment() -> list[_FakeEvent]:
      events: list[_FakeEvent] = []
      t0_ns = 2_000_000_000_000
      dt = 0.05
      events.append(_FakeEvent("lateralDelay", t0_ns, SimpleNamespace(lateralDelay=0.40)))
      for step in range(int(60.0 / dt)):
        t_s = step * dt
        t_ns = t0_ns + int(t_s * 1e9)
        # Frequent steeringPressed windows (creating 5+ second holes in clean stream) + single tight spike
        pressed = (7.0 <= t_s < 12.0) or (20.0 <= t_s < 28.0) or (36.0 <= t_s < 44.0)
        des = -0.020 if (45.0 <= t_s < 47.0) else 0.0012 * math.sin(0.25 * t_s)
        events.append(_FakeEvent("carState", t_ns, SimpleNamespace(
          vEgo=18.0, steeringPressed=pressed, steerFaultTemporary=False, steerFaultPermanent=False,
        )))
        events.append(_FakeEvent("carControl", t_ns, SimpleNamespace(latActive=True)))
        events.append(_FakeEvent("controlsState", t_ns, SimpleNamespace(
          desiredCurvature=des, curvature=0.95 * des,
        )))
        events.append(_FakeEvent("pandaStates", t_ns, [SimpleNamespace(faultStatus="none", faults=[])]))
        events.append(_FakeEvent("selfdriveState", t_ns, SimpleNamespace(alertText1="", alertText2="", alertType="")))
      return events

    with tempfile.TemporaryDirectory() as tmp:
      seg_choppy = Path(tmp) / "seg0.zst"
      seg_clean = Path(tmp) / "seg1.zst"
      seg_choppy.write_bytes(b"fake")
      seg_clean.write_bytes(b"fake")
      by_path = {
        seg_choppy: make_choppy_spike_segment(),
        seg_clean: _make_synthetic_segment_events(),
      }

      # 1. With both choppy-spike seg 0 and clean solid seg 1, clean seg 1 must win with zero gaps
      review = analyze_route_segments(
        "0000000a--6cceebcf41",
        [(0, seg_choppy), (1, seg_clean)],
        events_loader=lambda p: by_path[p],
      )
      curv = review["curvatureSeries"]
      self.assertIsNotNone(curv)
      self.assertEqual(curv["segment"], 1)
      pts = curv["points"]
      self.assertEqual(pts[0]["at"], 0)
      max_gap = max(pts[i]["at"] - pts[i - 1]["at"] for i in range(1, len(pts)))
      self.assertLessEqual(max_gap, 1200)

      # 2. Even if ONLY the choppy steeringPressed segment exists, active fallback renders a full solid line
      review_only_choppy = analyze_route_segments(
        "0000000a--6cceebcf41",
        [(0, seg_choppy)],
        events_loader=lambda p: by_path[p],
      )
      curv2 = review_only_choppy["curvatureSeries"]
      self.assertIsNotNone(curv2)
      self.assertGreaterEqual(curv2["durationS"], 45.0)
      pts2 = curv2["points"]
      self.assertEqual(pts2[0]["at"], 0)
      max_gap2 = max(pts2[i]["at"] - pts2[i - 1]["at"] for i in range(1, len(pts2)))
      self.assertLessEqual(max_gap2, 1200)

  def test_sharp_turns_exclude_ford_lkas_cap_and_driver_takeover_transients(self):
    """Turns beyond Ford's LKAS authority (>10 /km or >2.0 m/s^2) and driver takeovers must never score as understeer."""
    def make_segment(*, include_within_lkas_sharp: bool) -> list[_FakeEvent]:
      events: list[_FakeEvent] = []
      t0_ns = 3_000_000_000_000
      dt = 0.05
      delay_s = 0.40
      events.append(_FakeEvent("lateralDelay", t0_ns, SimpleNamespace(lateralDelay=delay_s)))
      for step in range(int(30.0 / dt)):
        t_s = step * dt
        t_ns = t0_ns + int(t_s * 1e9)
        v_ego = 12.0
        pressed = False
        torque = 0.0
        if include_within_lkas_sharp and 4.0 <= t_s < 10.0:
          # Within Ford LKAS envelope: 6.0 /km @ 12 m/s (0.86 m/s^2) tracked at 99%
          des = -0.0060
          act = 0.99 * des if t_s >= 4.0 + delay_s else 0.0
        elif include_within_lkas_sharp and 10.0 <= t_s < 10.0 + delay_s:
          # Physical 0.40 s EPS lag on corner exit (matches delayed command cleanly)
          des = 0.0
          act = 0.99 * (-0.0060)
        elif 12.0 <= t_s < 16.0:
          # Beyond Ford LKAS hardware cap: 14.0 /km @ 12 m/s (2.02 m/s^2), EPS physically caps at ~8.5 /km
          des = -0.0140
          act = -0.0085
        elif 18.0 <= t_s < 21.0:
          # Driver manual 90-deg turn takeover (steeringPressed=True)
          pressed = True
          torque = 2.5
          des = 0.0160
          act = 0.0160
        elif 21.0 <= t_s < 22.0:
          # Immediate post-override exit (<1.5 s settle): model still unwinding from 12 /km -> must NOT score
          des = 0.0100
          act = 0.0030
        else:
          des = 0.0
          act = 0.0
        events.append(_FakeEvent("carState", t_ns, SimpleNamespace(
          vEgo=v_ego, steeringPressed=pressed, steeringTorque=torque,
          steerFaultTemporary=False, steerFaultPermanent=False,
        )))
        events.append(_FakeEvent("carControl", t_ns, SimpleNamespace(latActive=True)))
        events.append(_FakeEvent("controlsState", t_ns, SimpleNamespace(
          desiredCurvature=des, curvature=act,
        )))
        events.append(_FakeEvent("pandaStates", t_ns, [SimpleNamespace(faultStatus="none", faults=[])]))
        events.append(_FakeEvent("selfdriveState", t_ns, SimpleNamespace(alertText1="", alertText2="", alertType="")))
      return events

    with tempfile.TemporaryDirectory() as tmp:
      seg_file = Path(tmp) / "rlog.zst"
      seg_file.write_bytes(b"fake")

      # 1. With clean 6.0 /km turn + beyond-LKAS 14.0 /km + driver takeover: sharp stays ~99% On target
      rev = analyze_route_segments(
        "0000001d--77f88434c5",
        [(0, seg_file)],
        events_loader=lambda _p: make_segment(include_within_lkas_sharp=True),
      )
      sharp = {b["id"]: b for b in rev["curves"]["buckets"]}["sharp"]
      self.assertEqual(sharp["verdict"], "On target")
      self.assertGreater(sharp["trackingPct"], 95.0)
      self.assertLess(sharp["trackingPct"], 103.0)
      self.assertGreater(sharp["lkasLimitedSamples"], 40)
      self.assertGreater(sharp["takeoverSamples"], 40)

      # 2. When ALL sharp turns exceeded LKAS limits or were driver takeovers: never blame understeer
      rev_cap = analyze_route_segments(
        "0000001a--5d1cc95008",
        [(0, seg_file)],
        events_loader=lambda _p: make_segment(include_within_lkas_sharp=False),
      )
      sharp_cap = {b["id"]: b for b in rev_cap["curves"]["buckets"]}["sharp"]
      self.assertEqual(sharp_cap["samples"], 0)
      self.assertIn(sharp_cap["verdict"], ("At LKAS limit", "Driver takeover"))
      self.assertNotEqual(sharp_cap["verdict"], "Slight understeer")

  def test_review_extracts_correlation_residual_lag_and_crown_free_hwy_straight(self):
    """Drive Review measures curve correlation, residual phase lag (ms), and crown-free highway straight gain."""
    events: list[_FakeEvent] = []
    t0_ns = 4_000_000_000_000
    dt = 0.05
    reported_delay = 0.30
    true_delay = 0.39  # +90 ms extra lag beyond liveDelay
    events.append(_FakeEvent("lateralDelay", t0_ns, SimpleNamespace(lateralDelay=reported_delay)))
    for step in range(int(36.0 / dt)):
      t_s = step * dt
      t_ns = t0_ns + int(t_s * 1e9)
      if t_s < 18.0:
        # 28 m/s highway straightaway with +0.00018 road crown DC bias and 1.00x AC steering response
        v_ego = 28.0
        des = 0.00018 + 0.00028 * math.sin(2.0 * math.pi * 0.20 * t_s)
        act = 0.00028 * math.sin(2.0 * math.pi * 0.20 * max(0.0, t_s - reported_delay))
      else:
        # 16 m/s sinusoidal S-curves with +90 ms extra lag beyond liveDelay
        v_ego = 16.0
        des = 0.0028 * math.sin(2.0 * math.pi * 0.22 * t_s)
        act = 0.98 * 0.0028 * math.sin(2.0 * math.pi * 0.22 * max(0.0, t_s - true_delay))
      events.append(_FakeEvent("carState", t_ns, SimpleNamespace(
        vEgo=v_ego, steeringPressed=False, steeringTorque=0.0,
        steerFaultTemporary=False, steerFaultPermanent=False,
      )))
      events.append(_FakeEvent("carControl", t_ns, SimpleNamespace(latActive=True)))
      events.append(_FakeEvent("controlsState", t_ns, SimpleNamespace(
        desiredCurvature=des, curvature=act,
      )))
      events.append(_FakeEvent("pandaStates", t_ns, [SimpleNamespace(faultStatus="none", faults=[])]))
      events.append(_FakeEvent("selfdriveState", t_ns, SimpleNamespace(alertText1="", alertText2="", alertType="")))

    with tempfile.TemporaryDirectory() as tmp:
      seg_file = Path(tmp) / "rlog.zst"
      seg_file.write_bytes(b"fake")
      rev = analyze_route_segments("0000001e--1122334455", [(0, seg_file)], events_loader=lambda _p: events)
      self.assertGreater(rev["curves"]["correlationPct"], 90.0)
      self.assertIsNotNone(rev["curves"]["residualLagMs"])
      self.assertAlmostEqual(rev["curves"]["residualLagMs"], 90, delta=25)
      hwy_st = rev["regimes"]["hwyStraight"]
      self.assertEqual(hwy_st["verdict"], "On target")
      self.assertAlmostEqual(hwy_st["trackingPct"], 100.0, delta=4.0)
      self.assertGreater(hwy_st["correlationPct"], 95.0)
      self.assertGreater(hwy_st["durationS"], 10.0)

  def test_stratosphere_telemetry_per_car_gating_weave_stop_signs_and_ff_lead(self):
    """Verify per-vehicle capability gating, FF lead >150ms, biased lane sway + weave, and vision stop signs."""
    with tempfile.TemporaryDirectory() as tmp:
      # 1. EV vs ICE vs non-Nexteer vs CD6 capability badges
      for fp, exp_cd6, exp_nexteer, exp_ev, exp_shift in (
        ("LINCOLN_AVIATOR_MK2", True, True, False, True),
        ("FORD_F_150_LIGHTNING_MK1", False, True, True, False),
        ("FORD_MUSTANG_MACH_E_MK1", False, False, True, False),
        ("FORD_EDGE_MK2", False, False, False, True),
      ):
        params = _FakeParams({
          "IsOffroad": True,
          "AlphaLongitudinalEnabled": True,
          "ForceStops": True,
          "CurveSpeedController": True,
        })
        mgr = AviatorReviewManager(
          params=params,
          log_root=Path(tmp),
          cache_path=Path(tmp) / f"{fp}.json",
          history_path=Path(tmp) / f"{fp}.jsonl",
          vehicle_detector=lambda _p, f=fp: (True, f, True, None),
        )
        snap = mgr.snapshot(allow_auto_scan=False)
        ctrl = snap["controller"]
        self.assertEqual(snap["isCd6"], exp_cd6, fp)
        self.assertEqual(ctrl["isNexteer"], exp_nexteer, fp)
        self.assertEqual(ctrl["isEv"], exp_ev, fp)
        self.assertTrue(ctrl["forceStops"], fp)
        self.assertTrue(ctrl["curveSpeed"], fp)
        self.assertIn("100 Hz FOPDT Plant Inverse" if exp_cd6 else "20 Hz FOPDT Plant Inverse", ctrl["nextGenFeatures"], fp)
        self.assertEqual("Verified Nexteer EPS Guards" in ctrl["nextGenFeatures"], exp_nexteer, fp)
        self.assertEqual("10-Speed Shift Guard" in ctrl["nextGenFeatures"], exp_shift, fp)

      # 2. Synthetic drive with: -180ms FF lead (effective 0.22s vs 0.40s plant), biased lane sway (+10cm +- 11cm),
      #    highway curvature weave (+-0.15 /km @ 28 m/s), and 2-frame confirmed vision stop sign @ 1.20 s cadence.
      events: list[_FakeEvent] = []
      t0_ns = 5_000_000_000_000
      dt = 0.05
      events.append(_FakeEvent("lateralDelay", t0_ns, SimpleNamespace(lateralDelay=0.40)))
      for step in range(int(40.0 / dt)):
        t_s = step * dt
        t_ns = t0_ns + int(t_s * 1e9)
        if t_s < 18.0:
          v_ego = 28.0
          # Highway straight with +-0.15 /km 0.20 Hz curvature weave & biased +10 cm +- 11 cm lane wave
          des = 0.00015 * math.sin(2.0 * math.pi * 0.20 * t_s)
          act = 0.00015 * math.sin(2.0 * math.pi * 0.20 * max(0.0, t_s - 0.22))
          offset_m = 0.10 + 0.11 * math.sin(2.0 * math.pi * 0.22 * t_s)
          ori_z = [0.0] * 15
        else:
          v_ego = 16.0
          # City curves with FOPDT FF lead: true lag 0.22s vs 0.40s liveDelay -> residualLagMs ~ -180 ms
          des = 0.0030 * math.sin(2.0 * math.pi * 0.20 * (t_s - 18.0))
          act = 1.00 * 0.0030 * math.sin(2.0 * math.pi * 0.20 * max(0.0, (t_s - 18.0) - 0.22))
          offset_m = 0.0
          ori_z = [des * v_ego] * 15
        events.append(_FakeEvent("carState", t_ns, SimpleNamespace(
          vEgo=v_ego, steeringPressed=False, steeringTorque=0.0,
          steerFaultTemporary=False, steerFaultPermanent=False,
        )))
        events.append(_FakeEvent("carControl", t_ns, SimpleNamespace(latActive=True, longActive=True)))
        events.append(_FakeEvent("controlsState", t_ns, SimpleNamespace(
          desiredCurvature=des, curvature=act,
        )))
        events.append(_FakeEvent("modelV2", t_ns, SimpleNamespace(
          orientationRate=SimpleNamespace(z=ori_z),
          laneLineProbs=[0.0, 0.9, 0.9, 0.0],
          laneLines=[
            SimpleNamespace(y=[0.0]),
            SimpleNamespace(y=[1.8 + offset_m]),
            SimpleNamespace(y=[-1.8 + offset_m]),
            SimpleNamespace(y=[0.0]),
          ],
        )))
        events.append(_FakeEvent("pandaStates", t_ns, [SimpleNamespace(faultStatus="none", faults=[])]))
        events.append(_FakeEvent("selfdriveState", t_ns, SimpleNamespace(alertText1="", alertText2="", alertType="")))
        # Two stop-sign vision observations spaced 1.20 s apart (< 1.50 s STOP_MAX_AGE_NS -> confirmed!)
        if step in (100, 124):
          fid = 10 if step == 100 else 34
          events.append(_FakeEvent("slcVisionObservation", t_ns, SimpleNamespace(
            vision=SimpleNamespace(stopSigns=SimpleNamespace(
              status="valid", frameId=fid, observedMonoTime=t_ns,
              detections=[SimpleNamespace(confidence=0.82)],
            )),
          )))
        if step == 130:
          events.append(_FakeEvent("starpilotLongitudinalPlan", t_ns, SimpleNamespace(
            forceStopBraking=True, forceStopHolding=False,
          )))
          events.append(_FakeEvent("longitudinalPlan", t_ns, SimpleNamespace(
            aTarget=-1.8, shouldStop=True, longitudinalPlanSource="cruise", fcw=False,
          )))
        elif step == 140:
          events.append(_FakeEvent("starpilotLongitudinalPlan", t_ns, SimpleNamespace(
            forceStopBraking=False, forceStopHolding=True,
          )))

      seg_file = Path(tmp) / "rlog.zst"
      seg_file.write_bytes(b"fake")
      rev = analyze_route_segments(
        "00000024--abcdef1234",
        [(0, seg_file)],
        events_loader=lambda _p: events,
        vehicle_fp="FORD_MUSTANG_MACH_E_MK1",
      )
      # Residual lag sweep goes past -150ms to capture -180ms FF lead cleanly!
      self.assertLess(rev["health"]["residualLagMs"], -155)
      self.assertAlmostEqual(rev["health"]["effectiveDelayS"], 0.22, delta=0.03)
      self.assertAlmostEqual(rev["curvatureSeries"]["alignedDelayS"], rev["health"]["effectiveDelayS"], delta=0.01)
      # Both biased lane sway AND straightaway curvature weave detected!
      self.assertGreaterEqual(rev["laneCentering"]["lanePingPongEpisodes"], 1)
      self.assertGreaterEqual(rev["laneCentering"]["curvatureWeaveEpisodes"], 1)
      self.assertGreaterEqual(rev["laneCentering"]["pingPongEpisodes"], 2)
      # Stop-sign vision confirmation & ForceStop counts tracked without false phantom brake!
      self.assertEqual(rev["stopSigns"]["visionDetections"], 2)
      self.assertEqual(rev["stopSigns"]["visionConfirmations"], 1)
      self.assertAlmostEqual(rev["stopSigns"]["visionCadenceMs"], 1200, delta=25)
      self.assertEqual(rev["stopSigns"]["forceStopBrakingCount"], 1)
      self.assertEqual(rev["stopSigns"]["forceStopHoldCount"], 1)
      self.assertFalse(any(e["kind"] == "phantom_brake_candidate" for e in rev["longitudinalEvents"]))
      # Non-CD6 Mach-E regime range labels reflect non-CD6 thresholds!
      self.assertIn("2.2 /km", rev["regimes"]["cityCurve"]["range"])
      self.assertIn("1.5 /km", rev["regimes"]["hwyCurve"]["range"])
      self.assertIn("0.42 /km", rev["regimes"]["hwyStraight"]["range"])

  def test_bluecruise_cluster_ui_gating_active_steer_faults_and_qlog_fallback(self):
    """Verify Show BlueCruise UI on Cluster API gating, active-only steer faults, and truncated-rlog qlog fallback."""
    from openpilot.starpilot.galaxy.aviator_review import AviatorReviewError

    with tempfile.TemporaryDirectory() as tmp:
      # 1. CAN-FD Lightning supports Show BlueCruise UI on Cluster; Classic CAN Aviator rejects it.
      for fp, supported in (("FORD_F_150_LIGHTNING_MK1", True), ("LINCOLN_NAVIGATOR_MK4", True), ("LINCOLN_AVIATOR_MK2", False)):
        params = _FakeParams({"IsOffroad": True})
        mgr = AviatorReviewManager(
          params=params,
          log_root=Path(tmp),
          cache_path=Path(tmp) / f"bc_{fp}.json",
          history_path=Path(tmp) / f"bc_{fp}.jsonl",
          vehicle_detector=lambda _p, f=fp: (True, f, True, None),
        )
        snap = mgr.snapshot(allow_auto_scan=False)
        self.assertEqual(snap["controller"]["blueCruiseClusterSupported"], supported, fp)
        self.assertFalse(snap["controller"]["blueCruiseClusterUi"], fp)
        if supported:
          updated = mgr.set_bluecruise_cluster_ui(True)
          self.assertTrue(updated["controller"]["blueCruiseClusterUi"])
          self.assertTrue(updated["updated"]["value"])
          off = mgr.set_bluecruise_cluster_ui(False)
          self.assertFalse(off["controller"]["blueCruiseClusterUi"])
        else:
          with self.assertRaises(AviatorReviewError):
            mgr.set_bluecruise_cluster_ui(True)

      # 2. Safe Mode blocks toggling BlueCruise cluster UI.
      safe_mgr = AviatorReviewManager(
        params=_FakeParams({"IsOffroad": True, "SafeMode": True}),
        log_root=Path(tmp),
        cache_path=Path(tmp) / "bc_safe.json",
        history_path=Path(tmp) / "bc_safe.jsonl",
        vehicle_detector=lambda _p: (True, "FORD_F_150_LIGHTNING_MK1", True, None),
      )
      with self.assertRaises(AviatorReviewError):
        safe_mgr.set_bluecruise_cluster_ui(True)

      # 3. Parked/startup steerFaultTemporary does not inflate steerFaultsWhileActive, while an active fault does;
      #    and a corrupt rlog.zst segment falls back automatically to sibling qlog.zst.
      seg0_dir = Path(tmp) / "seg0"
      seg1_dir = Path(tmp) / "seg1"
      seg0_dir.mkdir()
      seg1_dir.mkdir()
      seg0_rlog = seg0_dir / "rlog.zst"
      seg1_rlog = seg1_dir / "rlog.zst"
      seg1_qlog = seg1_dir / "qlog.zst"
      seg0_rlog.write_bytes(b"seg0")
      seg1_rlog.write_bytes(b"corrupt")
      seg1_qlog.write_bytes(b"qlog_ok")

      t0 = 1_000_000_000_000
      # Segment 0: parked/disengaged startup fault (latActive=False -> steerFaults=1, steerFaultsWhileActive=0)
      ev_seg0 = [
        _FakeEvent("carControl", t0, SimpleNamespace(latActive=False, longActive=False)),
        _FakeEvent("carState", t0 + 100_000_000, SimpleNamespace(
          vEgo=0.0, steeringPressed=False, steeringTorque=0.0,
          steerFaultTemporary=True, steerFaultPermanent=False,
        )),
        _FakeEvent("carState", t0 + 500_000_000, SimpleNamespace(
          vEgo=1.0, steeringPressed=False, steeringTorque=0.0,
          steerFaultTemporary=False, steerFaultPermanent=False,
        )),
      ]
      # Segment 1 (via qlog fallback): active steering fault -> steerFaultsWhileActive=1 + CAN-FD 0x3CC steCounts
      ev_seg1 = [
        _FakeEvent("sendcan", t0 + 10_000_000_000, [SimpleNamespace(address=0x3D6, src=0, dat=bytes([0x10, 0, 0x7D, 0x0F, 0xA0, 0, 0x80, 0]))]),
        _FakeEvent("carControl", t0 + 10_000_000_000, SimpleNamespace(latActive=True, longActive=False)),
        _FakeEvent("can", t0 + 10_050_000_000, [SimpleNamespace(address=0x3CC, src=0, dat=bytes([0, 0, 0x00, 0, 0x00, 0, 0, 0]))]),
        _FakeEvent("carState", t0 + 10_100_000_000, SimpleNamespace(
          vEgo=15.6, steeringPressed=False, steeringTorque=0.0,
          steerFaultTemporary=True, steerFaultPermanent=False,
        )),
      ]

      def loader(path: Path):
        if path == seg0_rlog:
          return ev_seg0
        if path == seg1_rlog:
          raise RuntimeError("incomplete or trailing zstd frame")
        if path == seg1_qlog:
          return ev_seg1
        raise AssertionError(path)

      rev = analyze_route_segments(
        "00000000--61949d9dc4",
        [(0, seg0_rlog), (1, seg1_rlog)],
        events_loader=loader,
        vehicle_fp="FORD_F_150_LIGHTNING_MK1",
      )
      self.assertEqual(rev["segmentsTotal"], 2)
      self.assertEqual(rev["segmentsScanned"], 2)
      self.assertEqual(rev["health"]["steerFaults"], 2)
      self.assertEqual(rev["health"]["steerFaultsWhileActive"], 1)
      can_ctrl = rev["plantSystemId"]["canControl"]
      self.assertEqual(can_ctrl["epsSteCounts"]["unavail"], 1)
      self.assertEqual(can_ctrl["epsUnavailWhileActive"], 1)

  def test_longitudinal_under_set_speed_summary_in_review(self):
    """Issue #16: analyze_route_segments summarizes longActiveS, experimentalModePct, sourceCounts, and under-set accel."""
    with tempfile.TemporaryDirectory() as tmp:
      seg_rlog = Path(tmp) / "rlog.zst"
      seg_rlog.write_bytes(b"fake")
      t0 = 2_000_000_000_000
      evs = []
      for i in range(40):  # 2.0 s @ 20 Hz, ego 15 m/s vs set 20 m/s (72 kph), no lead, e2e source
        t = t0 + i * 50_000_000
        evs.append(_FakeEvent("carControl", t, SimpleNamespace(latActive=True, longActive=True)))
        evs.append(_FakeEvent("selfdriveState", t, SimpleNamespace(
          alertText1="", alertText2="", alertType="", experimentalMode=True,
        )))
        evs.append(_FakeEvent("carState", t, SimpleNamespace(
          vEgo=15.0, aEgo=0.15, vCruise=72.0,
          steeringPressed=False, steerFaultTemporary=False, steerFaultPermanent=False,
          brakePressed=False, gasPressed=False,
        )))
        evs.append(_FakeEvent("controlsState", t, SimpleNamespace(desiredCurvature=0.0, curvature=0.0)))
        evs.append(_FakeEvent("longitudinalPlan", t, SimpleNamespace(
          aTarget=0.30, shouldStop=False, longitudinalPlanSource="e2e", allowThrottle=True, fcw=False,
        )))
      rev = analyze_route_segments(
        "00000032--b7b3542618",
        [(0, seg_rlog)],
        events_loader=lambda _p: evs,
        vehicle_fp="FORD_F_150_LIGHTNING_MK1",
      )
      ls = rev["longitudinal"]
      self.assertEqual(ls["planSamples"], 40)
      self.assertAlmostEqual(ls["experimentalModePct"], 100.0, places=1)
      self.assertAlmostEqual(ls["allowThrottleFalsePct"], 0.0, places=1)
      self.assertEqual(ls["sourceCounts"], {"e2e": 40})
      self.assertEqual(ls["underSetSamples"], 40)
      self.assertAlmostEqual(ls["underSetMeanATarget"], 0.30, places=2)
      self.assertAlmostEqual(ls["underSetMeanAEgo"], 0.15, places=2)

  def test_aol_drops_captured_on_cruise_cancel_and_brake_tap(self):
    """Issue #23: analyze_route_segments captures PII-free aolDrops snapshots when latActive drops with cruise available."""
    with tempfile.TemporaryDirectory() as tmp:
      seg_rlog = Path(tmp) / "rlog.zst"
      seg_rlog.write_bytes(b"fake")
      t0 = 3_000_000_000_000
      evs = [
        _FakeEvent("pandaStates", t0, [SimpleNamespace(controlsAllowed=True, faultStatus="none", faults=[])]),
        _FakeEvent("carState", t0, SimpleNamespace(
          vEgo=20.0, steeringPressed=False, steerFaultTemporary=False, steerFaultPermanent=False,
          brakePressed=False, gasPressed=False,
          cruiseState=SimpleNamespace(available=True, enabled=True),
          buttonEvents=[],
        )),
        _FakeEvent("aolAxisState", t0, SimpleNamespace(
          mode="combined", faultReason="", lateralActive=True, longitudinalActive=True, nativeAcknowledged=True,
        )),
        _FakeEvent("carControl", t0, SimpleNamespace(latActive=True, longActive=True)),
        # Cancel tap followed by unexpected latActive drop
        _FakeEvent("pandaStates", t0 + 1_000_000_000, [SimpleNamespace(controlsAllowed=False, faultStatus="none", faults=[])]),
        _FakeEvent("carState", t0 + 1_000_000_000, SimpleNamespace(
          vEgo=19.8, steeringPressed=False, steerFaultTemporary=False, steerFaultPermanent=False,
          brakePressed=False, gasPressed=False,
          cruiseState=SimpleNamespace(available=True, enabled=False),
          buttonEvents=[SimpleNamespace(type="cancel", pressed=True)],
        )),
        _FakeEvent("aolAxisState", t0 + 1_005_000_000, SimpleNamespace(
          mode="lateralOnly", faultReason="host_transport_unhealthy", lateralActive=False, longitudinalActive=False, nativeAcknowledged=False,
        )),
        _FakeEvent("onroadEvents", t0 + 1_005_000_000, [SimpleNamespace(name="pcmDisable")]),
        _FakeEvent("carControl", t0 + 1_010_000_000, SimpleNamespace(latActive=False, longActive=False)),
        # Normal main-off disengagement (cruiseState.available=False) should NOT be logged as an AOL drop
        _FakeEvent("carState", t0 + 3_000_000_000, SimpleNamespace(
          vEgo=18.0, steeringPressed=False, steerFaultTemporary=False, steerFaultPermanent=False,
          brakePressed=False, gasPressed=False,
          cruiseState=SimpleNamespace(available=True, enabled=False),
          buttonEvents=[],
        )),
        _FakeEvent("carControl", t0 + 3_000_000_000, SimpleNamespace(latActive=True, longActive=False)),
        _FakeEvent("carState", t0 + 4_000_000_000, SimpleNamespace(
          vEgo=18.0, steeringPressed=False, steerFaultTemporary=False, steerFaultPermanent=False,
          brakePressed=False, gasPressed=False,
          cruiseState=SimpleNamespace(available=False, enabled=False),
          buttonEvents=[],
        )),
        _FakeEvent("carControl", t0 + 4_010_000_000, SimpleNamespace(latActive=False, longActive=False)),
      ]
      rev = analyze_route_segments(
        "00000040--mache00001",
        [(2, seg_rlog)],
        events_loader=lambda _p: evs,
        vehicle_fp="FORD_MUSTANG_MACH_E_MK1",
      )
      self.assertIn("aolDrops", rev)
      self.assertEqual(len(rev["aolDrops"]), 1)
      drop = rev["aolDrops"][0]
      self.assertEqual(drop["seg"], 2)
      self.assertTrue(drop["longActiveBefore"])
      self.assertFalse(drop["longActiveAfter"])
      self.assertTrue(drop["cruiseAvail"])
      self.assertFalse(drop["cruiseEn"])
      self.assertEqual(drop["buttons"], ["cancel:1"])
      self.assertEqual(drop["events"], ["pcmDisable"])
      self.assertEqual(drop["axisMode"], "lateralOnly")
      self.assertEqual(drop["axisFault"], "host_transport_unhealthy")
      self.assertFalse(drop["pandaControls"])


if __name__ == "__main__":
  unittest.main()
