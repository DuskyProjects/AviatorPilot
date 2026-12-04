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
      self.assertIn("Filtered Smith Predictor", snap["controller"]["nextGenFeatures"])
      self.assertIn("Model Preview FF", snap["controller"]["nextGenFeatures"])
      self.assertIn("0.20 Hz Anti-Hunt", snap["controller"]["nextGenFeatures"])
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
      self.assertIn("Filtered Smith Predictor", snap_esc["controller"]["nextGenFeatures"])
      self.assertIn("Model Preview FF", snap_esc["controller"]["nextGenFeatures"])
      self.assertIn("0.20 Hz Anti-Hunt", snap_esc["controller"]["nextGenFeatures"])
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


if __name__ == "__main__":
  unittest.main()
