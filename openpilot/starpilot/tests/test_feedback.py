"""Unit tests for Stratosphere Give Feedback diagnostic collector, drive picker, deep logs, PII scrubber, and offline outbox."""
from __future__ import annotations

import base64
import gzip
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
import zlib

from openpilot.starpilot.galaxy.feedback import (
  FeedbackError,
  FeedbackManager,
  scrub_pii,
)


class _Ev:
  def __init__(self, which_name, t_ns, payload):
    self._w = which_name
    self.logMonoTime = t_ns
    setattr(self, which_name, payload)

  def which(self):
    return self._w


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


class TestStratosphereFeedback(unittest.TestCase):
  def test_scrub_pii_strips_vin_tokens_ips_emails_and_dongle_ids(self):
    dirty = (
      "Car VIN 5LM5J7XC0LGL00001 on 10.0.0.154 (keep 127.0.0.1) "
      "email user@domain.com dongle_id=abcdef1234567890 "
      "ghp_abcdefghijklmnopqrstuvwxyz123456 Bearer=secret_token_999"
    )
    cleaned = scrub_pii(dirty, extra_redactions=("MY_CUSTOM_SERIAL_88",))
    self.assertNotIn("5LM5J7XC0LGL00001", cleaned)
    self.assertNotIn("10.0.0.154", cleaned)
    self.assertIn("127.0.0.1", cleaned)
    self.assertNotIn("user@domain.com", cleaned)
    self.assertNotIn("abcdef1234567890", cleaned)
    self.assertNotIn("ghp_abcdef", cleaned)
    self.assertNotIn("secret_token_999", cleaned)

  def test_context_preview_logs_bundle_and_relay_submission(self):
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      storage = root / "starpilot"
      log_root = root / "realdata"
      swag_root = root / "log"
      (log_root / "crash").mkdir(parents=True)
      storage.mkdir(parents=True)
      swag_root.mkdir(parents=True)

      # 1. Valid text crash logs (3 files -> 2 in issue body, 3 in extended comment) + binary core dump (skipped)
      for i in range(3):
        (log_root / "crash" / f"2026-12-02--00-5{i}-38.log").write_text(
          f"Traceback #{i}\n  ValueError: bad reading for VIN 5LM5J7XC0LGL00001 at 10.0.0.154\n",
          encoding="utf-8",
        )
      (log_root / "crash" / "2026-12-02--00-53-38__usr_bin_python312").write_bytes(b"\x7fELF" + b"\x00" * 4096)

      # 2. Rotated JSON swaglog with >35 interesting lines so extended comment triggers cleanly
      swag_lines = [
        json.dumps({"created": 1764600000.0, "levelname": "INFO", "levelno": 20, "filename": "heartbeat.py", "msg": "routine ok"}),
      ]
      for i in range(45):
        swag_lines.append(json.dumps({
          "created": 1764600005.0 + i,
          "levelname": "WARNING" if i % 2 == 0 else "ERROR",
          "levelno": 30 if i % 2 == 0 else 40,
          "filename": "card.py",
          "msg": f"AviatorAutoTune event #{i} near 192.168.1.55 for 5LM5J7XC0LGL00001",
        }))
      (swag_root / "swaglog.0000000001").write_text("\n".join(swag_lines) + "\n", encoding="utf-8")

      # 3. Closed route segment directories for Drive Picker (one rlog.zst, one qlog.zst)
      seg1 = log_root / "0000000b--aabbccdd11--0"
      seg1.mkdir(parents=True)
      (seg1 / "rlog.zst").write_bytes(b"fake")
      seg2 = log_root / "0000000a--6cceebcf41--0"
      seg2.mkdir(parents=True)
      (seg2 / "qlog.zst").write_bytes(b"fake")

      # 4. Cached drive review + mount geometry (with VIN that MUST be stripped) + autotune history
      (storage / "aviator-review-cache.json").write_text(json.dumps({
        "schemaVersion": 2,
        "routeId": "0000000a--6cceebcf41",
        "durationS": 612.0,
        "latActiveS": 540.0,
        "maxSpeedMph": 68.5,
        "health": {"steerFaults": 0, "pandaFaults": 0, "lagAlerts": 0, "liveDelayS": 0.42},
        "curves": {"trackingPct": 97.4, "rmseMrad": 0.21, "verdict": "On target", "buckets": []},
        "laneCentering": {"biasCm": 1.1, "stdCm": 7.5, "pingPongEpisodes": 0},
      }), encoding="utf-8")
      (storage / "aviator-autotune-history.jsonl").write_text(json.dumps({
        "ts": 1764600005.0,
        "key": "FordLowSpeedFactor_ang",
        "old": 1.0,
        "new": 1.02,
        "reason": "gain_ratio=0.92",
        "source": "auto",
      }) + "\n", encoding="utf-8")

      params = _FakeParams({
        "SelectedVehicle": "FORD_F_150_MK14",
        "GitBranch": "stable",
        "GitCommit": "c8ce1fc2f78470ccdb953e09c903888f971058ed",
        "DongleId": "deadbeef12345678",
        "LaneCentering": True,
        "LaneCenteringStrength": 1.20,
      })

      posted = []
      def fake_post(url, body_bytes):
        posted.append((url, json.loads(body_bytes.decode("utf-8"))))
        return {
          "ok": True,
          "issueNumber": 7,
          "issueUrl": "https://github.com/DuskyProjects/AviatorPilot/issues/7",
          "commentsPosted": 1,
        }

      mgr = FeedbackManager(
        params=params,
        storage_root=storage,
        log_root=log_root,
        swaglog_root=swag_root,
        repo_root=root,
        relay_url="https://aviatorpilot-feedback.example.workers.dev/v1/feedback",
        http_post=fake_post,
        events_loader=lambda _path: [],
      )
      try:
        # Context includes log stats, recent drives picker, real mount calibration, and outbox
        ctx = mgr.context()
        self.assertTrue(ctx["relayConfigured"])
        self.assertEqual(ctx["logStats"]["crashCount"], 2)
        self.assertEqual(ctx["logStats"]["swaglogLines"], 45)
        self.assertEqual(ctx["logStats"]["autotuneEvents"], 1)
        self.assertEqual(ctx["suggestedRouteId"], "0000000a--6cceebcf41")
        self.assertEqual(len(ctx["recentDrives"]), 2)
        self.assertEqual(ctx["outbox"]["queued"], [])
        self.assertNotIn("mountCalibration", ctx["tuning"])

        # Preview builds full Markdown + extended log comment + phone relay URL with ZERO PII
        prev = mgr.submit({
          "category": "steering",
          "severity": "minor",
          "title": "Slight understeer on tight highway ramp",
          "conditions": "45 mph cloverleaf, dry road",
          "description": "Car drifted 6 inches wide on a 45 mph cloverleaf. Ping @randomuser.",
          "selectedDriveId": "0000000b--aabbccdd11",
          "includeDiagnostics": True,
          "includeFirmware": True,
          "includeDriveSummary": True,
          "includeLogs": True,
          "mode": "preview",
        })
        self.assertTrue(prev["ok"])
        md = prev["markdown"]
        self.assertIn("Recent Crash Logs", md)
        self.assertIn("Sanitized System &amp; Control Log Tail", md)
        self.assertIn("Recent Auto-Tune History", md)
        self.assertIn("Latest Drive Telemetry Summary", md)
        self.assertIn("`@randomuser`", md)
        self.assertNotIn("5LM5J7XC0LGL00001", md)
        self.assertNotIn("10.0.0.154", md)
        self.assertNotIn("192.168.1.55", md)
        self.assertNotIn("deadbeef12345678", md)
        self.assertEqual(len(prev["extraComments"]), 1)
        self.assertIn("Extended System &amp; Control Log Tail", prev["extraComments"][0])
        self.assertNotIn("5LM5J7XC0LGL00001", prev["extraComments"][0])
        self.assertTrue(prev["githubNewIssueUrl"].startswith("https://github.com/DuskyProjects/AviatorPilot/issues/new?"))

        # Verify phone cellular relay URL decodes cleanly with deflate
        self.assertTrue(prev["phoneRelayUrl"].startswith("https://aviatorpilot-feedback.example.workers.dev/submit#p="))
        frag = prev["phoneRelayUrl"].split("#p=", 1)[1]
        padded = frag + "=" * ((4 - len(frag) % 4) % 4)
        decoded_phone = json.loads(zlib.decompress(base64.urlsafe_b64decode(padded)).decode("utf-8"))
        self.assertEqual(decoded_phone["version"], 1)
        self.assertTrue(decoded_phone["clientRequestId"].startswith("apfb_"))
        self.assertNotIn("5LM5J7XC0LGL00001", json.dumps(decoded_phone))

        # Downloadable .json.gz archive is valid gzip JSON with zero PII
        fname, gz_bytes = mgr.download_bundle(selected_drive_id="0000000b--aabbccdd11")
        self.assertTrue(fname.endswith(".json.gz"))
        bundle_text = gzip.decompress(gz_bytes).decode("utf-8")
        bundle_obj = json.loads(bundle_text)
        self.assertEqual(len(bundle_obj["crashLogs"]), 3)
        self.assertEqual(len(bundle_obj["swaglogTail"]), 45)
        self.assertNotIn("5LM5J7XC0LGL00001", bundle_text)
        self.assertNotIn("deadbeef12345678", bundle_text)

        # Relay submission posts sanitized payload + extraComments + clientRequestId and records delivered outbox
        res = mgr.submit({
          "category": "steering",
          "severity": "minor",
          "title": "Slight understeer on tight highway ramp",
          "description": "Car drifted 6 inches wide on a 45 mph cloverleaf.",
          "mode": "relay",
        })
        self.assertTrue(res["ok"])
        self.assertEqual(res["issueNumber"], 7)
        self.assertEqual(res["commentsPosted"], 1)
        self.assertEqual(len(posted), 1)
        self.assertTrue(posted[0][1]["clientRequestId"].startswith("apfb_"))
        self.assertEqual(len(posted[0][1]["extraComments"]), 1)
        self.assertEqual(len(res["outbox"]["delivered"]), 1)

        # 30s cooldown enforced after successful submit
        with self.assertRaises(FeedbackError):
          mgr.submit({
            "category": "steering",
            "severity": "minor",
            "title": "Immediate duplicate submit",
            "description": "Should be blocked by 30 second cooldown.",
            "mode": "relay",
          })
      finally:
        mgr.close()

  def test_offline_outbox_queues_persists_flushes_and_deletes(self):
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      storage = root / "starpilot"
      log_root = root / "realdata"
      swag_root = root / "log"
      storage.mkdir(parents=True)
      log_root.mkdir(parents=True)
      swag_root.mkdir(parents=True)

      params = _FakeParams({"SelectedVehicle": "LINCOLN_AVIATOR_MK2", "GitBranch": "stable"})
      state = {"online": False, "sent": []}

      def flaky_post(url, body_bytes):
        if not state["online"]:
          raise OSError("Network is unreachable")
        data = json.loads(body_bytes.decode("utf-8"))
        state["sent"].append(data)
        return {
          "ok": True,
          "issueNumber": 99,
          "issueUrl": "https://github.com/DuskyProjects/AviatorPilot/issues/99",
          "commentsPosted": 0,
        }

      mgr = FeedbackManager(
        params=params,
        storage_root=storage,
        log_root=log_root,
        swaglog_root=swag_root,
        repo_root=root,
        relay_url="https://aviatorpilot-feedback.example.workers.dev/v1/feedback",
        http_post=flaky_post,
        flush_interval_s=300.0,
      )
      try:
        # Submit while offline -> automatically queued with phoneRelayUrl!
        queued_res = mgr.submit({
          "category": "braking",
          "severity": "major",
          "title": "Braking started late approaching stopped traffic",
          "description": "Approaching a red light at 45 mph, braking engaged slightly later than expected.",
          "mode": "relay",
        })
        self.assertTrue(queued_res["ok"])
        self.assertTrue(queued_res["queued"])
        self.assertTrue(queued_res["phoneRelayUrl"].startswith("https://aviatorpilot-feedback.example.workers.dev/submit#p="))
        self.assertEqual(len(queued_res["outbox"]["queued"]), 1)

        # Persists across restart (fresh FeedbackManager instance reads same feedback-outbox.json)
        mgr2 = FeedbackManager(
          params=params,
          storage_root=storage,
          log_root=log_root,
          swaglog_root=swag_root,
          repo_root=root,
          relay_url="https://aviatorpilot-feedback.example.workers.dev/v1/feedback",
          http_post=flaky_post,
          flush_interval_s=300.0,
        )
        try:
          self.assertEqual(len(mgr2.context()["outbox"]["queued"]), 1)
          # Still offline -> flush keeps item queued
          still_off = mgr2.flush_outbox()
          self.assertEqual(still_off["deliveredCount"], 0)
          self.assertEqual(len(still_off["outbox"]["queued"]), 1)

          # Reconnect Wi-Fi -> flush delivers cleanly and moves to delivered history!
          state["online"] = True
          flushed = mgr2.flush_outbox()
          self.assertEqual(flushed["deliveredCount"], 1)
          self.assertEqual(flushed["outbox"]["queued"], [])
          self.assertEqual(flushed["outbox"]["delivered"][0]["issueNumber"], 99)
          self.assertEqual(len(state["sent"]), 1)

          # Delete queued item API works cleanly
          state["online"] = False
          q2 = mgr2.submit({
            "category": "model",
            "severity": "minor",
            "title": "Test queued item to delete cleanly",
            "description": "Verify removing a queued item from the outbox clears it from disk.",
            "mode": "relay",
          })
          self.assertEqual(len(q2["outbox"]["queued"]), 1)
          after_del = mgr2.delete_outbox_item(q2["queueId"])
          self.assertEqual(after_del["outbox"]["queued"], [])
        finally:
          mgr2.close()
      finally:
        mgr.close()

  def test_format_swaglog_line_extracts_typed_msg_and_levelnum(self):
    from openpilot.starpilot.galaxy.feedback import _format_swaglog_line
    typed_warn = json.dumps({
      "created": 1796260308.7,
      "level": "WARNING",
      "levelnum": 30,
      "filename": "radar_interface.py",
      "msg$s": "Ford radar bus silent for 5 s at 10.0.0.154",
    })
    ok, formatted = _format_swaglog_line(typed_warn, redactions=())
    self.assertTrue(ok)
    self.assertIn("WARNING radar_interface.py", formatted)
    self.assertIn("Ford radar bus silent for 5 s", formatted)
    self.assertNotIn("10.0.0.154", formatted)

    typed_err_info_only = json.dumps({
      "created": 1796260309.0,
      "level": "INFO",
      "levelnum": 40,
      "filename": "hotspot_daemon.py",
      "msg$s": "status write skipped",
    })
    ok2, formatted2 = _format_swaglog_line(typed_err_info_only, redactions=())
    self.assertTrue(ok2)
    self.assertIn("status write skipped", formatted2)

  def test_latest_drive_auto_analyzes_when_review_cache_missing(self):
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      storage = root / "starpilot"
      log_root = root / "realdata"
      swag_root = root / "log"
      storage.mkdir(parents=True)
      swag_root.mkdir(parents=True)
      seg = log_root / "00000009--fb8e49349e--0"
      seg.mkdir(parents=True)
      (seg / "rlog.zst").write_bytes(b"fake")

      params = _FakeParams({"SelectedVehicle": "FORD_MUSTANG_MACH_E_MK1", "GitBranch": "stable"})
      mgr = FeedbackManager(
        params=params,
        storage_root=storage,
        log_root=log_root,
        swaglog_root=swag_root,
        repo_root=root,
        events_loader=lambda _path: [],
      )
      try:
        ctx = mgr.context()
        self.assertTrue(ctx["hasLatestDrive"])
        self.assertEqual(ctx["suggestedRouteId"], "00000009--fb8e49349e")
        prev = mgr.submit({
          "category": "steering",
          "severity": "minor",
          "title": "Check automatic latest drive summary",
          "description": "Submitting with default latest drive and no cached review must still attach telemetry.",
          "selectedDriveId": "latest",
          "mode": "preview",
        })
        self.assertTrue(prev["ok"])
        self.assertIn("Latest Drive Telemetry Summary", prev["markdown"])
        self.assertIn('"source": "selected_route_analysis"', prev["markdown"])
      finally:
        mgr.close()

  def test_bookmarks_forcestop_timeline_and_duplicate_submit_dedup(self):
    def fake_events(_path):
      t0 = 1_000_000_000_000
      return [
        _Ev("carState", t0, SimpleNamespace(vEgo=15.0, steeringPressed=False, brakePressed=False, gasPressed=False,
                                            steerFaultTemporary=False, steerFaultPermanent=False)),
        _Ev("carControl", t0 + 10_000_000, SimpleNamespace(latActive=True, longActive=True)),
        _Ev("modelV2", t0 + 20_000_000, SimpleNamespace(
          position=SimpleNamespace(x=[0.0, 24.5]),
          action=SimpleNamespace(shouldStop=True),
          laneLineProbs=[0.0, 0.9, 0.9, 0.0],
          laneLines=[SimpleNamespace(y=[0.0]), SimpleNamespace(y=[-1.8]), SimpleNamespace(y=[1.8]), SimpleNamespace(y=[0.0])],
        )),
        _Ev("radarState", t0 + 30_000_000, SimpleNamespace(leadOne=SimpleNamespace(present=False))),
        _Ev("longitudinalPlan", t0 + 40_000_000, SimpleNamespace(
          aTarget=-1.85, shouldStop=True, longitudinalPlanSource="cruise", fcw=False,
        )),
        _Ev("starpilotLongitudinalPlan", t0 + 50_000_000, SimpleNamespace(
          forceStopBraking=True, forceStopHolding=False,
        )),
        _Ev("userBookmark", t0 + 60_000_000, SimpleNamespace()),
      ]

    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      storage = root / "starpilot"
      log_root = root / "realdata"
      swag_root = root / "log"
      storage.mkdir(parents=True)
      swag_root.mkdir(parents=True)
      seg = log_root / "00000022--d14b8878d2--21"
      seg.mkdir(parents=True)
      (seg / "rlog.zst").write_bytes(b"fake")

      posted = []
      def fake_post(url, body_bytes):
        posted.append(json.loads(body_bytes.decode("utf-8")))
        return {
          "ok": True,
          "issueNumber": 42,
          "issueUrl": "https://github.com/DuskyProjects/AviatorPilot/issues/42",
          "commentsPosted": 0,
        }

      mgr = FeedbackManager(
        params=_FakeParams({"SelectedVehicle": "FORD_MUSTANG_MACH_E_MK1", "GitBranch": "stable"}),
        storage_root=storage,
        log_root=log_root,
        swaglog_root=swag_root,
        repo_root=root,
        relay_url="https://aviatorpilot-feedback.example.workers.dev/v1/feedback",
        http_post=fake_post,
        events_loader=fake_events,
      )
      try:
        payload = {
          "category": "braking",
          "severity": "annoying",
          "title": "Phantom braking at unlit construction light",
          "description": "Stopped for an unpowered traffic light under construction.",
          "selectedDriveId": "00000022--d14b8878d2",
          "mode": "relay",
        }
        first = mgr.submit(payload)
        self.assertTrue(first["ok"])
        self.assertFalse(first.get("duplicate", False))
        self.assertEqual(first["issueNumber"], 42)
        self.assertIn("Drive Bookmarks &amp; Braking / ForceStop Timeline", first["markdown"])
        self.assertIn('"kind": "user_bookmark"', first["markdown"])
        self.assertIn('"kind": "phantom_brake_candidate"', first["markdown"])
        self.assertIn('"kind": "force_stop_braking"', first["markdown"])
        self.assertIn('"horizonM": 24.5', first["markdown"])
        self.assertEqual(len(posted), 1)

        # Even after 30 s cooldown expires (simulate by clearing monotonic timer), identical payload
        # within 10 min returns existing Issue #42 cleanly instead of opening duplicate Issue #43.
        mgr._last_relay_submit_t = 0.0
        second = mgr.submit(payload)
        self.assertTrue(second["ok"])
        self.assertTrue(second["duplicate"])
        self.assertEqual(second["issueNumber"], 42)
        self.assertEqual(second["issueUrl"], "https://github.com/DuskyProjects/AviatorPilot/issues/42")
        self.assertEqual(len(posted), 1)
      finally:
        mgr.close()

  def test_prioritizes_preserved_and_recent_segments_before_seg0_and_reports_cluster_ui(self):
    """Issue #7 regression: preserved/bookmarked and newest segments scan ahead of Seg 0, reporting totals & cluster UI."""
    from unittest import mock
    from openpilot.starpilot.galaxy.feedback import _prioritize_feedback_segments

    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      storage = root / "starpilot"
      logs = root / "realdata"
      swag = root / "log"
      storage.mkdir()
      logs.mkdir()
      swag.mkdir()

      route = "00000000--61949d9dc4"
      seg_rows = []
      for seg_num in range(6):
        sdir = logs / f"{route}--{seg_num}"
        sdir.mkdir()
        rlog = sdir / "rlog.zst"
        rlog.write_bytes(b"fake")
        seg_rows.append((seg_num, rlog, 1700000000.0 + seg_num * 60.0))

      # Mark segment 3 as preserved (bookmarked) -> must be scanned FIRST, followed by 5, 4, 2, 1, and 0 last.
      with mock.patch("openpilot.starpilot.galaxy.feedback._is_preserved_segment",
                      side_effect=lambda p: p.name.endswith("--3")):
        ordered = _prioritize_feedback_segments(seg_rows)
      self.assertEqual([num for num, _ in ordered], [3, 5, 4, 2, 1, 0])

      # Verify feedback submission includes segmentsTotal, steerFaultsWhileActive, and blueCruiseClusterUi.
      scan_order: list[int] = []
      t0 = 2_000_000_000_000

      def fake_loader(path: Path):
        num = int(path.parent.name.rsplit("--", 1)[1])
        scan_order.append(num)
        t_seg = t0 + num * 60_000_000_000
        evs = [
          _Ev("carControl", t_seg, SimpleNamespace(latActive=(num == 3), longActive=False)),
          _Ev("carState", t_seg + 100_000_000, SimpleNamespace(
            vEgo=15.6 if num == 3 else 0.0, steeringPressed=False, steeringTorque=0.0,
            steerFaultTemporary=(num == 0), steerFaultPermanent=False,
          )),
          _Ev("controlsState", t_seg + 200_000_000, SimpleNamespace(desiredCurvature=0.0, curvature=0.0)),
        ]
        if num == 3:
          evs.append(_Ev("userBookmark", t_seg + 150_000_000, SimpleNamespace()))
          evs.append(_Ev("modelV2", t_seg + 250_000_000, SimpleNamespace(
            laneLineProbs=[0.0, 0.9, 0.9, 0.0],
            laneLines=[SimpleNamespace(y=[0.0]), SimpleNamespace(y=[-1.0]), SimpleNamespace(y=[2.6]), SimpleNamespace(y=[0.0])],
            position=SimpleNamespace(x=[0.0, 40.0]),
            action=SimpleNamespace(shouldStop=False),
          )))
        return evs

      params = _FakeParams({
        "CarModel": "FORD_F_150_LIGHTNING_MK1",
        "GitBranch": "stable",
        "GitCommit": "deadbeef12",
        "FordHandsFreeCluster": True,
        "AlwaysOnLateral": True,
        "LaneCentering": True,
      })
      fake_cp = SimpleNamespace(
        carFingerprint="FORD_F_150_LIGHTNING_MK1",
        brand="ford",
        steerControlType="angle",
        lateralTuning=SimpleNamespace(which=lambda: "pid"),
        openpilotLongitudinalControl=False,
        radarUnavailable=False,
        flags=3,
        mass=3084.0,
        wheelbase=3.70,
        steerRatio=16.9,
        steerActuatorDelay=0.22,
        carFw=[],
      )
      mgr = FeedbackManager(
        params=params,
        storage_root=storage,
        log_root=logs,
        swaglog_root=swag,
        relay_url="https://relay.example/v1/feedback",
        events_loader=fake_loader,
      )
      try:
        with (
          mock.patch("openpilot.starpilot.galaxy.feedback._read_car_params", return_value=(fake_cp, None)),
          mock.patch("openpilot.starpilot.galaxy.feedback._is_preserved_segment",
                     side_effect=lambda p: p.name.endswith("--3")),
        ):
          prev = mgr.submit({
            "category": "steering",
            "severity": "annoying",
            "title": "Test Lightning bookmark prioritization",
            "description": "Verify preserved segment scans first and BlueCruise UI flag is logged.",
            "selectedDriveId": route,
            "mode": "preview",
          })
        self.assertEqual(scan_order[0], 3)
        self.assertEqual(scan_order[-1], 0)
        self.assertIn('"segmentsTotal": 6', prev["markdown"])
        self.assertIn('"steerFaultsWhileActive": 0', prev["markdown"])
        self.assertIn('"blueCruiseClusterUi": true', prev["markdown"])
        self.assertIn('"kind": "user_bookmark"', prev["markdown"])
        self.assertIn('"kind": "lane_drift"', prev["markdown"])
      finally:
        mgr.close()

  def test_issue14_long_route_prioritization_samples_mid_route_highway_segments(self):
    """Issue #14: 70-segment highway drive must sample mid-route anchors right after bookmarks + newest seg."""
    from unittest import mock
    from openpilot.starpilot.galaxy.feedback import _prioritize_feedback_segments

    seg_rows = [(i, Path(f"/tmp/route--{i}/rlog.zst"), 1700000000.0 + i * 60.0) for i in range(70)]
    with mock.patch("openpilot.starpilot.galaxy.feedback._is_preserved_segment", return_value=False):
      ordered = [num for num, _ in _prioritize_feedback_segments(seg_rows)]
    self.assertEqual(len(ordered), 70)
    self.assertEqual(ordered[0], 69)  # newest segment first
    self.assertEqual(ordered[-1], 0)  # seg 0 last
    # Top 4 scanned segments must span the route (e.g. 69, ~35, ~52, ~18) instead of 69, 68, 67, 66!
    self.assertTrue(any(25 <= n <= 45 for n in ordered[:4]), f"Expected mid-route segment in top 4: {ordered[:6]}")
    self.assertTrue(any(45 < n <= 60 for n in ordered[:4]), f"Expected 3/4-route segment in top 4: {ordered[:6]}")

  def test_issue16_feedback_logs_longitudinal_settings_and_drive_summary(self):
    """Issue #16: Give Feedback logs ExperimentalMode, ConvergeToSetSpeed, CSC, Personality, and longitudinal drive stats."""
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      storage = root / "starpilot"
      logs = root / "realdata"
      swag = root / "log"
      storage.mkdir()
      logs.mkdir()
      swag.mkdir()
      (storage / "aviator-review-cache.json").write_text(json.dumps({
        "schemaVersion": 6,
        "routeId": "00000032--b7b3542618",
        "durationS": 180.0,
        "latActiveS": 160.0,
        "maxSpeedMph": 45.0,
        "health": {"steerFaults": 0, "pandaFaults": 0, "lagAlerts": 0, "liveDelayS": 0.25},
        "curves": {"trackingPct": 98.0, "rmseMrad": 0.2, "verdict": "On target", "buckets": []},
        "laneCentering": {"biasCm": 0.5, "stdCm": 6.0, "pingPongEpisodes": 0},
        "longitudinal": {
          "longActiveS": 150.0,
          "planSamples": 3000,
          "experimentalModePct": 100.0,
          "allowThrottleFalsePct": 0.0,
          "sourceCounts": {"e2e": 2850, "cruise": 150},
          "underSetSamples": 170,
          "underSetMeanATarget": 0.28,
          "underSetMeanAEgo": 0.14,
        },
      }), encoding="utf-8")
      params = _FakeParams({
        "SelectedVehicle": "FORD_F_150_LIGHTNING_MK1",
        "ExperimentalMode": True,
        "ConvergeToSetSpeed": True,
        "CurveSpeedController": True,
        "SpeedLimitController": False,
        "ShowSpeedLimits": True,
        "LongitudinalPersonality": "0",
        "LaneChangePreferences": json.dumps({
          "version": 7,
          "enabled": True,
          "minimumSpeedMps": 2.2352,
          "onePerSignal": True,
          "autoLaneChange": True,
          "autoDelayS": 1.0,
          "minimumLaneWidthM": 2.7432,
          "closeGap": True,
          "closeGapSeconds": 0.75,
          "durationS": 3.8333333333,
          "turnSignalGuidance": True,
          "autoRequiresCruise": False,
        }).encode("utf-8"),
      })
      mgr = FeedbackManager(
        params=params,
        storage_root=storage,
        log_root=logs,
        swaglog_root=swag,
        relay_url="https://relay.example/v1/feedback",
        events_loader=lambda _p: [],
      )
      try:
        ctx = mgr.context()
        self.assertTrue(ctx["tuning"]["experimentalMode"])
        self.assertTrue(ctx["tuning"]["convergeToSetSpeed"])
        self.assertTrue(ctx["tuning"]["curveSpeedController"])
        self.assertFalse(ctx["tuning"]["speedLimitController"])
        self.assertTrue(ctx["tuning"]["showSpeedLimits"])
        self.assertEqual(ctx["tuning"]["longitudinalPersonality"], "aggressive")
        lc = ctx["tuning"]["laneChangePreferences"]
        self.assertTrue(lc["autoLaneChange"])
        self.assertFalse(lc["autoRequiresCruise"])
        self.assertAlmostEqual(lc["durationS"], 3.83, places=2)
        prev = mgr.submit({
          "category": "braking",
          "severity": "annoying",
          "title": "Lightning longitudinal set speed telemetry check",
          "description": "Verify experimental mode, converge flag, and under-set-speed telemetry appear.",
          "mode": "preview",
        })
        self.assertIn('"convergeToSetSpeed": true', prev["markdown"])
        self.assertIn('"experimentalMode": true', prev["markdown"])
        self.assertIn('"speedLimitController": false', prev["markdown"])
        self.assertIn('"autoLaneChange": true', prev["markdown"])
        self.assertIn('"autoRequiresCruise": false', prev["markdown"])
        self.assertIn('"longitudinalPersonality": "aggressive"', prev["markdown"])
        self.assertIn('"underSetSamples": 170', prev["markdown"])
        self.assertIn('"underSetMeanATarget": 0.28', prev["markdown"])
      finally:
        mgr.close()

  def test_issue23_feedback_includes_aol_drops_in_timeline(self):
    """Issue #23: Give Feedback includes PII-free aolDrops snapshots in the Drive Timeline markdown."""
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      storage = root / "starpilot"
      logs = root / "realdata"
      swag = root / "log"
      storage.mkdir()
      logs.mkdir()
      swag.mkdir()
      (storage / "aviator-review-cache.json").write_text(json.dumps({
        "schemaVersion": 6,
        "routeId": "00000040--mache00001",
        "durationS": 120.0,
        "latActiveS": 100.0,
        "maxSpeedMph": 55.0,
        "health": {"steerFaults": 0, "pandaFaults": 0, "lagAlerts": 0, "liveDelayS": 0.28},
        "curves": {"trackingPct": 98.5, "rmseMrad": 0.18, "verdict": "On target", "buckets": []},
        "laneCentering": {"biasCm": 0.4, "stdCm": 5.2, "pingPongEpisodes": 0},
        "aolDrops": [{
          "seg": 3,
          "atS": 14.2,
          "speedMph": 44.3,
          "longActiveBefore": True,
          "longActiveAfter": False,
          "cruiseAvail": True,
          "cruiseEn": False,
          "brake": False,
          "gas": False,
          "steerFault": False,
          "buttons": ["cancel:1"],
          "events": ["pcmDisable"],
          "axisMode": "lateralOnly",
          "axisFault": "host_transport_unhealthy",
          "axisLat": False,
          "axisLong": False,
          "axisAck": False,
          "pandaControls": False,
        }],
      }), encoding="utf-8")
      params = _FakeParams({"SelectedVehicle": "FORD_MUSTANG_MACH_E_MK1", "AlwaysOnLateral": True})
      mgr = FeedbackManager(
        params=params,
        storage_root=storage,
        log_root=logs,
        swaglog_root=swag,
        relay_url="https://relay.example/v1/feedback",
        events_loader=lambda _p: [],
      )
      try:
        prev = mgr.submit({
          "category": "steering",
          "severity": "annoying",
          "title": "AOL dropped on cruise cancel",
          "description": "Tapped cancel on Mach-E and AOL dropped unexpectedly.",
          "mode": "preview",
        })
        self.assertTrue(prev["ok"])
        self.assertIn("1 aol", prev["markdown"])
        self.assertIn('"aolDrops"', prev["markdown"])
        self.assertIn('"host_transport_unhealthy"', prev["markdown"])
      finally:
        mgr.close()

  def test_issue27_active_model_reads_receipt_or_preferences_never_bundled_default(self):
    """Issue #27: Give Feedback reports real active driving model (receipt / preferences / DEFAULT_SMALL), never 'bundled-default'."""
    from unittest import mock
    from openpilot.starpilot.galaxy.feedback import _collect_software_info

    params = _FakeParams({"GitBranch": "stable", "GitCommit": "b715cbabea"})
    with mock.patch("openpilot.starpilot.models.receipt.read_receipt",
                    return_value=SimpleNamespace(model_id="chronos")):
      info = _collect_software_info(params, Path("/tmp"))
    self.assertEqual(info["activeModel"], "chronos")

    with (
      mock.patch("openpilot.starpilot.models.receipt.read_receipt", return_value=None),
      mock.patch("openpilot.starpilot.models.manager.requested_runtime_id", return_value="chronos"),
      mock.patch("openpilot.selfdrive.modeld.helpers.chestnut_present", return_value=False),
    ):
      info2 = _collect_software_info(params, Path("/tmp"))
    self.assertEqual(info2["activeModel"], "chronos")


if __name__ == "__main__":
  unittest.main()
