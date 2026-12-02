"""Unit tests for Stratosphere Give Feedback diagnostic collector, PII scrubber, and log packager."""
from __future__ import annotations

import gzip
import json
from pathlib import Path
import tempfile
import unittest

from openpilot.starpilot.galaxy.feedback import (
  FeedbackError,
  FeedbackManager,
  scrub_pii,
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

      # 1. Valid text crash log + binary core dump (core dump MUST be skipped!)
      (log_root / "crash" / "2026-12-02--00-53-38.log").write_text(
        "Traceback (most recent call last):\n  ValueError: bad reading for VIN 5LM5J7XC0LGL00001 at 10.0.0.154\n",
        encoding="utf-8",
      )
      (log_root / "crash" / "2026-12-02--00-53-38__usr_bin_python312").write_bytes(b"\x7fELF" + b"\x00" * 4096)

      # 2. Rotated JSON swaglog with both noise and interesting warning/autotune lines
      (swag_root / "swaglog.0000000001").write_text("\n".join([
        json.dumps({"created": 1764600000.0, "levelname": "INFO", "levelno": 20, "filename": "heartbeat.py", "msg": "routine ok"}),
        json.dumps({"created": 1764600005.0, "levelname": "WARNING", "levelno": 30, "filename": "card.py", "msg": "AviatorAutoTune persisted FordLowSpeedFactor_ang: 1 -> 1.02 (gain_ratio=0.92)"}),
        json.dumps({"created": 1764600010.0, "levelname": "ERROR", "levelno": 40, "filename": "pandad.py", "msg": "CAN fault near 192.168.1.55 for 5LM5J7XC0LGL00001"}),
      ]) + "\n", encoding="utf-8")

      # 3. Cached drive review + mount geometry (with VIN that MUST be stripped) + autotune history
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
      (storage / "mount_geometry.json").write_text(json.dumps({
        "vin": "5LM5J7XC0LGL00001",
        "camera_offset_m": -0.024,
        "radar_offset_m": 0.015,
        "radar_angle_deg": 0.12,
        "hood_length_m": 1.92,
        "converged": True,
        "samples": 1200,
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
        return {"ok": True, "issueNumber": 7, "issueUrl": "https://github.com/DuskyProjects/AviatorPilot/issues/7"}

      mgr = FeedbackManager(
        params=params,
        storage_root=storage,
        log_root=log_root,
        swaglog_root=swag_root,
        repo_root=root,
        relay_url="https://aviatorpilot-feedback.example.workers.dev/v1/feedback",
        http_post=fake_post,
      )

      # Context includes log stats and detects relay configured
      ctx = mgr.context()
      self.assertTrue(ctx["relayConfigured"])
      self.assertEqual(ctx["logStats"]["crashCount"], 1)
      self.assertEqual(ctx["logStats"]["swaglogLines"], 2)
      self.assertEqual(ctx["logStats"]["autotuneEvents"], 1)
      self.assertEqual(ctx["suggestedRouteId"], "0000000a--6cceebcf41")

      # Preview builds full Markdown with logs attached and ZERO PII
      prev = mgr.submit({
        "category": "steering",
        "severity": "minor",
        "title": "Slight understeer on tight highway ramp",
        "conditions": "45 mph cloverleaf, dry road",
        "description": "Car drifted 6 inches wide on a 45 mph cloverleaf. Ping @randomuser.",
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
      self.assertTrue(prev["githubNewIssueUrl"].startswith("https://github.com/DuskyProjects/AviatorPilot/issues/new?"))

      # Downloadable .json.gz archive is valid gzip JSON with zero PII
      fname, gz_bytes = mgr.download_bundle()
      self.assertTrue(fname.endswith(".json.gz"))
      bundle_text = gzip.decompress(gz_bytes).decode("utf-8")
      bundle_obj = json.loads(bundle_text)
      self.assertEqual(len(bundle_obj["crashLogs"]), 1)
      self.assertEqual(len(bundle_obj["swaglogTail"]), 2)
      self.assertNotIn("5LM5J7XC0LGL00001", bundle_text)
      self.assertNotIn("deadbeef12345678", bundle_text)

      # Relay submission posts sanitized payload and enforces 30 s cooldown
      res = mgr.submit({
        "category": "steering",
        "severity": "minor",
        "title": "Slight understeer on tight highway ramp",
        "description": "Car drifted 6 inches wide on a 45 mph cloverleaf.",
        "mode": "relay",
      })
      self.assertTrue(res["ok"])
      self.assertEqual(res["issueNumber"], 7)
      self.assertEqual(len(posted), 1)
      with self.assertRaises(FeedbackError):
        mgr.submit({
          "category": "steering",
          "severity": "minor",
          "title": "Immediate duplicate submit",
          "description": "Should be blocked by 30 second cooldown.",
          "mode": "relay",
        })


if __name__ == "__main__":
  unittest.main()
