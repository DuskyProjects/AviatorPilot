"""Stratosphere Give Feedback diagnostic collector, PII scrubber, and GitHub Issue relay client.

Design invariants:
- NEVER embeds GitHub logins, passwords, PATs, or GitHub App private keys.
- Automatically scrubs VINs, device serials, dongle IDs, GPS coordinates, IP addresses,
  emails, Wi-Fi credentials, and auth tokens before preview, download, or relay submission.
- Strictly reads only text crash logs (*.log / error.txt) and rotated JSON swaglogs with
  hard size caps — never touches multi-megabyte core dumps or raw video/rlog files.
- Keeps rendered Markdown strictly under GitHub's 65,536-character Issue body limit.
"""
from __future__ import annotations

import base64
from collections import deque
from dataclasses import dataclass
from datetime import UTC, datetime
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import re
import secrets
import subprocess
import threading
import time
from typing import Any
import urllib.error
import urllib.parse
import urllib.request
import zlib

from openpilot.starpilot.car.ford.aviator_autotune import (
  AUTOTUNE_KEYS,
  KEY_HIGH_DAMPENING,
  KEY_HIGH_SPEED,
  KEY_LANE_CHANGE,
  KEY_LANE_STRENGTH,
  KEY_LOW_SPEED,
  SPECS,
)
from openpilot.starpilot.galaxy.aviator_review import (
  CACHE_FILENAME as REVIEW_CACHE_FILENAME,
  FORD_ANGLE_FINGERPRINTS,
  FORD_CANFD_FINGERPRINTS,
  HISTORY_FILENAME as AUTOTUNE_HISTORY_FILENAME,
  _SEGMENT_RE,
  _read_bool_param,
  _read_float_param,
  _read_history_file,
  _resolve_controller,
  analyze_route_segments,
  format_slider_value,
)

GITHUB_REPO = "DuskyProjects/AviatorPilot"
GITHUB_NEW_ISSUE_BASE = f"https://github.com/{GITHUB_REPO}/issues/new"
# Public Cloudflare Worker relay URL (holds zero secrets on-device; GitHub App key lives only in Cloudflare Secrets).
# Override via AVIATOR_FEEDBACK_RELAY_URL for staging/testing.
DEFAULT_RELAY_URL = "https://aviatorpilot-feedback-relay.duskyprojects.workers.dev/v1/feedback"

CATEGORIES: dict[str, dict[str, str]] = {
  "steering": {"label": "Steering & Curves", "issueLabel": "category:steering"},
  "braking": {"label": "Braking & Gas", "issueLabel": "category:braking"},
  "lane-centering": {"label": "Lane Centering", "issueLabel": "category:lane-centering"},
  "model": {"label": "Driving Model", "issueLabel": "category:model"},
  "ui-stratosphere": {"label": "UI & Stratosphere", "issueLabel": "category:ui"},
  "bug": {"label": "Bug / Crash", "issueLabel": "category:bug"},
  "car-support": {"label": "Car / EPS Support", "issueLabel": "category:car-support"},
}

SEVERITIES: dict[str, dict[str, str]] = {
  "minor": {"label": "Minor tweak", "issueLabel": "severity:minor"},
  "annoying": {"label": "Annoying", "issueLabel": "severity:annoying"},
  "major": {"label": "Major issue", "issueLabel": "severity:major"},
  "safety": {"label": "Safety concern", "issueLabel": "severity:safety"},
}

PRIVACY_REDACTED: tuple[str, ...] = (
  "Vehicle VIN & partial VIN frames",
  "Device serial number & Dongle ID",
  "GPS coordinates, routes & location history",
  "Wi-Fi SSIDs, passwords & IP addresses",
  "Auth tokens, emails & personal files",
)

# Strictly allow non-identifying control/ADAS ECU firmware entries (never debug/APIM/VIN blocks).
ALLOWED_FW_ECUS = frozenset((
  "eps", "fwdRadar", "fwdCamera", "abs", "engine", "transmission", "shiftByWire", "adas", "vsa", "dsu", "srs",
))

MAX_TITLE_LEN = 120
MAX_DESCRIPTION_LEN = 3000
MAX_CONDITIONS_LEN = 400
MAX_ROUTE_ID_LEN = 80
MAX_MARKDOWN_LEN = 44_000
MAX_COMMENT_LEN = 44_000
MAX_URL_BODY_LEN = 5_500
MAX_PHONE_RELAY_FRAGMENT_LEN = 26_000
RELAY_COOLDOWN_S = 30.0
DUPLICATE_SUBMIT_WINDOW_S = 600.0  # 10 min dedup for identical report payloads
RELAY_TIMEOUT_S = 20.0
MAX_CRASH_FILE_BYTES = 256 * 1024
MAX_SWAGLOG_READ_BYTES = 512 * 1024
OUTBOX_FILENAME = "feedback-outbox.json"
MAX_OUTBOX_QUEUED = 5
MAX_OUTBOX_DELIVERED = 8
OUTBOX_FLUSH_INTERVAL_S = 60.0
MAX_RECENT_DRIVES = 12
DRIVE_ANALYSIS_DEADLINE_S = 10.0

_ROUTE_ID_RE = re.compile(r"^[A-Za-z0-9_|:-]{6,80}$")
# 17-char standard VIN (no I/O/Q, must include both letters and digits so pure words/numbers don't falsely match)
_VIN_RE = re.compile(r"\b(?=[A-HJ-NPR-Z0-9]{17}\b)(?=[A-HJ-NPR-Z0-9]*[A-HJ-NPR-Z])(?=[A-HJ-NPR-Z0-9]*[0-9])[A-HJ-NPR-Z0-9]{17}\b")
_SECRET_TOKEN_RE = re.compile(
  r"\b(?:gh[pousr]_[A-Za-z0-9_]{20,}|github_pat_[A-Za-z0-9_]{20,}|eyJ[A-Za-z0-9_-]{10,}\.[A-Za-z0-9_-]{10,}\.[A-Za-z0-9_-]{10,}|AIza[0-9A-Za-z_-]{30,})\b"
)
_BEARER_RE = re.compile(r"(?i)\b(Bearer|Authorization|Token|Password|Passphrase|Secret)\s*[:=]\s*[^\s,;\"']+")
_EMAIL_RE = re.compile(r"\b[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+\.[A-Za-z]{2,}\b")
_IPV4_RE = re.compile(r"\b(?!127\.0\.0\.1\b)(?:(?:25[0-5]|2[0-4]\d|1?\d?\d)\.){3}(?:25[0-5]|2[0-4]\d|1?\d?\d)\b")
_DONGLE_KV_RE = re.compile(r'(?i)("?(?:dongle_?id|serial|carVin|vin)"?\s*[:=]\s*"?)([A-Za-z0-9_-]{6,})("?)')
_SWAGLOG_KEYWORDS = (
  "aviatorautotune", "aviator", "bluepilot", "starpilot", "carinterface", "carcontroller",
  "fingerprint", "fault", "lagging", "mismatch", "pandad", "mount", "forcestop",
  "preserving", "bookmark", "calibration",
  "crash", "traceback", "exception", "error", "warning", "commissue", "steering",
)


class FeedbackError(ValueError):
  pass


class _RelayNetworkError(FeedbackError):
  """Transient offline/connectivity error that should queue into the on-device outbox."""
  pass


def scrub_pii(text: str, *, extra_redactions: tuple[str, ...] = ()) -> str:
  """Strip VINs, serials, dongle IDs, tokens, emails, and IP addresses from text."""
  if not text:
    return ""
  out = str(text)
  for secret in extra_redactions:
    if secret and len(secret) >= 6:
      out = out.replace(secret, "[REDACTED]")
  out = _DONGLE_KV_RE.sub(r"\1[REDACTED]\3", out)
  out = _SECRET_TOKEN_RE.sub("[REDACTED_TOKEN]", out)
  out = _BEARER_RE.sub(r"\1=[REDACTED]", out)
  out = _EMAIL_RE.sub("[REDACTED_EMAIL]", out)
  out = _IPV4_RE.sub("[REDACTED_IP]", out)
  out = _VIN_RE.sub("[REDACTED_VIN]", out)
  return out


def _neutralize_mentions(text: str) -> str:
  return re.sub(r"(^|[\s(])@([A-Za-z0-9](?:[A-Za-z0-9-]{0,38}))", r"\1`@\2`", text)


def _clean_fw_bytes(raw: bytes | str) -> str:
  if isinstance(raw, str):
    raw_bytes = raw.encode("utf-8", errors="ignore")
  else:
    raw_bytes = bytes(raw)
  stripped = raw_bytes.rstrip(b"\x00 ")
  if not stripped:
    return ""
  printable = all(32 <= b < 127 for b in stripped)
  if printable:
    return scrub_pii(stripped.decode("ascii", errors="ignore").strip()[:80])
  return "hex:" + stripped[:24].hex()


def _default_storage_root() -> Path:
  from openpilot.starpilot.storage import starpilot_storage_root
  return starpilot_storage_root()


def _default_log_root() -> Path:
  from openpilot.common.hardware.hw import Paths
  return Path(Paths.log_root())


def _default_swaglog_root() -> Path:
  from openpilot.common.hardware.hw import Paths
  return Path(Paths.swaglog_root())


def _default_repo_root() -> Path:
  return Path(__file__).resolve().parents[4]


def _read_text_param(params: Any, key: str, max_bytes: int = 128) -> str | None:
  try:
    raw = params.get(key)
    if raw is None:
      return None
    if isinstance(raw, bytes):
      text = raw[:max_bytes].decode("utf-8", errors="ignore").strip()
    else:
      text = str(raw)[:max_bytes].strip()
    return text or None
  except Exception:
    return None


def _read_car_params(params: Any) -> tuple[Any | None, str | None]:
  """Return (CarParams_or_None, vin_to_redact_or_None)."""
  try:
    from opendbc.car.structs import car
    from openpilot.starpilot.saved_source import read_saved
    from openpilot.starpilot.schema_cache import inspect_cache

    for key in ("CarParams", "CarParamsPersistent", "CarParamsCache"):
      raw, readable = read_saved(params, key, 1024 * 1024)
      if not readable or not raw:
        continue
      payload = inspect_cache(key, raw).payload if key != "CarParams" else raw
      if payload is None:
        payload = raw
      try:
        with car.CarParams.from_bytes(payload, traversal_limit_in_words=1024 * 1024 // 8) as cp:
          fp = str(cp.carFingerprint)
          if fp:
            vin = str(getattr(cp, "carVin", "") or "").strip()
            return cp, (vin if len(vin) >= 8 and set(vin) != {"0"} else None)
      except Exception:
        continue
  except Exception:
    pass
  return None, None


def _collect_vehicle_info(params: Any) -> tuple[dict[str, Any], list[dict[str, str]], tuple[str, ...]]:
  """Return (vehicle_summary, sanitized_ecu_fw, extra_secrets_to_redact)."""
  cp, vin = _read_car_params(params)
  redactions: list[str] = []
  if vin:
    redactions.append(vin)
  for sensitive_key in ("DongleId", "HardwareSerial", "GsmApn"):
    val = _read_text_param(params, sensitive_key)
    if val and len(val) >= 6:
      redactions.append(val)

  if cp is None:
    selected = (
      _read_text_param(params, "VehicleSelection")
      or _read_text_param(params, "SelectedVehicle")
      or _read_text_param(params, "CarModel")
      or "Unknown"
    )
    return {
      "fingerprint": scrub_pii(selected, extra_redactions=tuple(redactions)),
      "brand": "unknown",
      "steerControlType": "unknown",
      "lateralTuning": "unknown",
      "openpilotLongitudinalControl": None,
      "radarUnavailable": None,
      "flags": 0,
      "massKg": None,
      "wheelbaseM": None,
      "steerRatio": None,
      "steerActuatorDelayS": None,
    }, [], tuple(redactions)

  try:
    tuning_which = str(cp.lateralTuning.which())
  except Exception:
    tuning_which = "unknown"

  vehicle = {
    "fingerprint": str(cp.carFingerprint),
    "brand": str(cp.brand or "unknown"),
    "steerControlType": str(cp.steerControlType),
    "lateralTuning": tuning_which,
    "openpilotLongitudinalControl": bool(cp.openpilotLongitudinalControl),
    "radarUnavailable": bool(cp.radarUnavailable),
    "flags": int(cp.flags),
    "massKg": round(float(cp.mass), 1) if math.isfinite(float(cp.mass)) else None,
    "wheelbaseM": round(float(cp.wheelbase), 3) if math.isfinite(float(cp.wheelbase)) else None,
    "steerRatio": round(float(cp.steerRatio), 2) if math.isfinite(float(cp.steerRatio)) else None,
    "steerActuatorDelayS": round(float(cp.steerActuatorDelay), 3) if math.isfinite(float(cp.steerActuatorDelay)) else None,
  }

  ecu_fw: list[dict[str, str]] = []
  seen: set[tuple[str, str]] = set()
  try:
    for fw in cp.carFw:
      ecu = str(fw.ecu)
      if ecu not in ALLOWED_FW_ECUS:
        continue
      cleaned = _clean_fw_bytes(fw.fwVersion)
      if not cleaned or "[REDACTED" in cleaned:
        continue
      addr = f"0x{int(fw.address):X}" if int(fw.address) else ""
      sig = (ecu, cleaned)
      if sig in seen:
        continue
      seen.add(sig)
      ecu_fw.append({"ecu": ecu, "address": addr, "fw": cleaned})
      if len(ecu_fw) >= 24:
        break
  except Exception:
    pass

  return vehicle, ecu_fw, tuple(redactions)


def _collect_software_info(params: Any, repo_root: Path) -> dict[str, Any]:
  branch = _read_text_param(params, "GitBranch") or ""
  commit = _read_text_param(params, "GitCommit") or ""
  version = _read_text_param(params, "Version") or ""
  if not commit and (repo_root / ".git").exists():
    try:
      commit = subprocess.check_output(
        ["git", "--no-optional-locks", "-C", str(repo_root), "rev-parse", "--short=10", "HEAD"],
        text=True, timeout=3,
      ).strip()
    except Exception:
      pass
  if not branch and (repo_root / ".git").exists():
    try:
      branch = subprocess.check_output(
        ["git", "--no-optional-locks", "-C", str(repo_root), "rev-parse", "--abbrev-ref", "HEAD"],
        text=True, timeout=3,
      ).strip()
    except Exception:
      pass

  device_type = "unknown"
  os_version = "unknown"
  try:
    from openpilot.common.hardware import HARDWARE
    device_type = str(HARDWARE.get_device_type() or "unknown")
    os_version = str(HARDWARE.get_os_version() or "unknown")
  except Exception:
    pass

  active_model = "bundled-default"
  try:
    from openpilot.starpilot.models.receipt import read_receipt
    loaded_receipt = read_receipt()
    if loaded_receipt is not None and isinstance(loaded_receipt.model_id, str) and loaded_receipt.model_id:
      active_model = loaded_receipt.model_id
  except Exception:
    pass
  if active_model in ("bundled-default", "bundled-current"):
    try:
      from openpilot.selfdrive.modeld.helpers import chestnut_present
      from openpilot.starpilot.models.manager import requested_runtime_id
      req_id = requested_runtime_id(chestnut_present())
      if isinstance(req_id, str) and req_id:
        active_model = req_id
    except Exception:
      pass
  if active_model in ("bundled-default", "bundled-current"):
    try:
      from openpilot.starpilot.models.catalog import DEFAULT_SMALL
      if isinstance(DEFAULT_SMALL, str) and DEFAULT_SMALL:
        active_model = DEFAULT_SMALL
    except Exception:
      pass

  return {
    "version": version or "AviatorPilot",
    "branch": branch or "stable",
    "commit": commit[:10] if commit else "unknown",
    "deviceType": device_type,
    "osVersion": os_version,
    "activeModel": active_model,
  }


def _collect_tuning_info(params: Any, vehicle: dict[str, Any], storage_root: Path) -> dict[str, Any]:
  fp = str(vehicle.get("fingerprint") or "")
  is_ford_angle = fp in FORD_ANGLE_FINGERPRINTS
  lc_strength = _read_float_param(params, KEY_LANE_STRENGTH, 1.50)
  lc_e2e = _read_float_param(params, "LaneCenteringE2EAuthority", 0.35)
  lc_offset_cm = round(_read_float_param(params, "LaneCenterOffset", 0.0) * 100.0, 1)
  safe_mode = _read_bool_param(params, "SafeMode", False)
  auto_learn_enabled = (not safe_mode) and (not _read_bool_param(params, "ForceAutoTuneOff", False))
  if not safe_mode:
    try:
      cp_obj, _ = _read_car_params(params)
      if cp_obj is not None:
        from openpilot.starpilot.lateral.learning_preferences import read_preference as read_learning_pref
        pref = read_learning_pref(params, cp_obj)
        if pref.valid:
          auto_learn_enabled = bool(pref.enabled)
    except Exception:
      pass

  pers_raw = _read_text_param(params, "LongitudinalPersonality")
  personality = {"0": "aggressive", "1": "standard", "2": "relaxed"}.get(pers_raw or "", pers_raw or "standard")
  converge_on_disk = _read_bool_param(params, "ConvergeToSetSpeed", False)
  if hasattr(params, "get_param_path"):
    try:
      from openpilot.starpilot.saved_source import read_saved
      raw_conv, ok_conv = read_saved(params, "ConvergeToSetSpeed", 16)
      converge_on_disk = bool(ok_conv and raw_conv == b"1")
    except Exception:
      pass

  lc_policy_info: dict[str, Any] | None = None
  try:
    from openpilot.starpilot.lateral import lane_change_preferences as lc_prefs
    lc_policy = None
    if hasattr(params, "get_param_path"):
      saved_lc = lc_prefs.read_saved(params)
      if saved_lc.valid:
        lc_policy = saved_lc.policy
    else:
      raw_lc = params.get(lc_prefs.KEY)
      if isinstance(raw_lc, str):
        raw_lc = raw_lc.encode("utf-8")
      if isinstance(raw_lc, (bytes, bytearray)):
        lc_policy = lc_prefs.decode(bytes(raw_lc))
      elif raw_lc is None:
        lc_policy = lc_prefs.LaneChangePolicy()
    if lc_policy is not None:
      lc_policy_info = {
        "enabled": bool(lc_policy.enabled),
        "autoLaneChange": bool(lc_policy.auto_lane_change),
        "autoRequiresCruise": bool(lc_policy.auto_requires_cruise),
        "closeGap": bool(lc_policy.close_gap),
        "durationS": round(float(lc_policy.duration_s), 2),
        "minSpeedMph": round(float(lc_policy.minimum_speed_mps) * 2.23693629, 1),
        "minLaneWidthFt": round(float(lc_policy.minimum_lane_width_m) / 0.3048, 1),
      }
  except Exception:
    pass

  info: dict[str, Any] = {
    "laneCentering": _read_bool_param(params, "LaneCentering", False),
    "laneCenteringStrengthPct": round(lc_strength / 0.015),
    "laneCenteringE2ePct": round(lc_e2e * 100.0),
    "laneCenterOffsetCm": lc_offset_cm,
    "alwaysOnLateral": _read_bool_param(params, "AlwaysOnLateral", False),
    "forceStops": _read_bool_param(params, "ForceStops", False),
    "gentleCurveSlowdown": _read_bool_param(params, "GentleCurveSlowdown", False),
    "curveSpeedController": _read_bool_param(params, "CurveSpeedController", False),
    "speedLimitController": _read_bool_param(params, "SpeedLimitController", False),
    "showSpeedLimits": _read_bool_param(params, "ShowSpeedLimits", True),
    "fasterTakeoffs": _read_bool_param(params, "FasterLeadTakeoff", False),
    "coastDownhills": _read_bool_param(params, "CoastDownhills", False),
    "alphaLongitudinal": _read_bool_param(params, "AlphaLongitudinalEnabled", False),
    "experimentalMode": _read_bool_param(params, "ExperimentalMode", True),
    "convergeToSetSpeed": converge_on_disk,
    "longitudinalPersonality": personality,
    "autoLearnEnabled": auto_learn_enabled,
  }
  if lc_policy_info is not None:
    info["laneChangePreferences"] = lc_policy_info

  if is_ford_angle:
    from openpilot.starpilot.car.ford.angle_smoothing_prefs import read_angle_smoothing_prefs
    _, mode_label, is_curv = _resolve_controller(params, fp)
    info["fordControllerMode"] = mode_label
    info["fordCurvatureMode"] = is_curv
    info["steerAngleCurvature"] = _read_bool_param(params, "FordPrefSteerAngleCurvature", False)
    if fp in FORD_CANFD_FINGERPRINTS:
      info["blueCruiseClusterUi"] = _read_bool_param(params, "FordHandsFreeCluster", False)
    sm_en, sm_menu = read_angle_smoothing_prefs(storage_root)
    info["angleSmoothing"] = {"enabled": sm_en, "menu": sm_menu}
    info["fordAngleSliders"] = {
      key: format_slider_value(key, _read_float_param(params, key, SPECS[key].default))
      for key in (KEY_LOW_SPEED, KEY_HIGH_SPEED, KEY_HIGH_DAMPENING, KEY_LANE_CHANGE)
    }

  return info


def _summarize_review_dict(raw: dict[str, Any], *, source: str = "cached_latest") -> dict[str, Any]:
  health = raw.get("health") or {}
  curves = raw.get("curves") or {}
  lane = raw.get("laneCentering") or {}
  duration_s = float(raw.get("durationS") or 0.0)
  lat_active_s = float(raw.get("latActiveS") or 0.0)
  buckets = [
    {
      "label": b.get("label"),
      "trackingPct": b.get("trackingPct"),
      "rmseMrad": b.get("rmseMrad"),
      "samples": b.get("samples"),
      "verdict": b.get("verdict"),
      **({"correlationPct": b.get("correlationPct")} if b.get("correlationPct") is not None else {}),
      **({"lkasLimitedSamples": b.get("lkasLimitedSamples")} if b.get("lkasLimitedSamples") else {}),
      **({"takeoverSamples": b.get("takeoverSamples")} if b.get("takeoverSamples") else {}),
    }
    for b in (curves.get("buckets") or [])
    if isinstance(b, dict)
  ]
  bookmarks = [b for b in (raw.get("bookmarks") or []) if isinstance(b, dict)][:16]
  long_events = [e for e in (raw.get("longitudinalEvents") or []) if isinstance(e, dict)][:20]
  summary: dict[str, Any] = {
    "source": source,
    "durationS": round(duration_s, 1),
    "latActiveS": round(lat_active_s, 1),
    "engagedPct": round((lat_active_s / duration_s) * 100.0, 1) if duration_s > 0.0 else None,
    "maxSpeedMph": raw.get("maxSpeedMph"),
    "segmentsScanned": raw.get("segmentsScanned"),
    **({"segmentsTotal": raw.get("segmentsTotal")} if raw.get("segmentsTotal") is not None else {}),
    "curveTrackingPct": curves.get("trackingPct"),
    "curveRmseMrad": curves.get("rmseMrad"),
    "curveVerdict": curves.get("verdict"),
    "curveBuckets": buckets,
    "laneBiasCm": lane.get("biasCm"),
    "laneStdCm": lane.get("stdCm"),
    "pingPongEpisodes": lane.get("pingPongEpisodes"),
    "steerFaults": health.get("steerFaults"),
    **({"steerFaultsWhileActive": health.get("steerFaultsWhileActive")}
       if health.get("steerFaultsWhileActive") is not None else {}),
    "pandaFaults": health.get("pandaFaults"),
    "lagAlerts": health.get("lagAlerts"),
    "liveDelayS": health.get("liveDelayS"),
  }
  if health.get("effectiveDelayS") is not None:
    summary["effectiveDelayS"] = health.get("effectiveDelayS")
  if lane.get("lanePingPongEpisodes") is not None:
    summary["lanePingPongEpisodes"] = lane.get("lanePingPongEpisodes")
  if lane.get("curvatureWeaveEpisodes") is not None:
    summary["curvatureWeaveEpisodes"] = lane.get("curvatureWeaveEpisodes")
  if curves.get("correlationPct") is not None:
    summary["curveCorrelationPct"] = curves.get("correlationPct")
  if curves.get("residualLagMs") is not None:
    summary["residualLagMs"] = curves.get("residualLagMs")
  if isinstance(raw.get("stopSigns"), dict):
    summary["stopSigns"] = raw["stopSigns"]
  if "bookmarks" in raw:
    summary["bookmarks"] = bookmarks
  if "longitudinalEvents" in raw:
    summary["longitudinalEvents"] = long_events
  lat_events = [e for e in (raw.get("lateralEvents") or []) if isinstance(e, dict)][:20]
  if lat_events:
    summary["lateralEvents"] = lat_events
  aol_drops = [e for e in (raw.get("aolDrops") or []) if isinstance(e, dict)][:16]
  if aol_drops:
    summary["aolDrops"] = aol_drops
  if isinstance(raw.get("plantSystemId"), dict):
    summary["plantSystemId"] = raw["plantSystemId"]
  if isinstance(raw.get("longitudinal"), dict):
    summary["longitudinal"] = raw["longitudinal"]
  return summary


def _collect_latest_drive(storage_root: Path) -> tuple[dict[str, Any] | None, str | None]:
  """Return (sanitized_drive_summary, suggested_route_id) from cached drive review."""
  cache_path = storage_root / REVIEW_CACHE_FILENAME
  if not cache_path.is_file():
    return None, None
  try:
    raw = json.loads(cache_path.read_text(encoding="utf-8", errors="ignore"))
    if not isinstance(raw, dict):
      return None, None
    route_id = raw.get("routeId") if isinstance(raw.get("routeId"), str) else None
    return _summarize_review_dict(raw, source="cached_latest"), route_id
  except Exception:
    return None, None


def _scan_route_segments(log_root: Path) -> dict[str, list[tuple[int, Path, float]]]:
  """Scan closed route segments in log_root, preferring rlog.* and falling back to qlog.*."""
  routes: dict[str, list[tuple[int, Path, float]]] = {}
  if not log_root.is_dir():
    return routes
  try:
    with os.scandir(log_root) as entries:
      for entry in entries:
        if not entry.is_dir(follow_symlinks=False):
          continue
        match = _SEGMENT_RE.match(entry.name)
        if not match:
          continue
        seg_dir = Path(entry.path)
        locked = False
        rlog_path: Path | None = None
        rlog_mtime = 0.0
        qlog_path: Path | None = None
        qlog_mtime = 0.0
        try:
          with os.scandir(seg_dir) as files:
            for item in files:
              if item.name.endswith(".lock"):
                locked = True
                break
              if not item.is_file(follow_symlinks=False):
                continue
              if item.name in ("rlog.zst", "rlog.bz2"):
                rlog_path = Path(item.path)
                rlog_mtime = item.stat(follow_symlinks=False).st_mtime
              elif item.name in ("qlog.zst", "qlog.bz2"):
                qlog_path = Path(item.path)
                qlog_mtime = item.stat(follow_symlinks=False).st_mtime
        except OSError:
          continue
        chosen = rlog_path or qlog_path
        chosen_mtime = rlog_mtime if rlog_path is not None else qlog_mtime
        if locked or chosen is None:
          continue
        route_id = match.group("route")
        seg_num = int(match.group("num"))
        routes.setdefault(route_id, []).append((seg_num, chosen, chosen_mtime))
  except OSError:
    return {}
  return routes


def _list_recent_drives(
  log_root: Path,
  *,
  cached_route_id: str | None = None,
  limit: int = MAX_RECENT_DRIVES,
) -> list[dict[str, Any]]:
  """List recent closed drives on-device without GPS or identifying metadata."""
  routes = _scan_route_segments(log_root)
  ranked = sorted(
    routes.items(),
    key=lambda kv: (max(row[2] for row in kv[1]), len(kv[1])),
    reverse=True,
  )
  drives: list[dict[str, Any]] = []
  for route_id, seg_rows in ranked[:limit]:
    segs = len(seg_rows)
    newest_ts = max(row[2] for row in seg_rows)
    ended_at = datetime.fromtimestamp(newest_ts, tz=UTC).strftime("%b %d · %H:%M UTC")
    unit = "min" if segs == 1 else "mins"
    drives.append({
      "routeId": route_id,
      "segments": segs,
      "approxMinutes": segs,
      "endedAt": ended_at,
      "isCachedLatest": bool(cached_route_id and route_id == cached_route_id),
      "label": f"{ended_at} (~{segs} {unit}) · {route_id}",
    })
  return drives


def _is_preserved_segment(seg_dir: Path) -> bool:
  """True if loggerd marked this segment preserved (e.g. driver tapped bookmark during an event)."""
  getxattr = getattr(os, "getxattr", None)
  if getxattr is None:
    return False
  try:
    val = getxattr(seg_dir, "user.preserve")
    return bool(val and val != b"0")
  except OSError:
    return False


def _prioritize_feedback_segments(seg_rows: list[tuple[int, Path, float]]) -> list[tuple[int, Path]]:
  """Order segments for time-bounded feedback scanning: preserved/bookmarked first, then newest active segments,
  with Segment 0 (usually initial unengaged pull-out/calibration) scanned last."""
  preserved: list[tuple[int, Path]] = []
  recent_nonzero: list[tuple[int, Path]] = []
  seg_zero: list[tuple[int, Path]] = []
  for num, path, _ in seg_rows:
    if _is_preserved_segment(path.parent):
      preserved.append((num, path))
    elif num == 0:
      seg_zero.append((num, path))
    else:
      recent_nonzero.append((num, path))
  preserved.sort(key=lambda item: item[0], reverse=True)
  recent_nonzero.sort(key=lambda item: item[0], reverse=True)
  seg_zero.sort(key=lambda item: item[0])
  # On long routes (> 8 non-zero segments, e.g. 70-min highway drives ending in a parking lot),
  # interleave evenly spaced mid-route anchors right after the newest segment so bounded feedback
  # scans always capture engaged highway telemetry instead of only the final unengaged minutes (Issue #14).
  if len(recent_nonzero) > 8:
    n = len(recent_nonzero)
    anchor_fracs = (0.0, 0.5, 0.25, 0.75, 0.125, 0.375, 0.625, 0.875)
    picked_idxs: list[int] = []
    seen_idxs: set[int] = set()
    for frac in anchor_fracs:
      idx = min(n - 1, max(0, int(round(frac * (n - 1)))))
      if idx not in seen_idxs:
        seen_idxs.add(idx)
        picked_idxs.append(idx)
    prioritized_nonzero = [recent_nonzero[i] for i in picked_idxs] + [
      item for i, item in enumerate(recent_nonzero) if i not in seen_idxs
    ]
    return [*preserved, *prioritized_nonzero, *seg_zero]
  return [*preserved, *recent_nonzero, *seg_zero]


def _analyze_route_for_feedback(
  log_root: Path,
  route_id: str,
  *,
  events_loader: Any = None,
  deadline_s: float = DRIVE_ANALYSIS_DEADLINE_S,
) -> tuple[dict[str, Any] | None, list[dict[str, Any]]]:
  """Run bounded on-device steering/curve/lane/fault telemetry analysis on one selected route."""
  routes = _scan_route_segments(log_root)
  seg_rows = routes.get(route_id)
  if not seg_rows:
    return None, []
  segments = _prioritize_feedback_segments(seg_rows)
  # On multi-segment routes (> 2 segments), full rlog.zst decoding on mici can consume the 10 s
  # deadline on the trailing unengaged parking segment alone (Issue #27). Keep full rlog.zst on
  # preserved bookmarks and the primary mid-route anchor (for CAN/PlantSysId) while using sibling
  # qlog.zst where present for the remaining segments so 6-12 engaged segments scan cleanly in < 5 s.
  if len(segments) > 2:
    mid_rlog_idx = 1 if len(segments) > 8 else 0
    fast_segments: list[tuple[int, Path]] = []
    for idx, (seg_num, seg_path) in enumerate(segments):
      keep_rlog = (idx == mid_rlog_idx) or _is_preserved_segment(seg_path.parent)
      if not keep_rlog and seg_path.name.startswith("rlog."):
        qlog_zst = seg_path.parent / "qlog.zst"
        qlog_bz2 = seg_path.parent / "qlog.bz2"
        if qlog_zst.is_file():
          seg_path = qlog_zst
        elif qlog_bz2.is_file():
          seg_path = qlog_bz2
      fast_segments.append((seg_num, seg_path))
    segments = fast_segments
  kwargs: dict[str, Any] = {"deadline_s": deadline_s, "preserve_order": True}
  if events_loader is not None:
    kwargs["events_loader"] = events_loader
  try:
    analyzed = analyze_route_segments(route_id, segments, **kwargs)
  except Exception:
    return None, []
  summary = _summarize_review_dict(analyzed, source="selected_route_analysis")
  route_events = analyzed.get("routeAdaptations") or analyzed.get("autotuneEvents") or []
  clean_events = [
    {
      "ts": ev.get("ts"),
      "key": ev.get("key"),
      "old": ev.get("oldText"),
      "new": ev.get("newText"),
      "reason": ev.get("reason"),
      "source": ev.get("source"),
    }
    for ev in route_events[:25]
    if isinstance(ev, dict)
  ]
  return summary, clean_events


def _collect_crash_logs(
  log_root: Path,
  *,
  max_files: int = 2,
  max_chars_each: int = 2800,
  redactions: tuple[str, ...] = (),
) -> list[dict[str, Any]]:
  """Collect newest text crash logs (*.log / error.txt), strictly skipping binary core dumps."""
  crash_dir = log_root / "crash"
  if not crash_dir.is_dir():
    return []
  candidates: list[tuple[float, Path]] = []
  try:
    with os.scandir(crash_dir) as entries:
      for entry in entries:
        if not entry.is_file(follow_symlinks=False):
          continue
        name = entry.name
        if not (name.endswith(".log") or name == "error.txt"):
          continue
        try:
          st = entry.stat(follow_symlinks=False)
        except OSError:
          continue
        if st.st_size <= 0 or st.st_size > MAX_CRASH_FILE_BYTES:
          continue
        candidates.append((st.st_mtime, Path(entry.path)))
  except OSError:
    return []

  candidates.sort(key=lambda item: item[0], reverse=True)
  results: list[dict[str, Any]] = []
  for mtime, path in candidates[:max_files]:
    try:
      raw = path.read_bytes()
      if b"\x00" in raw[:1024]:
        continue  # skip binary files defensively
      text = raw.decode("utf-8", errors="replace").strip()
      if len(text) > max_chars_each:
        text = "...[truncated]\n" + text[-max_chars_each:]
      cleaned = scrub_pii(text, extra_redactions=redactions)
      results.append({
        "name": path.name,
        "mtime": datetime.fromtimestamp(mtime, tz=UTC).strftime("%Y-%m-%d %H:%M UTC"),
        "excerpt": cleaned,
      })
    except OSError:
      continue
  return results


def _format_swaglog_line(raw_line: str, *, redactions: tuple[str, ...]) -> tuple[bool, str]:
  """Parse a single swaglog JSON line; return (is_interesting, formatted_line)."""
  line = raw_line.strip()
  if not line:
    return False, ""
  if line.startswith("{"):
    try:
      obj = json.loads(line)
    except ValueError:
      obj = None
    if isinstance(obj, dict):
      level = str(obj.get("levelname") or obj.get("level") or "INFO").upper()
      lvl_raw = obj.get("levelno") if obj.get("levelno") is not None else obj.get("levelnum")
      lvlno = int(lvl_raw) if str(lvl_raw or "").isdigit() else 20
      msg_obj = obj.get("msg")
      if msg_obj is None:
        msg_obj = obj.get("msg$s")
      if msg_obj is None:
        for k, v in obj.items():
          if k.startswith("msg$") and v is not None:
            msg_obj = v
            break
      if isinstance(msg_obj, dict):
        msg = json.dumps(msg_obj, separators=(",", ":"))
      else:
        msg = str(msg_obj or "")
      exc = str(obj.get("exc_info") or obj.get("exc_info$s") or obj.get("error") or obj.get("error$s") or "")
      if exc:
        msg = f"{msg} | {exc.splitlines()[-1]}" if msg else exc.splitlines()[-1]
      ctx = obj.get("ctx")
      ctx_daemon = ctx.get("daemon", "") if isinstance(ctx, dict) else ""
      mod = str(obj.get("filename") or obj.get("name") or ctx_daemon or "")
      created = obj.get("created")
      ts_str = ""
      if isinstance(created, (int, float)) and created > 1_000_000_000:
        ts_str = datetime.fromtimestamp(float(created), tz=UTC).strftime("%H:%M:%S")
      lower = f"{mod} {msg}".lower()
      interesting = lvlno >= 30 or level in ("WARNING", "ERROR", "CRITICAL") or any(k in lower for k in _SWAGLOG_KEYWORDS)
      if not interesting:
        return False, ""
      compact = f"[{ts_str} {level} {mod}] {msg}".strip()
      if len(compact) > 260:
        compact = compact[:257] + "..."
      return True, scrub_pii(compact, extra_redactions=redactions)

  lower = line.lower()
  if any(k in lower for k in _SWAGLOG_KEYWORDS):
    compact = line[:260] + ("..." if len(line) > 260 else "")
    return True, scrub_pii(compact, extra_redactions=redactions)
  return False, ""


def _collect_swaglog_tail(
  swaglog_root: Path,
  *,
  max_files: int = 12,
  max_lines: int = 60,
  redactions: tuple[str, ...] = (),
) -> list[str]:
  """Collect recent sanitized warning/error/control lines from rotated /data/log/swaglog.* files."""
  if not swaglog_root.is_dir():
    return []
  files: list[tuple[float, Path]] = []
  try:
    with os.scandir(swaglog_root) as entries:
      for entry in entries:
        if not entry.is_file(follow_symlinks=False):
          continue
        if not entry.name.startswith("swaglog"):
          continue
        try:
          st = entry.stat(follow_symlinks=False)
        except OSError:
          continue
        if st.st_size > 0:
          files.append((st.st_mtime, Path(entry.path)))
  except OSError:
    return []

  # Read oldest-to-newest across the newest `max_files` so tail order is chronological.
  files.sort(key=lambda item: item[0], reverse=True)
  selected = list(reversed(files[:max_files]))
  ring: deque[str] = deque(maxlen=max_lines)
  for _, path in selected:
    try:
      size = path.stat().st_size
      with path.open("rb") as handle:
        if size > MAX_SWAGLOG_READ_BYTES:
          handle.seek(size - MAX_SWAGLOG_READ_BYTES)
          handle.readline()  # align to next full line
        chunk = handle.read(MAX_SWAGLOG_READ_BYTES)
      for raw_line in chunk.decode("utf-8", errors="replace").splitlines():
        ok, formatted = _format_swaglog_line(raw_line, redactions=redactions)
        if ok and formatted:
          ring.append(formatted)
    except OSError:
      continue
  return list(ring)


def _collect_autotune_history(storage_root: Path, *, max_items: int = 20) -> list[dict[str, Any]]:
  items = _read_history_file(storage_root / AUTOTUNE_HISTORY_FILENAME)
  items.sort(key=lambda row: float(row.get("ts") or 0.0), reverse=True)
  return [
    {
      "ts": row.get("ts"),
      "key": row.get("key"),
      "old": row.get("oldText"),
      "new": row.get("newText"),
      "reason": row.get("reason"),
      "source": row.get("source"),
    }
    for row in items[:max_items]
  ]


def _validate_submission(payload: Any) -> dict[str, Any]:
  if type(payload) is not dict:
    raise FeedbackError("Invalid feedback payload.")
  category = payload.get("category")
  if category not in CATEGORIES:
    raise FeedbackError("Choose a valid feedback category.")
  severity = payload.get("severity", "annoying")
  if severity not in SEVERITIES:
    raise FeedbackError("Choose a valid severity level.")

  title = payload.get("title")
  if not isinstance(title, str) or not (5 <= len(title.strip()) <= MAX_TITLE_LEN):
    raise FeedbackError(f"Summary title must be between 5 and {MAX_TITLE_LEN} characters.")
  description = payload.get("description")
  if not isinstance(description, str) or not (10 <= len(description.strip()) <= MAX_DESCRIPTION_LEN):
    raise FeedbackError(f"Description must be between 10 and {MAX_DESCRIPTION_LEN} characters.")

  conditions = payload.get("conditions", "")
  if not isinstance(conditions, str) or len(conditions.strip()) > MAX_CONDITIONS_LEN:
    raise FeedbackError(f"Road/speed conditions must be under {MAX_CONDITIONS_LEN} characters.")

  route_id = payload.get("routeId", "")
  if route_id is None:
    route_id = ""
  if not isinstance(route_id, str):
    raise FeedbackError("Route ID must be a string.")
  route_id = route_id.strip()
  if route_id and (len(route_id) > MAX_ROUTE_ID_LEN or not _ROUTE_ID_RE.match(route_id)):
    raise FeedbackError("Route ID contains unexpected characters.")

  selected_drive_id = payload.get("selectedDriveId", "")
  if selected_drive_id is None:
    selected_drive_id = ""
  if not isinstance(selected_drive_id, str):
    raise FeedbackError("Selected drive ID must be a string.")
  selected_drive_id = selected_drive_id.strip()
  if selected_drive_id not in ("", "latest", "none") and (
    len(selected_drive_id) > MAX_ROUTE_ID_LEN or not _ROUTE_ID_RE.match(selected_drive_id)
  ):
    raise FeedbackError("Selected drive ID contains unexpected characters.")

  mode = payload.get("mode", "relay")
  if mode not in ("relay", "preview"):
    raise FeedbackError("Invalid submission mode.")

  return {
    "category": category,
    "severity": severity,
    "title": title.strip(),
    "description": description.strip(),
    "conditions": conditions.strip(),
    "routeId": route_id,
    "selectedDriveId": selected_drive_id,
    "includeDiagnostics": bool(payload.get("includeDiagnostics", True)),
    "includeFirmware": bool(payload.get("includeFirmware", True)),
    "includeDriveSummary": bool(payload.get("includeDriveSummary", True)),
    "includeLogs": bool(payload.get("includeLogs", True)),
    "mode": mode,
  }


def _render_issue_markdown(
  form: dict[str, Any],
  *,
  vehicle: dict[str, Any],
  software: dict[str, Any],
  tuning: dict[str, Any],
  ecu_fw: list[dict[str, str]],
  latest_drive: dict[str, Any] | None,
  autotune_history: list[dict[str, Any]],
  crash_logs: list[dict[str, Any]],
  swaglog_tail: list[str],
  redactions: tuple[str, ...],
) -> tuple[str, str, list[str]]:
  """Build (issue_title, issue_markdown, labels) strictly under GitHub's size limit."""
  fp = str(vehicle.get("fingerprint") or "UNKNOWN_VEHICLE")
  brand = str(vehicle.get("brand") or "unknown").lower()
  cat_meta = CATEGORIES[form["category"]]
  sev_meta = SEVERITIES[form["severity"]]

  safe_title = scrub_pii(form["title"], extra_redactions=redactions)
  safe_desc = _neutralize_mentions(scrub_pii(form["description"], extra_redactions=redactions))
  safe_cond = _neutralize_mentions(scrub_pii(form["conditions"], extra_redactions=redactions))
  issue_title = f"[{fp}] {safe_title}"[:160]

  labels = ["feedback", cat_meta["issueLabel"], sev_meta["issueLabel"]]
  if brand and brand != "unknown" and re.match(r"^[a-z0-9_-]{2,24}$", brand):
    labels.append(f"brand:{brand}")

  lines: list[str] = [
    "## Driver Feedback (Submitted via Stratosphere)",
    "",
    f"- **Vehicle:** `{fp}` (`{brand}` · `{vehicle.get('steerControlType')}` / `{vehicle.get('lateralTuning')}`)",
    f"- **Category:** {cat_meta['label']} · **Severity:** {sev_meta['label']}",
    f"- **AviatorPilot:** `{software.get('branch')}` @ `{software.get('commit')}` · **Model:** `{software.get('activeModel')}` · **Hardware:** `{software.get('deviceType')}` (AGNOS `{software.get('osVersion')}`)",
  ]
  if safe_cond:
    lines.append(f"- **Road & Speed Conditions:** {safe_cond}")
  if form["routeId"]:
    lines.append(f"- **Route ID (driver opted in):** `{form['routeId']}`")

  lines.extend([
    "",
    "### What Happened vs. Expected",
    safe_desc,
    "",
  ])

  if form["includeDiagnostics"]:
    diag_payload = {
      "vehicle": vehicle,
      "software": software,
      "tuning": tuning,
    }
    lines.extend([
      "<details>",
      "<summary><strong>Vehicle Specs, Active Tuning &amp; Mount Calibration (JSON)</strong></summary>",
      "",
      "```json",
      json.dumps(diag_payload, indent=2, sort_keys=True),
      "```",
      "</details>",
      "",
    ])

  if form["includeFirmware"] and ecu_fw:
    lines.extend([
      "<details>",
      f"<summary><strong>Sanitized ECU Firmware ({len(ecu_fw)} modules — no VIN)</strong></summary>",
      "",
      "| ECU | Address | Firmware |",
      "| --- | --- | --- |",
    ])
    for row in ecu_fw:
      lines.append(f"| `{row['ecu']}` | `{row['address']}` | `{row['fw']}` |")
    lines.extend(["</details>", ""])

  if form["includeDriveSummary"] and latest_drive:
    bookmarks = latest_drive.get("bookmarks") or []
    long_events = latest_drive.get("longitudinalEvents") or []
    lat_events = latest_drive.get("lateralEvents") or []
    aol_drops = latest_drive.get("aolDrops") or []
    plant_sysid = latest_drive.get("plantSystemId") if isinstance(latest_drive.get("plantSystemId"), dict) else None
    drive_meta = {k: v for k, v in latest_drive.items() if k not in ("bookmarks", "longitudinalEvents", "lateralEvents", "aolDrops", "plantSystemId")}
    lines.extend([
      "<details>",
      "<summary><strong>Latest Drive Telemetry Summary (no GPS)</strong></summary>",
      "",
      "```json",
      json.dumps(drive_meta, indent=2, sort_keys=True),
      "```",
      "</details>",
      "",
    ])
    if plant_sysid:
      lines.extend([
        "<details>",
        "<summary><strong>Vehicle Plant System-ID &amp; Calibration Telemetry (no GPS)</strong></summary>",
        "",
        "```json",
        json.dumps(plant_sysid, indent=2, sort_keys=True),
        "```",
        "</details>",
        "",
      ])
    if bookmarks or long_events or lat_events or aol_drops:
      timeline: dict[str, Any] = {"bookmarks": bookmarks, "longitudinalEvents": long_events}
      if lat_events:
        timeline["lateralEvents"] = lat_events
      if aol_drops:
        timeline["aolDrops"] = aol_drops
      aol_suffix = f", {len(aol_drops)} aol" if aol_drops else ""
      lines.extend([
        "<details>",
        f"<summary><strong>Drive Bookmarks &amp; Braking / ForceStop Timeline ({len(bookmarks)} bookmarks, {len(long_events)} long, {len(lat_events)} lat{aol_suffix})</strong></summary>",
        "",
        "```json",
        json.dumps(timeline, indent=2),
        "```",
        "</details>",
        "",
      ])

  if form["includeLogs"]:
    if autotune_history:
      lines.extend([
        "<details>",
        f"<summary><strong>Recent Auto-Tune History ({len(autotune_history)} entries)</strong></summary>",
        "",
        "```json",
        json.dumps(autotune_history, indent=2),
        "```",
        "</details>",
        "",
      ])

    if crash_logs:
      lines.extend([
        "<details>",
        f"<summary><strong>Recent Crash Logs ({len(crash_logs)} files, PII scrubbed)</strong></summary>",
        "",
      ])
      for crash in crash_logs:
        lines.extend([
          f"#### `{crash['name']}` ({crash['mtime']})",
          "```text",
          crash["excerpt"],
          "```",
        ])
      lines.extend(["</details>", ""])

    if swaglog_tail:
      lines.extend([
        "<details>",
        f"<summary><strong>Sanitized System &amp; Control Log Tail ({len(swaglog_tail)} lines)</strong></summary>",
        "",
        "```text",
        "\n".join(swaglog_tail),
        "```",
        "</details>",
        "",
      ])

  lines.append("_Privacy: VIN, device serial, dongle ID, GPS, Wi-Fi credentials, IP addresses, and auth tokens were scrubbed on-device before submission._")
  body = "\n".join(lines)
  if len(body) > MAX_MARKDOWN_LEN:
    body = body[:MAX_MARKDOWN_LEN - 80] + "\n\n```\n</details>\n\n_[Truncated to stay within GitHub Issue size limit.]_"
  return issue_title, body, labels


def _render_extended_logs_comment(
  *,
  swaglog_tail: list[str],
  crash_logs: list[dict[str, Any]],
  autotune_history: list[dict[str, Any]],
  route_autotune_events: list[dict[str, Any]],
  selected_drive_summary: dict[str, Any] | None,
  base_swaglog_count: int,
  base_crash_count: int,
  base_autotune_count: int,
) -> str | None:
  """Build an automatic bot follow-up comment with deeper sanitized logs & drive events."""
  has_extra_swag = len(swaglog_tail) > base_swaglog_count
  has_extra_crashes = len(crash_logs) > base_crash_count
  has_extra_autotune = len(autotune_history) > base_autotune_count
  has_route_events = bool(route_autotune_events)
  has_selected_drive = bool(
    selected_drive_summary and selected_drive_summary.get("source") == "selected_route_analysis"
  )
  if not (has_extra_swag or has_extra_crashes or has_extra_autotune or has_route_events or has_selected_drive):
    return None

  lines: list[str] = [
    "### Extended Sanitized Logs & Drive Diagnostics (Auto-Attached)",
    "",
  ]
  if has_route_events:
    lines.extend([
      "<details>",
      f"<summary><strong>Selected Drive Auto-Tune Events ({len(route_autotune_events)} entries)</strong></summary>",
      "",
      "```json",
      json.dumps(route_autotune_events, indent=2),
      "```",
      "</details>",
      "",
    ])
  if has_extra_autotune:
    lines.extend([
      "<details>",
      f"<summary><strong>Extended Auto-Tune History ({len(autotune_history)} entries)</strong></summary>",
      "",
      "```json",
      json.dumps(autotune_history, indent=2),
      "```",
      "</details>",
      "",
    ])
  if has_extra_crashes:
    lines.extend([
      "<details>",
      f"<summary><strong>Extended Crash Logs ({len(crash_logs)} files, PII scrubbed)</strong></summary>",
      "",
    ])
    for crash in crash_logs:
      lines.extend([
        f"#### `{crash['name']}` ({crash['mtime']})",
        "```text",
        crash["excerpt"],
        "```",
      ])
    lines.extend(["</details>", ""])
  if has_extra_swag:
    lines.extend([
      "<details>",
      f"<summary><strong>Extended System &amp; Control Log Tail ({len(swaglog_tail)} lines)</strong></summary>",
      "",
      "```text",
      "\n".join(swaglog_tail),
      "```",
      "</details>",
      "",
    ])

  if len(lines) <= 2:
    return None
  lines.append("_Attached automatically via Stratosphere (no SSH/ADB required; PII scrubbed on-device)._")
  comment = "\n".join(lines)
  if len(comment) > MAX_COMMENT_LEN:
    comment = comment[:MAX_COMMENT_LEN - 80] + "\n\n```\n</details>\n\n_[Truncated to stay within GitHub comment size limit.]_"
  return comment


def _build_github_new_issue_url(title: str, body: str, labels: list[str]) -> str:
  short_body = body if len(body) <= MAX_URL_BODY_LEN else (
    body[:MAX_URL_BODY_LEN - 120] + "\n\n_(Full logs truncated for URL length — paste copied report or attach the downloaded .json.gz bundle.)_"
  )
  query = urllib.parse.urlencode({
    "title": title,
    "body": short_body,
    "labels": ",".join(labels),
  })
  return f"{GITHUB_NEW_ISSUE_BASE}?{query}"


def _build_phone_relay_url(relay_url: str, relay_payload: dict[str, Any]) -> str:
  """Build a fragment-encoded Cloudflare Worker /submit URL for phone-cellular delivery when comma is offline."""
  if not relay_url.startswith("https://"):
    return ""
  parsed = urllib.parse.urlsplit(relay_url)
  submit_url = f"{parsed.scheme}://{parsed.netloc}/submit"

  def _encode(obj: dict[str, Any]) -> str:
    raw = json.dumps(obj, separators=(",", ":")).encode("utf-8")
    compressed = zlib.compress(raw, level=9)
    return base64.urlsafe_b64encode(compressed).rstrip(b"=").decode("ascii")

  candidate = dict(relay_payload)
  encoded = _encode(candidate)
  if len(encoded) > MAX_PHONE_RELAY_FRAGMENT_LEN and candidate.get("extraComments"):
    candidate.pop("extraComments", None)
    encoded = _encode(candidate)
  if len(encoded) > MAX_PHONE_RELAY_FRAGMENT_LEN:
    body = str(candidate.get("body") or "")
    candidate["body"] = body[:22_000] + "\n\n_[Truncated for phone relay link.]_"
    encoded = _encode(candidate)
  if len(encoded) > MAX_PHONE_RELAY_FRAGMENT_LEN:
    return ""
  return f"{submit_url}#p={encoded}"


class FeedbackManager:
  """Owner for Stratosphere's Give Feedback diagnostic collector, offline outbox, and secure Issue relay."""

  def __init__(
    self,
    *,
    params: Any = None,
    storage_root: Path | None = None,
    log_root: Path | None = None,
    swaglog_root: Path | None = None,
    repo_root: Path | None = None,
    relay_url: str | None = None,
    http_post: Any = None,
    events_loader: Any = None,
    flush_interval_s: float = OUTBOX_FLUSH_INTERVAL_S,
  ):
    self._params = params
    self._storage_root = storage_root
    self._log_root = log_root
    self._swaglog_root = swaglog_root
    self._repo_root = repo_root
    self._relay_url_override = relay_url
    self._http_post = http_post
    self._events_loader = events_loader
    self._flush_interval_s = max(0.5, float(flush_interval_s))
    self._lock = threading.Lock()
    self._analyze_lock = threading.Lock()
    self._outbox_lock = threading.Lock()
    self._last_relay_submit_t = 0.0
    self._route_cache: dict[str, tuple[dict[str, Any] | None, list[dict[str, Any]]]] = {}
    self._stop_event = threading.Event()
    self._flush_thread: threading.Thread | None = None

  def _get_params(self) -> Any:
    if self._params is None:
      from openpilot.common.params import Params
      self._params = Params()
    return self._params

  def _get_storage_root(self) -> Path:
    return self._storage_root if self._storage_root is not None else _default_storage_root()

  def _get_log_root(self) -> Path:
    return self._log_root if self._log_root is not None else _default_log_root()

  def _get_swaglog_root(self) -> Path:
    return self._swaglog_root if self._swaglog_root is not None else _default_swaglog_root()

  def _get_repo_root(self) -> Path:
    return self._repo_root if self._repo_root is not None else _default_repo_root()

  def relay_url(self) -> str:
    if self._relay_url_override is not None:
      return self._relay_url_override.strip()
    env = os.environ.get("AVIATOR_FEEDBACK_RELAY_URL", "").strip()
    return env or DEFAULT_RELAY_URL

  def _outbox_path(self) -> Path:
    return self._get_storage_root() / OUTBOX_FILENAME

  def _load_outbox_locked(self) -> dict[str, list[dict[str, Any]]]:
    path = self._outbox_path()
    if not path.is_file():
      return {"queued": [], "delivered": []}
    try:
      raw = json.loads(path.read_text(encoding="utf-8", errors="ignore"))
      if isinstance(raw, dict):
        queued = [x for x in (raw.get("queued") or []) if isinstance(x, dict) and x.get("id")]
        delivered = [x for x in (raw.get("delivered") or []) if isinstance(x, dict) and x.get("id")]
        return {"queued": queued[:MAX_OUTBOX_QUEUED], "delivered": delivered[:MAX_OUTBOX_DELIVERED]}
    except Exception:
      pass
    return {"queued": [], "delivered": []}

  def _save_outbox_locked(self, data: dict[str, list[dict[str, Any]]]) -> None:
    path = self._outbox_path()
    try:
      path.parent.mkdir(parents=True, exist_ok=True)
      tmp = path.with_suffix(".json.tmp")
      payload = {
        "version": 1,
        "queued": (data.get("queued") or [])[:MAX_OUTBOX_QUEUED],
        "delivered": (data.get("delivered") or [])[:MAX_OUTBOX_DELIVERED],
      }
      tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
      os.replace(tmp, path)
    except OSError:
      pass

  def _outbox_summary(self) -> dict[str, Any]:
    with self._outbox_lock:
      data = self._load_outbox_locked()
    queued = [
      {
        "id": item.get("id"),
        "createdAt": item.get("createdAt"),
        "title": item.get("title"),
        "category": item.get("category"),
        "severity": item.get("severity"),
        "byteSize": item.get("byteSize", 0),
        "attempts": item.get("attempts", 0),
        "lastError": item.get("lastError", ""),
        "phoneRelayUrl": item.get("phoneRelayUrl", ""),
      }
      for item in data["queued"]
    ]
    delivered = [
      {
        "id": item.get("id"),
        "createdAt": item.get("createdAt"),
        "deliveredAt": item.get("deliveredAt"),
        "title": item.get("title"),
        "issueNumber": item.get("issueNumber"),
        "issueUrl": item.get("issueUrl"),
        "commentsPosted": item.get("commentsPosted", 0),
      }
      for item in data["delivered"]
    ]
    return {"queued": queued, "delivered": delivered}

  @staticmethod
  def _submission_fingerprint(form: dict[str, Any], *, selected_drive_id: str) -> str:
    canonical = json.dumps({
      "category": form["category"],
      "severity": form["severity"],
      "title": form["title"].strip().lower(),
      "description": form["description"].strip().lower(),
      "conditions": form["conditions"].strip().lower(),
      "drive": selected_drive_id.strip(),
    }, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()[:24]

  def _find_recent_duplicate(self, fingerprint: str, now_ts: float) -> tuple[str | None, dict[str, Any] | None]:
    with self._outbox_lock:
      data = self._load_outbox_locked()
      for item in data["delivered"]:
        if item.get("fingerprint") == fingerprint:
          delivered_ts = float(item.get("deliveredTs") or 0.0)
          if delivered_ts > 0.0 and (now_ts - delivered_ts) <= DUPLICATE_SUBMIT_WINDOW_S:
            return "delivered", dict(item)
      for item in data["queued"]:
        if item.get("fingerprint") == fingerprint:
          return "queued", dict(item)
    return None, None

  def _record_delivered(
    self,
    *,
    item_id: str,
    title: str,
    issue_number: Any,
    issue_url: str,
    comments_posted: int = 0,
    created_at: str | None = None,
    fingerprint: str = "",
  ) -> None:
    now_ts = time.time()
    now_iso = datetime.fromtimestamp(now_ts, tz=UTC).strftime("%Y-%m-%dT%H:%M:%SZ")
    with self._outbox_lock:
      data = self._load_outbox_locked()
      data["queued"] = [item for item in data["queued"] if item.get("id") != item_id]
      existing = [item for item in data["delivered"] if item.get("id") != item_id]
      existing.insert(0, {
        "id": item_id,
        "createdAt": created_at or now_iso,
        "deliveredAt": now_iso,
        "deliveredTs": round(now_ts, 1),
        "fingerprint": fingerprint,
        "title": title,
        "issueNumber": issue_number,
        "issueUrl": issue_url,
        "commentsPosted": comments_posted,
      })
      data["delivered"] = existing[:MAX_OUTBOX_DELIVERED]
      self._save_outbox_locked(data)

  def _enqueue_offline(
    self,
    *,
    item_id: str,
    form: dict[str, Any],
    title: str,
    byte_size: int,
    relay_payload: dict[str, Any],
    phone_relay_url: str,
    error_msg: str,
    fingerprint: str = "",
  ) -> None:
    now_iso = datetime.now(tz=UTC).strftime("%Y-%m-%dT%H:%M:%SZ")
    with self._outbox_lock:
      data = self._load_outbox_locked()
      queued = [item for item in data["queued"] if item.get("id") != item_id]
      if len(queued) >= MAX_OUTBOX_QUEUED:
        queued = queued[-(MAX_OUTBOX_QUEUED - 1):]
      queued.append({
        "id": item_id,
        "createdAt": now_iso,
        "fingerprint": fingerprint,
        "title": title,
        "category": form["category"],
        "severity": form["severity"],
        "byteSize": byte_size,
        "attempts": 1,
        "lastError": error_msg,
        "relayPayload": relay_payload,
        "phoneRelayUrl": phone_relay_url,
      })
      data["queued"] = queued
      self._save_outbox_locked(data)
    self._ensure_flush_thread()

  def start_outbox_if_needed(self) -> None:
    """Start the background Wi-Fi retry thread only when offline reports are queued."""
    with self._outbox_lock:
      has_queued = bool(self._load_outbox_locked()["queued"])
    if has_queued:
      self._ensure_flush_thread()

  def _ensure_flush_thread(self) -> None:
    if self._stop_event.is_set():
      return
    with self._lock:
      if self._flush_thread is not None and self._flush_thread.is_alive():
        return
      self._flush_thread = threading.Thread(
        target=self._flush_loop,
        name="feedback-outbox",
        daemon=True,
      )
      self._flush_thread.start()

  def _flush_loop(self) -> None:
    while not self._stop_event.wait(self._flush_interval_s):
      res = self.flush_outbox()
      if not res["outbox"]["queued"]:
        break

  def close(self) -> None:
    self._stop_event.set()
    with self._lock:
      thread = self._flush_thread
    if thread is not None and thread.is_alive() and thread is not threading.current_thread():
      thread.join(timeout=1.5)

  def flush_outbox(self) -> dict[str, Any]:
    """Attempt immediate upload of all queued offline feedback reports."""
    relay = self.relay_url()
    delivered_now: list[dict[str, Any]] = []
    if not relay.startswith("https://"):
      return {"ok": False, "deliveredCount": 0, "deliveredNow": [], "outbox": self._outbox_summary()}

    with self._outbox_lock:
      data = self._load_outbox_locked()
      pending = list(data["queued"])

    if not pending:
      return {"ok": True, "deliveredCount": 0, "deliveredNow": [], "outbox": self._outbox_summary()}

    remaining: list[dict[str, Any]] = []
    stop_trying = False
    for item in pending:
      if stop_trying:
        remaining.append(item)
        continue
      payload = item.get("relayPayload")
      if not isinstance(payload, dict):
        continue
      try:
        resp = self._post_to_relay(relay, payload)
      except _RelayNetworkError as err:
        item["attempts"] = int(item.get("attempts") or 0) + 1
        item["lastError"] = str(err)
        remaining.append(item)
        stop_trying = True  # still offline — wait for next Wi-Fi check
        continue
      except FeedbackError as err:
        item["attempts"] = int(item.get("attempts") or 0) + 1
        item["lastError"] = str(err)
        remaining.append(item)
        if "rate limit" in str(err).lower():
          stop_trying = True
        continue

      issue_url = str(resp.get("issueUrl") or "")
      issue_num = resp.get("issueNumber")
      comments_posted = int(resp.get("commentsPosted") or 0)
      if issue_url.startswith(f"https://github.com/{GITHUB_REPO}/issues/"):
        delivered_now.append({
          "id": item["id"],
          "title": item.get("title", ""),
          "issueNumber": issue_num,
          "issueUrl": issue_url,
          "commentsPosted": comments_posted,
        })
        self._record_delivered(
          item_id=str(item["id"]),
          title=str(item.get("title") or ""),
          issue_number=issue_num,
          issue_url=issue_url,
          comments_posted=comments_posted,
          created_at=item.get("createdAt"),
          fingerprint=str(item.get("fingerprint") or ""),
        )
      else:
        item["attempts"] = int(item.get("attempts") or 0) + 1
        item["lastError"] = "Unexpected relay response."
        remaining.append(item)

    with self._outbox_lock:
      latest = self._load_outbox_locked()
      delivered_ids = {d["id"] for d in delivered_now}
      # Preserve any item queued concurrently while flushing
      rem_by_id = {it["id"]: it for it in remaining}
      new_queued = []
      for it in latest["queued"]:
        iid = it.get("id")
        if iid in delivered_ids:
          continue
        new_queued.append(rem_by_id.get(iid, it))
      latest["queued"] = new_queued[:MAX_OUTBOX_QUEUED]
      self._save_outbox_locked(latest)

    outbox = self._outbox_summary()
    if outbox["queued"]:
      self._ensure_flush_thread()
    return {
      "ok": True,
      "deliveredCount": len(delivered_now),
      "deliveredNow": delivered_now,
      "outbox": outbox,
    }

  def delete_outbox_item(self, item_id: Any) -> dict[str, Any]:
    if not isinstance(item_id, str) or not item_id.strip():
      raise FeedbackError("Invalid outbox item ID.")
    target = item_id.strip()
    with self._outbox_lock:
      data = self._load_outbox_locked()
      data["queued"] = [item for item in data["queued"] if item.get("id") != target]
      self._save_outbox_locked(data)
    return {"ok": True, "outbox": self._outbox_summary()}

  def _resolve_drive_telemetry(
    self,
    selected_drive_id: str,
    cached_drive: dict[str, Any] | None,
    cached_route_id: str | None,
    *,
    allow_analyze_latest: bool = False,
  ) -> tuple[dict[str, Any] | None, list[dict[str, Any]]]:
    if selected_drive_id == "none":
      return None, []
    target_drive_id = selected_drive_id
    cache_has_timeline = (
      isinstance(cached_drive, dict) and "bookmarks" in cached_drive and "plantSystemId" in cached_drive
    )
    if not target_drive_id or target_drive_id == "latest":
      if not allow_analyze_latest:
        return cached_drive, []
      recent = _list_recent_drives(self._get_log_root(), cached_route_id=cached_route_id, limit=1)
      if not recent:
        return cached_drive, []
      newest_id = str(recent[0].get("routeId") or "")
      if not newest_id or (cached_drive is not None and newest_id == cached_route_id and cache_has_timeline):
        return cached_drive, []
      target_drive_id = newest_id
    elif target_drive_id == cached_route_id and cached_drive is not None and (not allow_analyze_latest or cache_has_timeline):
      return cached_drive, []
    with self._analyze_lock:
      with self._lock:
        if target_drive_id in self._route_cache:
          cached_summary, cached_events = self._route_cache[target_drive_id]
          if cached_summary is not None or selected_drive_id not in ("", "latest"):
            return cached_summary, cached_events
          return cached_drive, []
      summary, route_events = _analyze_route_for_feedback(
        self._get_log_root(),
        target_drive_id,
        events_loader=self._events_loader,
      )
      with self._lock:
        if len(self._route_cache) >= 4:
          self._route_cache.pop(next(iter(self._route_cache)))
        self._route_cache[target_drive_id] = (summary, route_events)
    if summary is None and selected_drive_id in ("", "latest"):
      return cached_drive, []
    return summary, route_events

  def _gather_all(self, *, full_logs: bool = False, selected_drive_id: str = "") -> dict[str, Any]:
    params = self._get_params()
    storage_root = self._get_storage_root()
    log_root = self._get_log_root()
    swaglog_root = self._get_swaglog_root()
    repo_root = self._get_repo_root()

    vehicle, ecu_fw, redactions = _collect_vehicle_info(params)
    software = _collect_software_info(params, repo_root)
    tuning = _collect_tuning_info(params, vehicle, storage_root)
    cached_drive, suggested_route = _collect_latest_drive(storage_root)
    drive_summary, route_autotune_events = self._resolve_drive_telemetry(
      selected_drive_id,
      cached_drive,
      suggested_route,
      allow_analyze_latest=full_logs,
    )
    autotune_history = _collect_autotune_history(storage_root, max_items=60 if full_logs else 20)
    crash_logs = _collect_crash_logs(
      log_root,
      max_files=5 if full_logs else 2,
      max_chars_each=8000 if full_logs else 2800,
      redactions=redactions,
    )
    swaglog_tail = _collect_swaglog_tail(
      swaglog_root,
      max_files=16 if full_logs else 12,
      max_lines=160 if full_logs else 60,
      redactions=redactions,
    )
    return {
      "vehicle": vehicle,
      "ecuFirmware": ecu_fw,
      "software": software,
      "tuning": tuning,
      "latestDrive": drive_summary,
      "suggestedRouteId": suggested_route,
      "routeAutotuneEvents": route_autotune_events,
      "autotuneHistory": autotune_history,
      "crashLogs": crash_logs,
      "swaglogTail": swaglog_tail,
      "_redactions": redactions,
    }

  def context(self) -> dict[str, Any]:
    bundle = self._gather_all(full_logs=False)
    relay = self.relay_url()
    recent_drives = _list_recent_drives(
      self._get_log_root(),
      cached_route_id=bundle["suggestedRouteId"],
    )
    suggested_route_id = bundle["suggestedRouteId"] or (recent_drives[0]["routeId"] if recent_drives else None)
    outbox = self._outbox_summary()
    if outbox["queued"]:
      self._ensure_flush_thread()
    return {
      "version": 1,
      "repo": GITHUB_REPO,
      "relayConfigured": bool(relay.startswith("https://")),
      "githubIssuesUrl": GITHUB_NEW_ISSUE_BASE,
      "categories": [{"id": k, "label": v["label"]} for k, v in CATEGORIES.items()],
      "severities": [{"id": k, "label": v["label"]} for k, v in SEVERITIES.items()],
      "privacyRedacted": list(PRIVACY_REDACTED),
      "vehicle": bundle["vehicle"],
      "software": bundle["software"],
      "tuning": bundle["tuning"],
      "ecuFirmwareCount": len(bundle["ecuFirmware"]),
      "hasLatestDrive": bundle["latestDrive"] is not None or bool(recent_drives),
      "suggestedRouteId": suggested_route_id,
      "recentDrives": recent_drives,
      "outbox": outbox,
      "logStats": {
        "crashCount": len(bundle["crashLogs"]),
        "swaglogLines": len(bundle["swaglogTail"]),
        "autotuneEvents": len(bundle["autotuneHistory"]),
      },
    }

  def download_bundle(self, *, selected_drive_id: str = "") -> tuple[str, bytes]:
    """Return (filename, gzipped_json_bytes) for optional manual drag-and-drop onto a GitHub Issue."""
    bundle = self._gather_all(full_logs=True, selected_drive_id=selected_drive_id)
    bundle.pop("_redactions", None)
    bundle["generatedAt"] = datetime.now(tz=UTC).strftime("%Y-%m-%dT%H:%M:%SZ")
    bundle["privacyNotice"] = list(PRIVACY_REDACTED)
    fp = re.sub(r"[^A-Za-z0-9_-]+", "_", str(bundle["vehicle"].get("fingerprint") or "vehicle")).lower()
    stamp = datetime.now(tz=UTC).strftime("%Y%m%d-%H%M%S")
    filename = f"aviatorpilot-diagnostics-{fp}-{stamp}.json.gz"
    raw = json.dumps(bundle, indent=2, sort_keys=True).encode("utf-8")
    return filename, gzip.compress(raw, compresslevel=6)

  def _post_to_relay(self, url: str, body: dict[str, Any]) -> dict[str, Any]:
    if not url.startswith("https://"):
      raise FeedbackError("Feedback relay URL must use HTTPS.")
    encoded = json.dumps(body, separators=(",", ":")).encode("utf-8")
    if self._http_post is not None:
      try:
        return self._http_post(url, encoded)
      except (urllib.error.URLError, TimeoutError, OSError):
        raise _RelayNetworkError("Device appears offline — saved to Outbox for automatic Wi-Fi upload.") from None
    req = urllib.request.Request(
      url,
      data=encoded,
      method="POST",
      headers={
        "Content-Type": "application/json",
        "Accept": "application/json",
        "User-Agent": "AviatorPilot-Stratosphere-Feedback/1.0",
      },
    )
    try:
      with urllib.request.urlopen(req, timeout=RELAY_TIMEOUT_S) as resp:
        data = json.loads(resp.read(65536).decode("utf-8", errors="replace"))
        if not isinstance(data, dict):
          raise FeedbackError("Unexpected response from feedback relay.")
        return data
    except urllib.error.HTTPError as err:
      try:
        detail = json.loads(err.read(4096).decode("utf-8", errors="replace")).get("error")
      except Exception:
        detail = None
      if err.code == 429:
        raise FeedbackError(detail or "Rate limit reached — please wait a bit before sending another report.") from None
      raise FeedbackError(detail or f"Feedback relay rejected the request (HTTP {err.code}).") from None
    except (urllib.error.URLError, TimeoutError, OSError):
      raise _RelayNetworkError("Device appears offline — saved to Outbox for automatic Wi-Fi upload.") from None

  def submit(self, payload: Any) -> dict[str, Any]:
    form = _validate_submission(payload)
    selected_drive_id = form["selectedDriveId"]
    bundle = self._gather_all(full_logs=True, selected_drive_id=selected_drive_id)
    redactions: tuple[str, ...] = bundle["_redactions"]

    base_crashes = bundle["crashLogs"][:2]
    base_swaglog = bundle["swaglogTail"][-35:]
    base_autotune = bundle["autotuneHistory"][:15]
    drive_for_body = bundle["latestDrive"] if form["includeDriveSummary"] else None

    title, markdown, labels = _render_issue_markdown(
      form,
      vehicle=bundle["vehicle"],
      software=bundle["software"],
      tuning=bundle["tuning"],
      ecu_fw=bundle["ecuFirmware"],
      latest_drive=drive_for_body,
      autotune_history=base_autotune,
      crash_logs=base_crashes,
      swaglog_tail=base_swaglog,
      redactions=redactions,
    )

    extra_comments: list[str] = []
    if form["includeLogs"]:
      extended = _render_extended_logs_comment(
        swaglog_tail=bundle["swaglogTail"],
        crash_logs=bundle["crashLogs"][:4],
        autotune_history=bundle["autotuneHistory"][:50],
        route_autotune_events=bundle["routeAutotuneEvents"],
        selected_drive_summary=drive_for_body,
        base_swaglog_count=len(base_swaglog),
        base_crash_count=len(base_crashes),
        base_autotune_count=len(base_autotune),
      )
      if extended:
        extra_comments.append(extended)

    client_req_id = f"apfb_{secrets.token_hex(12)}"
    relay = self.relay_url()
    relay_payload: dict[str, Any] = {
      "version": 1,
      "clientRequestId": client_req_id,
      "category": form["category"],
      "severity": form["severity"],
      "vehicle": str(bundle["vehicle"].get("fingerprint") or "UNKNOWN"),
      "brand": str(bundle["vehicle"].get("brand") or "unknown"),
      "title": title,
      "body": markdown,
      "labels": labels,
    }
    if extra_comments:
      relay_payload["extraComments"] = extra_comments

    github_url = _build_github_new_issue_url(title, markdown, labels)
    phone_relay_url = _build_phone_relay_url(relay, relay_payload) if relay.startswith("https://") else ""
    total_bytes = len(markdown.encode("utf-8")) + sum(len(c.encode("utf-8")) for c in extra_comments)
    log_stats = {
      "crashCount": len(bundle["crashLogs"][:4]) if form["includeLogs"] else 0,
      "swaglogLines": len(bundle["swaglogTail"]) if form["includeLogs"] else 0,
      "autotuneEvents": len(bundle["autotuneHistory"][:50]) if form["includeLogs"] else 0,
      "ecuFirmwareCount": len(bundle["ecuFirmware"]) if form["includeFirmware"] else 0,
      "extraComments": len(extra_comments),
      "analyzedDrive": selected_drive_id or ("latest" if drive_for_body else ""),
    }
    base_result: dict[str, Any] = {
      "ok": True,
      "mode": form["mode"],
      "title": title,
      "labels": labels,
      "markdown": markdown,
      "extraComments": extra_comments,
      "byteSize": total_bytes,
      "githubNewIssueUrl": github_url,
      "phoneRelayUrl": phone_relay_url,
      "logStats": log_stats,
    }
    if form["mode"] == "preview":
      return base_result

    if not relay:
      return {
        **base_result,
        "ok": False,
        "relayConfigured": False,
        "error": "One-tap feedback relay is not configured yet. Use Copy Report or Open on GitHub below.",
      }

    submission_fp = self._submission_fingerprint(form, selected_drive_id=selected_drive_id)
    dup_kind, dup_item = self._find_recent_duplicate(submission_fp, time.time())
    if dup_kind == "delivered" and dup_item is not None:
      return {
        **base_result,
        "ok": True,
        "duplicate": True,
        "relayConfigured": True,
        "issueNumber": dup_item.get("issueNumber"),
        "issueUrl": dup_item.get("issueUrl"),
        "commentsPosted": int(dup_item.get("commentsPosted") or 0),
        "outbox": self._outbox_summary(),
        "notice": f"Already submitted as Issue #{dup_item.get('issueNumber')} — showing existing issue link.",
      }
    if dup_kind == "queued" and dup_item is not None:
      return {
        **base_result,
        "ok": True,
        "queued": True,
        "duplicate": True,
        "queueId": dup_item.get("id"),
        "relayConfigured": True,
        "outbox": self._outbox_summary(),
        "notice": "This exact report is already queued in your Outbox for automatic upload.",
      }

    now = time.monotonic()
    with self._lock:
      remaining = RELAY_COOLDOWN_S - (now - self._last_relay_submit_t)
      if self._last_relay_submit_t > 0.0 and remaining > 0.0:
        raise FeedbackError(f"Please wait {math.ceil(remaining)}s before sending another feedback report.")
      self._last_relay_submit_t = now

    try:
      resp = self._post_to_relay(relay, relay_payload)
    except _RelayNetworkError as err:
      with self._lock:
        self._last_relay_submit_t = 0.0
      self._enqueue_offline(
        item_id=client_req_id,
        form=form,
        title=title,
        byte_size=total_bytes,
        relay_payload=relay_payload,
        phone_relay_url=phone_relay_url,
        error_msg=str(err),
        fingerprint=submission_fp,
      )
      return {
        **base_result,
        "ok": True,
        "queued": True,
        "queueId": client_req_id,
        "relayConfigured": True,
        "outbox": self._outbox_summary(),
        "notice": "Your comma device is offline — saved to Outbox and will upload automatically when Wi-Fi/LTE reconnects, or tap Send from Phone (Cellular) now.",
      }
    except FeedbackError as err:
      with self._lock:
        self._last_relay_submit_t = 0.0  # don't lock out retry after transient failure
      return {
        **base_result,
        "ok": False,
        "relayConfigured": True,
        "error": str(err),
      }

    issue_url = str(resp.get("issueUrl") or "")
    issue_num = resp.get("issueNumber")
    comments_posted = int(resp.get("commentsPosted") or 0)
    if not issue_url.startswith(f"https://github.com/{GITHUB_REPO}/issues/"):
      return {
        **base_result,
        "ok": False,
        "relayConfigured": True,
        "error": "Feedback relay returned an unexpected issue link.",
      }
    self._record_delivered(
      item_id=client_req_id,
      title=title,
      issue_number=issue_num,
      issue_url=issue_url,
      comments_posted=comments_posted,
      fingerprint=submission_fp,
    )
    return {
      **base_result,
      "ok": True,
      "relayConfigured": True,
      "issueNumber": issue_num,
      "issueUrl": issue_url,
      "commentsPosted": comments_posted,
      "outbox": self._outbox_summary(),
    }
