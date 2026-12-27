"""One-time AviatorPilot universal & CD6 default settings enrollment.

Applies AviatorPilot's curated out-of-the-box settings once per params namespace
without ever overwriting user-customized settings, corrupt/unreadable saved files,
car-specific tunes, calibrations, or personal credentials.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import tempfile
import time
import uuid

from openpilot.starpilot.lateral import lane_change_preferences as lc_prefs
from openpilot.starpilot.sentry_mode import preferences as sentry_prefs
from openpilot.starpilot.sentry_mode.policy import Settings as SentrySettings
from openpilot.starpilot.speed_limits import offset_document as slc_offsets
from openpilot.starpilot.state_migration import (
  _atomic_write, _fsync_dir, _outside_params, _params_lock, _private_dir, _read_value, canonical_json, digest,
)


# (param_key, shipped_raw_bytes, untouched_stock_defaults)
# LongitudinalPersonality stays at stock Standard (1.45s follow) and LaneCenteringStrength
# stays at stock 1.5 (100% STRENGTH_BASELINE) across all brands for full highway centering authority.
UNIVERSAL_SCALAR_DEFAULTS: tuple[tuple[str, bytes, tuple[bytes, ...]], ...] = (
  ("LaneCentering", b"1", (b"0",)),
  ("LaneCenteringE2EAuthority", b"0.35", (b"0.5", b"0.50")),
  ("FasterLeadTakeoff", b"1", (b"0",)),
  ("CoastDownhills", b"1", (b"0",)),
  ("AutomaticTurnInitiation", b"1", (b"0",)),
  ("GreenLightAlert", b"1", (b"0",)),
  ("LeadDepartingAlert", b"1", (b"0",)),
  ("LoudBlindspotAlert", b"1", (b"0",)),
  ("AlwaysAllowUploads", b"1", (b"0",)),
  ("UpdaterAutomaticDownloads", b"1", (b"0",)),
  ("CurveSpeedController", b"1", (b"0",)),
  ("ShowCSCStatus", b"1", (b"0",)),
  ("ConvergeToSetSpeed", b"1", (b"0",)),
  ("SLCOverrideMode", b"0", (b"1",)),
  ("SLCPriority3", b"Dashboard", (b"Off",)),
)

# Additive one-time enrollment for existing AviatorPilot installs upgraded before CSC defaults shipped.
CURVE_SPEED_ADDITIVE_DEFAULTS: tuple[tuple[str, bytes, tuple[bytes, ...]], ...] = (
  ("CurveSpeedController", b"1", (b"0",)),
  ("ShowCSCStatus", b"1", (b"0",)),
)

# Additive one-time enrollment to upgrade ConvergeToSetSpeed=1 on disk for existing installs
# (both missing files and legacy untouched StarPilot 7.0 b"0" files). Once aviator-converge-v2-once
# completes, any subsequent driver opt-out back to b"0" is preserved forever.
CONVERGE_SPEED_ADDITIVE_DEFAULTS: tuple[tuple[str, bytes, tuple[bytes, ...]], ...] = (
  ("ConvergeToSetSpeed", b"1", (b"0",)),
)

# One-time Cycle-13 auto-learned reset for existing AviatorPilot installs (Ford & non-Ford):
# clears values auto-learned under the pre-Cycle-13 multiplicative lookahead curve & straight-only
# dampers so every driver starts fresh on the C2 marginal-gain integral & curve-weave dampers,
# while preserving explicit manual Galaxy slider edits (source == "manual") and custom out-of-range values.
CYCLE13_AUTOTUNE_RESET_SPECS: tuple[tuple[str, bytes, float, float], ...] = (
  ("FordLowSpeedFactor_ang", b"1.0", 0.75, 1.35),
  ("FordHighSpeedFactor_ang", b"1.0", 0.75, 1.35),
  ("FordHighSpeedDampening_ang", b"1.0", 0.50, 1.25),
  ("lane_change_factor_high_ang", b"1.0", 0.85, 1.50),
  ("LaneCenteringStrength", b"1.5", 1.20, 1.95),
)
AUTOTUNE_HISTORY_FILENAME = "aviator-autotune-history.jsonl"
AVIATOR_REVIEW_CACHE_FILENAME = "aviator-review-cache.json"

# Applied ONLY after confirming a Ford CD6 platform (2020-24 Lincoln Aviator / Ford Explorer).
# Personal feel tweaks (FordLowSpeedFactor_ang, FordHighSpeedDampening_ang, lane_change_factor_high_ang),
# AlphaLongitudinalEnabled, VASMPreferences, and calibrations are intentionally never enrolled.
CD6_FORD_DEFAULTS: tuple[tuple[str, bytes, tuple[bytes, ...]], ...] = (
  ("FordPrefLateralControl", b"3", (b"0",)),
  ("FordPrefSteerAngleCurvature", b"1", (b"0",)),
)

SHIPPED_LANE_CHANGE_POLICY = lc_prefs.LaneChangePolicy(
  auto_lane_change=True,
  auto_requires_cruise=False,
  close_gap=True,
  # Crisp yet smooth ~3.83 s lane-change pace (8.5 / 10 slider, ~50% lateral jerk vs stock 5.78 s = 14.6%)
  duration_s=8.0 - 7.5 * 5.0 / 9.0,
)
_PRIOR_SHIPPED_LANE_CHANGE_POLICIES = (
  lc_prefs.LaneChangePolicy(),
  lc_prefs.LaneChangePolicy(auto_lane_change=True, auto_requires_cruise=True, close_gap=True),
  lc_prefs.LaneChangePolicy(
    auto_lane_change=True,
    auto_requires_cruise=True,
    close_gap=True,
    duration_s=8.0 - 7.5 * 5.0 / 9.0,
  ),
)
SHIPPED_SENTRY_PREFERENCES = sentry_prefs.Preferences(
  enabled=True,
  settings=SentrySettings(sensitivity=0.04, warning_time_seconds=2.0),
)
SHIPPED_SLC_OFFSETS_MPH = (5.0, 6.0, 5.0, 5.0, 5.0, 5.0, 5.0)
SHIPPED_SLC_OFFSETS_KPH = (8.0, 10.0, 8.0, 8.0, 8.0, 8.0, 8.0)


def _write_param(namespace: Path, key: str, data: bytes) -> None:
  fd, temporary = tempfile.mkstemp(prefix=".aviator-default-", dir=namespace.parent)
  try:
    with os.fdopen(fd, "wb") as output:
      output.write(data)
      output.flush()
      os.fsync(output.fileno())
    os.replace(temporary, namespace / key)
    _fsync_dir(namespace)
  finally:
    Path(temporary).unlink(missing_ok=True)


def _read_optional(path: Path) -> tuple[bytes | None, bool]:
  try:
    return _read_value(path), True
  except FileNotFoundError:
    return None, True
  except (OSError, ValueError):
    return None, False


def _marker_complete(marker: Path, identity: dict[str, object]) -> bool:
  complete = {**identity, "state": "complete"}
  encoded, ok = _read_optional(marker)
  if not ok or encoded is None:
    return False
  try:
    previous = json.loads(encoded)
  except (ValueError, UnicodeError):
    return False
  return previous == complete and encoded == canonical_json(previous)


def _write_complete_marker(storage: Path, dirname: str, namespace: Path, identity: dict[str, object]) -> None:
  storage.mkdir(parents=True, exist_ok=True)
  marker_dir = storage / dirname
  new_dir = not marker_dir.exists()
  _private_dir(marker_dir)
  if new_dir:
    _fsync_dir(storage)
  marker = marker_dir / f"{digest(str(namespace).encode())}.json"
  _atomic_write(marker, canonical_json({**identity, "state": "complete"}))


def _read_latest_autotune_history(storage: Path) -> dict[str, tuple[str, float]]:
  """Return {key: (source, new_val)} from the latest aviator-autotune-history.jsonl entry per key."""
  latest: dict[str, tuple[str, float]] = {}
  path = storage / AUTOTUNE_HISTORY_FILENAME
  try:
    if not path.is_file():
      return latest
    for line in path.read_text(encoding="utf-8", errors="ignore").splitlines():
      line = line.strip()
      if not line:
        continue
      try:
        rec = json.loads(line)
      except ValueError:
        continue
      if not isinstance(rec, dict):
        continue
      key = rec.get("key")
      val = rec.get("new")
      src = str(rec.get("source") or "auto")
      if isinstance(key, str) and isinstance(val, (int, float)) and math.isfinite(val):
        latest[key] = (src, float(val))
  except OSError:
    return {}
  return latest


def _append_autotune_reset_history(storage: Path, entries: list[tuple[str, float, float]], *,
                                   reason: str = "cycle13_autotune_reset") -> None:
  """Record auto-tune reset entries so Galaxy history clearly shows the fresh baseline."""
  if not entries:
    return
  try:
    storage.mkdir(parents=True, exist_ok=True)
    path = storage / AUTOTUNE_HISTORY_FILENAME
    ts = round(time.time(), 1)
    with path.open("a", encoding="utf-8") as handle:
      for key, old_val, new_val in entries:
        handle.write(json.dumps({
          "ts": ts,
          "key": key,
          "old": round(float(old_val), 4),
          "new": round(float(new_val), 4),
          "reason": reason,
          "source": "auto",
        }, separators=(",", ":")) + "\n")
  except OSError:
    pass


def enroll_aviator_defaults(params, storage, *, model_root: Path | None = None) -> bool:
  """Enroll AviatorPilot universal defaults once per params namespace."""
  namespace = Path(params.get_param_path()).absolute()
  storage = Path(storage).absolute()
  _outside_params(namespace, storage)
  with _params_lock(namespace):
    identity = {"version": 1, "namespace": str(namespace), "target": str(namespace.resolve(strict=True))}
    marker = storage / "aviator-defaults-once" / f"{digest(str(namespace).encode())}.json"
    csc_marker = storage / "aviator-csc-defaults-once" / f"{digest(str(namespace).encode())}.json"
    converge_marker = storage / "aviator-converge-v2-once" / f"{digest(str(namespace).encode())}.json"
    lc_aol_marker = storage / "aviator-lc-aol-defaults-once" / f"{digest(str(namespace).encode())}.json"
    c13_reset_marker = storage / "aviator-c13-autotune-reset-once" / f"{digest(str(namespace).encode())}.json"
    c23_damp_reset_marker = storage / "aviator-c23-damp-reset-once" / f"{digest(str(namespace).encode())}.json"
    dec27_reset_marker = storage / "aviator-dec27-cd6-curve-reset-once" / f"{digest(str(namespace).encode())}.json"
    chronos_model_marker = storage / "aviator-default-model-chronos-once" / f"{digest(str(namespace).encode())}.json"
    already_enrolled = _marker_complete(marker, identity)
    changed = False

    if not _marker_complete(marker, identity):
      # 1. Scalar universal defaults (missing or untouched stock default only)
      for key, target, stock_defaults in UNIVERSAL_SCALAR_DEFAULTS:
        raw, readable = _read_optional(namespace / key)
        if readable and (raw is None or raw in stock_defaults):
          _write_param(namespace, key, target)
          changed = True

      # 2. LaneChangePreferences (auto lane change + require cruise + close gap)
      lc_raw, lc_readable = _read_optional(namespace / lc_prefs.KEY)
      if lc_readable:
        lc_untouched = (lc_raw is None) or (lc_prefs.decode(lc_raw) == lc_prefs.LaneChangePolicy())
        if lc_untouched:
          _write_param(namespace, lc_prefs.KEY, canonical_json(lc_prefs.to_value(SHIPPED_LANE_CHANGE_POLICY)))
          changed = True

      # 3. SentryMotionPreferences (enabled with 2.0s warning persistence)
      sentry_raw, sentry_readable = _read_optional(namespace / sentry_prefs.KEY)
      if sentry_readable:
        sentry_untouched = (sentry_raw is None) or (sentry_prefs.decode(sentry_raw) == sentry_prefs.Preferences())
        if sentry_untouched:
          _write_param(namespace, sentry_prefs.KEY, sentry_prefs.encode(SHIPPED_SENTRY_PREFERENCES))
          changed = True

      # 4. SLCOffsetSchedule (+5/+6 mph Imperial or +8/+10 km/h Metric; SLC itself remains Off)
      slc_raw, slc_readable = _read_optional(namespace / "SLCOffsetSchedule")
      if slc_readable:
        slc_untouched = slc_raw is None
        if slc_raw is not None:
          try:
            decoded = slc_offsets.decode(slc_raw)
            slc_untouched = decoded in (slc_offsets.default_document(False), slc_offsets.default_document(True))
          except ValueError:
            slc_untouched = False
        if slc_untouched:
          metric_raw, metric_readable = _read_optional(namespace / "IsMetric")
          is_metric = metric_readable and metric_raw == b"1"
          if is_metric:
            doc = slc_offsets.OffsetDocument(
              slc_offsets.METRIC_BOUNDS,
              tuple(v * slc_offsets.KPH_TO_MPS for v in SHIPPED_SLC_OFFSETS_KPH),
            )
          else:
            doc = slc_offsets.OffsetDocument(
              slc_offsets.IMPERIAL_BOUNDS,
              tuple(v * slc_offsets.MPH_TO_MPS for v in SHIPPED_SLC_OFFSETS_MPH),
            )
          _write_param(namespace, "SLCOffsetSchedule", slc_offsets.encode(doc))
          changed = True

      _write_complete_marker(storage, "aviator-defaults-once", namespace, identity)

    if not _marker_complete(csc_marker, identity):
      for key, target, stock_defaults in CURVE_SPEED_ADDITIVE_DEFAULTS:
        raw, readable = _read_optional(namespace / key)
        if readable and (raw is None or raw in stock_defaults):
          _write_param(namespace, key, target)
          changed = True
      _write_complete_marker(storage, "aviator-csc-defaults-once", namespace, identity)

    if not _marker_complete(converge_marker, identity):
      for key, target, stock_defaults in CONVERGE_SPEED_ADDITIVE_DEFAULTS:
        raw, readable = _read_optional(namespace / key)
        if readable and (raw is None or raw in stock_defaults):
          _write_param(namespace, key, target)
          changed = True
      _write_complete_marker(storage, "aviator-converge-v2-once", namespace, identity)

    if not _marker_complete(lc_aol_marker, identity):
      lc_raw, lc_readable = _read_optional(namespace / lc_prefs.KEY)
      if lc_readable:
        decoded = None if lc_raw is None else lc_prefs.decode(lc_raw)
        if lc_raw is None or decoded in _PRIOR_SHIPPED_LANE_CHANGE_POLICIES:
          _write_param(namespace, lc_prefs.KEY, canonical_json(lc_prefs.to_value(SHIPPED_LANE_CHANGE_POLICY)))
          changed = True
      _write_complete_marker(storage, "aviator-lc-aol-defaults-once", namespace, identity)

    if not _marker_complete(c13_reset_marker, identity):
      latest_hist = _read_latest_autotune_history(storage)
      reset_records: list[tuple[str, float, float]] = []
      for key, default_bytes, auto_min, auto_max in CYCLE13_AUTOTUNE_RESET_SPECS:
        raw, readable = _read_optional(namespace / key)
        if not readable or raw is None:
          continue
        try:
          val = float(raw.decode("utf-8").strip())
        except (UnicodeDecodeError, ValueError):
          continue
        default_val = float(default_bytes.decode("utf-8"))
        if not math.isfinite(val) or abs(val - default_val) <= 1e-6:
          continue
        hist_entry = latest_hist.get(key)
        if hist_entry is not None and hist_entry[0] == "manual":
          continue
        proven_auto = hist_entry is not None and hist_entry[0] == "auto" and abs(hist_entry[1] - val) <= 0.02
        in_auto_range = (auto_min - 1e-6) <= val <= (auto_max + 1e-6)
        if key == "LaneCenteringStrength":
          should_reset = proven_auto or (already_enrolled and in_auto_range)
        else:
          should_reset = proven_auto or ((already_enrolled or bool(latest_hist)) and in_auto_range)
        if should_reset:
          _write_param(namespace, key, default_bytes)
          reset_records.append((key, val, default_val))
          changed = True
      if already_enrolled or reset_records:
        live_delay_path = namespace / "LiveDelay"
        if live_delay_path.exists():
          try:
            live_delay_path.unlink()
            _fsync_dir(namespace)
            changed = True
          except OSError:
            pass
        try:
          (storage / AVIATOR_REVIEW_CACHE_FILENAME).unlink(missing_ok=True)
        except OSError:
          pass
      if reset_records:
        _append_autotune_reset_history(storage, reset_records)
      _write_complete_marker(storage, "aviator-c13-autotune-reset-once", namespace, identity)

    if not _marker_complete(c23_damp_reset_marker, identity):
      # One-time Cycle-23 reset of auto-learned FordHighSpeedDampening_ang (preserving explicit
      # manual Galaxy edits) so devices pushed off-baseline by pre-Cycle-23 OLS attenuation or
      # CAN-FD BOF highway overgain start fresh at 1.00x (Issues #30, #31, #32).
      latest_hist = _read_latest_autotune_history(storage)
      damp_key = "FordHighSpeedDampening_ang"
      raw, readable = _read_optional(namespace / damp_key)
      if readable and raw is not None:
        try:
          val = float(raw.decode("utf-8").strip())
        except (UnicodeDecodeError, ValueError):
          val = 1.0
        if math.isfinite(val) and abs(val - 1.0) > 1e-6:
          hist_entry = latest_hist.get(damp_key)
          if hist_entry is None or hist_entry[0] != "manual":
            proven_auto = hist_entry is not None and hist_entry[0] == "auto" and abs(hist_entry[1] - val) <= 0.02
            in_auto_range = 0.74 <= val <= 1.06
            if proven_auto or ((already_enrolled or bool(latest_hist)) and in_auto_range):
              _write_param(namespace, damp_key, b"1.0")
              _append_autotune_reset_history(storage, [(damp_key, val, 1.0)], reason="cycle23_hwy_damp_reset")
              changed = True
      _write_complete_marker(storage, "aviator-c23-damp-reset-once", namespace, identity)

    if not _marker_complete(dec27_reset_marker, identity):
      # One-time Dec-27 recalibration reset (874-mile road-trip findings):
      # 1. Resets auto-learned Ford feel sliders & LaneCenteringStrength onto the newly calibrated
      #    CD6 M_plant saturation curve (preserving explicit source=="manual" Galaxy edits).
      # 2. Clears poisoned low-comfort (< 1.95 m/s^2) CurveComfortData buckets dragged down by
      #    pre-Dec-27 passive speed-limit cruising while preserving learned high-comfort buckets.
      latest_hist = _read_latest_autotune_history(storage)
      dec27_reset_records: list[tuple[str, float, float]] = []
      for key, default_bytes, auto_min, auto_max in CYCLE13_AUTOTUNE_RESET_SPECS:
        raw, readable = _read_optional(namespace / key)
        if not readable or raw is None:
          continue
        try:
          val = float(raw.decode("utf-8").strip())
        except (UnicodeDecodeError, ValueError):
          continue
        default_val = float(default_bytes.decode("utf-8"))
        if not math.isfinite(val) or abs(val - default_val) <= 1e-6:
          continue
        hist_entry = latest_hist.get(key)
        if hist_entry is not None and hist_entry[0] == "manual":
          continue
        proven_auto = hist_entry is not None and hist_entry[0] == "auto" and abs(hist_entry[1] - val) <= 0.02
        in_auto_range = (auto_min - 1e-6) <= val <= (auto_max + 1e-6)
        if proven_auto or ((already_enrolled or bool(latest_hist)) and in_auto_range):
          _write_param(namespace, key, default_bytes)
          dec27_reset_records.append((key, val, default_val))
          changed = True
      if dec27_reset_records:
        _append_autotune_reset_history(storage, dec27_reset_records, reason="dec27_cd6_recal_reset")

      csc_raw, csc_readable = _read_optional(namespace / "CurveComfortData")
      if csc_readable and csc_raw is not None:
        try:
          doc = json.loads(csc_raw.decode("utf-8"))
          if isinstance(doc, dict) and doc.get("version") == 1 and isinstance(doc.get("buckets"), dict):
            cleaned_buckets = {
              k: v for k, v in doc["buckets"].items()
              if isinstance(v, dict) and isinstance(v.get("average"), (int, float))
              and math.isfinite(v["average"]) and float(v["average"]) >= 1.95
            }
            if len(cleaned_buckets) < len(doc["buckets"]):
              _write_param(namespace, "CurveComfortData", canonical_json({"version": 1, "buckets": cleaned_buckets}))
              changed = True
        except (UnicodeDecodeError, ValueError, TypeError):
          pass
      _write_complete_marker(storage, "aviator-dec27-cd6-curve-reset-once", namespace, identity)

    if not _marker_complete(chronos_model_marker, identity):
      try:
        from openpilot.common.hardware import PC
        from openpilot.starpilot.models.catalog import DEFAULT_SMALL, GENERATION
        from openpilot.starpilot.models.manager import ROOT as MODEL_ROOT, atomic_json, preferences, read_json, state_lock

        target_model_root = Path(model_root).absolute() if model_root is not None else (
          storage / "models" / GENERATION if PC else MODEL_ROOT
        )
        with state_lock(target_model_root):
          prefs_path = target_model_root / "preferences.json"
          if prefs_path.is_file():
            try:
              raw_prefs = read_json(prefs_path, 16384)
            except (OSError, ValueError):
              raw_prefs = preferences(target_model_root)
            if raw_prefs.get("small") != DEFAULT_SMALL or raw_prefs.get("randomizer"):
              raw_prefs["small"] = DEFAULT_SMALL
              if raw_prefs.get("randomizer"):
                raw_prefs["randomizer"] = False
              atomic_json(prefs_path, raw_prefs)
              changed = True
        _write_complete_marker(storage, "aviator-default-model-chronos-once", namespace, identity)
      except Exception:
        pass

    return changed


def enroll_cd6_ford_defaults(params, cp, storage) -> bool:
  """Enroll StarPilot Controller + Pinion Yaw Sensor once for CD6 Aviator/Explorer only."""
  from opendbc.car.ford.values import FORD_CD6_CARS

  fingerprint = getattr(cp, "carFingerprint", None)
  if fingerprint not in FORD_CD6_CARS:
    return False

  namespace = Path(params.get_param_path()).absolute()
  storage = Path(storage).absolute()
  _outside_params(namespace, storage)
  with _params_lock(namespace):
    identity = {"version": 1, "namespace": str(namespace), "target": str(namespace.resolve(strict=True))}
    marker = storage / "aviator-cd6-defaults-once" / f"{digest(str(namespace).encode())}.json"
    if _marker_complete(marker, identity):
      return False

    changed = False
    for key, target, stock_defaults in CD6_FORD_DEFAULTS:
      raw, readable = _read_optional(namespace / key)
      if readable and (raw is None or raw in stock_defaults):
        _write_param(namespace, key, target)
        changed = True

    _write_complete_marker(storage, "aviator-cd6-defaults-once", namespace, identity)
    return changed


def enroll_cd6_ford_defaults_from_persistent_cp(params, storage) -> bool:
  """Offroad helper for manager_init() when CarParamsPersistent already identifies a CD6 car."""
  try:
    from openpilot.cereal import messaging
    from opendbc.car.structs import car
    from openpilot.starpilot.schema_cache import get_cache

    cp_bytes = get_cache(params, "CarParamsPersistent")
    if cp_bytes is None:
      return False
    cp = messaging.log_from_bytes(cp_bytes, car.CarParams)
    return enroll_cd6_ford_defaults(params, cp, storage)
  except Exception:
    return False
