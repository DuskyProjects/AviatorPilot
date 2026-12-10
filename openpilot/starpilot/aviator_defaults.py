"""One-time AviatorPilot universal & CD6 default settings enrollment.

Applies AviatorPilot's curated out-of-the-box settings once per params namespace
without ever overwriting user-customized settings, corrupt/unreadable saved files,
car-specific tunes, calibrations, or personal credentials.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import tempfile
import uuid

from openpilot.starpilot.lateral import lane_change_preferences as lc_prefs
from openpilot.starpilot.sentry_mode import preferences as sentry_prefs
from openpilot.starpilot.sentry_mode.policy import Settings as SentrySettings
from openpilot.starpilot.software.auto_install import DEFAULT_CRON, InstallSettings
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


def _enroll_auto_install(storage: Path) -> bool:
  settings = InstallSettings(storage / "software" / "auto-install")
  with settings.locked():
    if os.path.lexists(settings.path):
      return False
    value = {
      "version": 1,
      "enabled": True,
      "cron": DEFAULT_CRON,
      "timezone": "UTC",
      "revision": uuid.uuid4().hex,
      "lastAttempt": None,
    }
    settings.write(value)
    return True


def enroll_aviator_defaults(params, storage) -> bool:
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

      # 5. Scheduled offroad auto-install updates (midnight UTC, only if never configured)
      try:
        changed |= _enroll_auto_install(storage)
      except (OSError, ValueError):
        pass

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
