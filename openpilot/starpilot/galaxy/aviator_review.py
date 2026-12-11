"""AviatorPilot Angle Auto-Tune & Drive Review backend for StarPilot Galaxy.

Provides an O(1) cached drive review, live 5-slider tuning surface, and chronological
auto-tune activity feed for all angle-steering Ford & Lincoln platforms (excluding
Transit MK5 LKA_STEERING), while preserving CD6-specific baselines and feature badges
on Lincoln Aviator MK2 and Ford Explorer MK6.

Design invariants:
- GET /api/aviator/review NEVER blocks on rlog decoding; heavy parsing runs in a
  single background daemon thread only while parked and caches results atomically
  to `/data/starpilot/aviator-review-cache.json`.
- Non-Ford / Transit LKA vehicles return `{version: 1, isAviator: False}` in <1 ms
  with zero disk scanning, keeping Galaxy's original torque FLM experience untouched.
- Every slider write snaps to the exact Galaxy manifest grid via `aviator_autotune.SPECS`
  and `snap_to_step(..., clamp_auto=False)`.
"""
from __future__ import annotations

import bz2
from collections import deque
from collections.abc import Callable, Iterable
import io
import json
import math
import os
from pathlib import Path
import re
import statistics
import threading
import time
from typing import Any

from openpilot.starpilot.car.ford.aviator_nextgen_control import FORD_NEXTGEN_CARS
from openpilot.starpilot.car.ford.aviator_autotune import (
  AUTOTUNE_KEYS,
  DEFAULT_DELAY_S,
  ENGAGED_SETTLE_S,
  FORD_LKAS_MAX_CURV,
  FORD_LKAS_MAX_LAT_ACCEL_MPS2,
  KEY_HIGH_DAMPENING,
  KEY_HIGH_SPEED,
  KEY_LANE_CHANGE,
  KEY_LANE_STRENGTH,
  KEY_LOW_SPEED,
  LANE_DROPOUT_GRACE_S,
  LANE_MAX_CURV,
  LANE_MIN_VEGO_MPS,
  LANE_PINGPONG_AMP_M,
  LANE_PINGPONG_MIN_REVERSALS,
  LANE_PINGPONG_MIN_SPACING_S,
  LANE_PINGPONG_WINDOW_S,
  MAX_DELAY_S,
  MAX_DRIVER_TORQUE_NM,
  MIN_DELAY_S,
  MIN_VEGO_MPS,
  SPECS,
  snap_to_step,
)

AVIATOR_FINGERPRINT = "LINCOLN_AVIATOR_MK2"
EXPLORER_FINGERPRINT = "FORD_EXPLORER_MK6"
CD6_FINGERPRINTS = frozenset((AVIATOR_FINGERPRINT, EXPLORER_FINGERPRINT))
NEXTEER_T3T6_FINGERPRINTS = frozenset((
  AVIATOR_FINGERPRINT,
  EXPLORER_FINGERPRINT,
  "FORD_F_150_MK14",
  "FORD_F_150_LIGHTNING_MK1",
  "FORD_EXPEDITION_MK4",
  "LINCOLN_NAVIGATOR_MK4",
  "FORD_RANGER_MK2",
))
FORD_CANFD_FINGERPRINTS = frozenset((
  "FORD_ESCAPE_MK4_5",
  "FORD_EXPEDITION_MK4",
  "LINCOLN_NAVIGATOR_MK4",
  "FORD_F_150_MK14",
  "FORD_F_150_LIGHTNING_MK1",
  "FORD_MONDEO_MK5",
  "FORD_MUSTANG_MACH_E_MK1",
  "FORD_RANGER_MK2",
))
FORD_EV_FINGERPRINTS = frozenset((
  "FORD_F_150_LIGHTNING_MK1",
  "FORD_MUSTANG_MACH_E_MK1",
))
FORD_VEHICLE_LABELS = {
  "LINCOLN_AVIATOR_MK2": "Lincoln Aviator MK2",
  "LINCOLN_NAVIGATOR_MK4": "Lincoln Navigator MK4",
  "FORD_EXPLORER_MK6": "Ford Explorer MK6",
  "FORD_F_150_MK14": "Ford F-150 MK14",
  "FORD_F_150_LIGHTNING_MK1": "Ford F-150 Lightning",
  "FORD_EXPEDITION_MK4": "Ford Expedition MK4",
  "FORD_RANGER_MK2": "Ford Ranger MK2",
  "FORD_MUSTANG_MACH_E_MK1": "Ford Mustang Mach-E",
  "FORD_ESCAPE_MK4": "Ford Escape MK4",
  "FORD_ESCAPE_MK4_5": "Ford Escape MK4.5",
  "FORD_BRONCO_SPORT_MK1": "Ford Bronco Sport",
  "FORD_FOCUS_MK4": "Ford Focus MK4",
  "FORD_MAVERICK_MK1": "Ford Maverick",
  "FORD_EDGE_MK2": "Ford Edge MK2",
  "FORD_MONDEO_MK5": "Ford Mondeo MK5",
}
FORD_ANGLE_FINGERPRINTS = frozenset(FORD_VEHICLE_LABELS.keys())
CD6_VEHICLE_LABELS = {fp: FORD_VEHICLE_LABELS[fp] for fp in CD6_FINGERPRINTS}
_STARPILOT_DEFAULT_FINGERPRINTS = NEXTEER_T3T6_FINGERPRINTS | frozenset(("FORD_MUSTANG_MACH_E_MK1",))
_FALLBACK_LABEL_MATCHES: tuple[tuple[str, str], ...] = (
  ("LINCOLN_AVIATOR_MK2", "LINCOLN_AVIATOR_MK2"),
  ("LINCOLN AVIATOR", "LINCOLN_AVIATOR_MK2"),
  ("LINCOLN_NAVIGATOR_MK4", "LINCOLN_NAVIGATOR_MK4"),
  ("LINCOLN NAVIGATOR", "LINCOLN_NAVIGATOR_MK4"),
  ("FORD_EXPLORER_MK6", "FORD_EXPLORER_MK6"),
  ("FORD EXPLORER", "FORD_EXPLORER_MK6"),
  ("FORD_F_150_LIGHTNING_MK1", "FORD_F_150_LIGHTNING_MK1"),
  ("F-150 LIGHTNING", "FORD_F_150_LIGHTNING_MK1"),
  ("F150 LIGHTNING", "FORD_F_150_LIGHTNING_MK1"),
  ("FORD_F_150_MK14", "FORD_F_150_MK14"),
  ("FORD F-150", "FORD_F_150_MK14"),
  ("FORD F150", "FORD_F_150_MK14"),
  ("FORD_EXPEDITION_MK4", "FORD_EXPEDITION_MK4"),
  ("FORD EXPEDITION", "FORD_EXPEDITION_MK4"),
  ("FORD_RANGER_MK2", "FORD_RANGER_MK2"),
  ("FORD RANGER", "FORD_RANGER_MK2"),
  ("FORD_MUSTANG_MACH_E_MK1", "FORD_MUSTANG_MACH_E_MK1"),
  ("MUSTANG MACH-E", "FORD_MUSTANG_MACH_E_MK1"),
  ("MACH-E", "FORD_MUSTANG_MACH_E_MK1"),
  ("FORD_ESCAPE_MK4_5", "FORD_ESCAPE_MK4_5"),
  ("ESCAPE MK4.5", "FORD_ESCAPE_MK4_5"),
  ("FORD_ESCAPE_MK4", "FORD_ESCAPE_MK4"),
  ("FORD ESCAPE", "FORD_ESCAPE_MK4"),
  ("FORD KUGA", "FORD_ESCAPE_MK4"),
  ("FORD_BRONCO_SPORT_MK1", "FORD_BRONCO_SPORT_MK1"),
  ("BRONCO SPORT", "FORD_BRONCO_SPORT_MK1"),
  ("FORD_FOCUS_MK4", "FORD_FOCUS_MK4"),
  ("FORD FOCUS", "FORD_FOCUS_MK4"),
  ("FORD_MAVERICK_MK1", "FORD_MAVERICK_MK1"),
  ("FORD MAVERICK", "FORD_MAVERICK_MK1"),
  ("FORD_EDGE_MK2", "FORD_EDGE_MK2"),
  ("FORD EDGE", "FORD_EDGE_MK2"),
  ("FORD_MONDEO_MK5", "FORD_MONDEO_MK5"),
  ("FORD MONDEO", "FORD_MONDEO_MK5"),
)
CACHE_SCHEMA_VERSION = 6
CACHE_FILENAME = "aviator-review-cache.json"
HISTORY_FILENAME = "aviator-autotune-history.jsonl"
MAX_HISTORY_ITEMS = 80
MAX_SCAN_SEGMENTS = 72
MAX_SCAN_WALL_S = 180.0
SERIES_MAX_POINTS = 140
SERIES_CADENCE_S = 0.5
SERIES_MAX_GAP_MS = 1200  # strictly under plots.js 1500 ms polyline break limit
SERIES_MIN_CONTIGUOUS_PTS = 16
SERIES_PREFERRED_CLEAN_DUR_S = 20.0

# AviatorPilot verified CD6 baseline values (Drive 17 System-ID + 100% Lane Centering baseline).
AVIATOR_BASELINES: dict[str, float] = {
  KEY_LOW_SPEED: 1.0,
  KEY_HIGH_SPEED: 1.0,
  KEY_HIGH_DAMPENING: 1.0,
  KEY_LANE_CHANGE: 1.0,
  KEY_LANE_STRENGTH: 1.50,  # 100% on StarPilot Galaxy Lane Centering Strength
}
# Neutral baseline for all other angle-steering Ford models (1.0x feel + universal 100% Lane Centering Strength).
FORD_ANGLE_BASELINES: dict[str, float] = {
  KEY_LOW_SPEED: 1.0,
  KEY_HIGH_SPEED: 1.0,
  KEY_HIGH_DAMPENING: 1.0,
  KEY_LANE_CHANGE: 1.0,
  KEY_LANE_STRENGTH: 1.50,  # 100% on StarPilot Galaxy Lane Centering Strength
}


def _baselines_for_vehicle(vehicle_fp: str | None) -> dict[str, float]:
  return AVIATOR_BASELINES if vehicle_fp in CD6_FINGERPRINTS else FORD_ANGLE_BASELINES


def _baseline_summary(vehicle_fp: str | None) -> str:
  b = _baselines_for_vehicle(vehicle_fp)
  return (
    f"Low-Speed {format_slider_value(KEY_LOW_SPEED, b[KEY_LOW_SPEED])}, "
    f"High-Speed {format_slider_value(KEY_HIGH_SPEED, b[KEY_HIGH_SPEED])}, "
    f"High-Speed Straight {format_slider_value(KEY_HIGH_DAMPENING, b[KEY_HIGH_DAMPENING])}, "
    f"Lane Change {format_slider_value(KEY_LANE_CHANGE, b[KEY_LANE_CHANGE])}, "
    f"and Lane Centering Strength to {format_slider_value(KEY_LANE_STRENGTH, b[KEY_LANE_STRENGTH])}"
  )

SLIDER_META: dict[str, dict[str, Any]] = {
  KEY_LOW_SPEED: {
    "label": "Low-Speed Curve Factor",
    "shortLabel": "Low-Speed Factor",
    "description": "Curve authority below 43 mph (city turns, roundabouts, and cloverleaf ramps).",
    "unit": "×",
    "isPercent": False,
    "group": "Angle Steering Feel",
  },
  KEY_HIGH_SPEED: {
    "label": "High-Speed Curve Factor",
    "shortLabel": "High-Speed Factor",
    "description": "Highway curve tracking authority at 49+ mph sweepers.",
    "unit": "×",
    "isPercent": False,
    "group": "Angle Steering Feel",
  },
  KEY_HIGH_DAMPENING: {
    "label": "High-Speed Straight Factor",
    "shortLabel": "High-Speed Straight",
    "description": "Straight-road response at highway speed in Stratosphere Controller. Lower softens weave; higher tightens hold.",
    "unit": "×",
    "isPercent": False,
    "group": "Angle Steering Feel",
  },
  KEY_LANE_CHANGE: {
    "label": "Lane Change Factor",
    "shortLabel": "Lane Change Factor",
    "description": "Steering authority during blinker-assisted lane changes above 34 mph.",
    "unit": "×",
    "isPercent": False,
    "group": "Angle Steering Feel",
  },
  KEY_LANE_STRENGTH: {
    "label": "Lane Centering Strength",
    "shortLabel": "Lane Centering",
    "description": "How firmly Lane Centering holds lane center. Stratosphere Auto-Tune dials this down automatically if straightaway ping-pong appears.",
    "unit": "%",
    "isPercent": True,
    "group": "Lane Centering",
  },
}

_SEGMENT_RE = re.compile(
  r'^(?P<route>(?:[a-f0-9]{8}--[a-f0-9]{10}|[0-9]{4}-[0-9]{2}-[0-9]{2}--[0-9]{2}-[0-9]{2}-[0-9]{2}'
  r'|[a-f0-9]{16}[|_](?:[a-f0-9]{8}--[a-f0-9]{10}|[0-9]{4}-[0-9]{2}-[0-9]{2}--[0-9]{2}-[0-9]{2}-[0-9]{2})))--(?P<num>[0-9]+)$'
)
_AUTOTUNE_LOG_RE = re.compile(
  r'AviatorAutoTune persisted\s+(?P<key>[A-Za-z0-9_]+):\s*(?P<old>-?[0-9.]+)\s*->\s*(?P<new>-?[0-9.]+)(?:\s*\((?P<reason>[^)]*)\))?'
)

_LAG_ALERT_NEEDLES = ("lagging", "commissue", "controlsmismatch", "communication issue", "controls mismatch")


class AviatorReviewError(ValueError):
  pass


def _default_storage_root() -> Path:
  from openpilot.starpilot.storage import starpilot_storage_root
  return starpilot_storage_root()


def _default_log_root() -> Path:
  from openpilot.common.hardware.hw import Paths
  return Path(Paths.log_root())


def format_slider_value(key: str, value: float) -> str:
  if SLIDER_META[key]["isPercent"]:
    return f"{round(float(value) / 0.015)}%"
  step = SPECS[key].step
  decimals = 2 if step < 0.1 else 1
  return f"{float(value):.{decimals}f}×"


def _read_float_param(params: Any, key: str, fallback: float) -> float:
  try:
    raw = params.get(key)
    if raw is None:
      return fallback
    if isinstance(raw, (int, float)):
      val = float(raw)
    elif isinstance(raw, bytes):
      val = float(raw.decode("utf-8").strip())
    else:
      val = float(str(raw).strip())
    return val if math.isfinite(val) else fallback
  except Exception:
    return fallback


def _read_bool_param(params: Any, key: str, fallback: bool = False) -> bool:
  try:
    if hasattr(params, "get_bool"):
      return bool(params.get_bool(key))
    raw = params.get(key)
    if isinstance(raw, bool):
      return raw
    if isinstance(raw, bytes):
      return raw.strip() == b"1"
    if isinstance(raw, str):
      return raw.strip() in ("1", "true", "True")
    return fallback
  except Exception:
    return fallback


def _write_float_param(params: Any, key: str, value: float) -> None:
  rounded = round(float(value), 4)
  try:
    params.put(key, rounded)
    return
  except TypeError:
    pass
  params.put(key, str(rounded))


def _detect_vehicle(params: Any) -> tuple[bool, str | None, bool | None, Any]:
  """Return (is_aviator, vehicle_fingerprint, parked, car_params_or_none)."""
  parked: bool | None = None
  try:
    from openpilot.starpilot.saved_source import read_saved
    offroad_raw, offroad_ok = read_saved(params, "IsOffroad", 8)
    if offroad_ok and offroad_raw in (b"0", b"1"):
      parked = offroad_raw == b"1"
  except Exception:
    try:
      parked = _read_bool_param(params, "IsOffroad", True)
    except Exception:
      parked = None

  # Prefer live CarParams / CarParamsPersistent (matches FlmTrainingResults).
  try:
    from opendbc.car.structs import car
    from openpilot.starpilot.saved_source import read_saved
    from openpilot.starpilot.schema_cache import inspect_cache
    candidates = ("CarParamsPersistent", "CarParams", "CarParamsCache") if parked is not False else (
      "CarParams", "CarParamsPersistent", "CarParamsCache"
    )
    for key in candidates:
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
            return fp in FORD_ANGLE_FINGERPRINTS, fp, parked, cp
      except Exception:
        continue
  except Exception:
    pass

  # Lightweight fallback for tests or fresh boots without capnp CarParams.
  for key in ("VehicleSelection", "SelectedVehicle", "CarModel"):
    try:
      raw = params.get(key)
      if raw:
        text = raw.decode("utf-8", errors="ignore").strip() if isinstance(raw, bytes) else str(raw).strip()
        if text:
          upper = text.upper()
          if "TRANSIT" in upper:
            return False, text, parked, None
          for needle, fp in _FALLBACK_LABEL_MATCHES:
            if needle in upper:
              return True, fp, parked, None
          return False, text, parked, None
    except Exception:
      continue

  return False, None, parked, None


def _resolve_controller(params: Any, vehicle_fp: str) -> tuple[int, str, bool]:
  """Return (effective_code, label, is_curvature) matching controller_selection.py encoding."""
  is_cd6 = vehicle_fp in CD6_FINGERPRINTS
  if hasattr(params, "get_param_path"):
    from openpilot.starpilot.car.ford.controller_selection import read_controller
    choice, _, readable = read_controller(None, params)
    if not readable or choice is None:
      return -1, "Unavailable (invalid Ford lateral setting)", False
    return 3, ("Stratosphere Controller (100 Hz)" if is_cd6 else "Stratosphere Controller (20 Hz)"), False
  raw = params.get("FordPrefLateralControl")
  if raw is None or raw in (b"0", b"1", b"2", b"3", "0", "1", "2", "3", 0, 1, 2, 3):
    return 3, ("Stratosphere Controller (100 Hz)" if is_cd6 else "Stratosphere Controller (20 Hz)"), False
  return -1, "Unavailable (invalid Ford lateral setting)", False


def _read_auto_learn_status(params: Any, cp: Any, *, is_curvature: bool = False) -> bool:
  if is_curvature or _read_bool_param(params, "SafeMode", False):
    return False
  if cp is not None:
    try:
      from openpilot.starpilot.lateral.learning_preferences import read_preference
      pref = read_preference(params, cp)
      if pref.valid:
        return bool(pref.enabled)
    except Exception:
      pass
  return not _read_bool_param(params, "ForceAutoTuneOff", False)


def _controller_mode_label(params: Any, vehicle_fp: str = AVIATOR_FINGERPRINT) -> str:
  return _resolve_controller(params, vehicle_fp)[1]


def _read_history_file(path: Path) -> list[dict[str, Any]]:
  if not path.is_file():
    return []
  items: list[dict[str, Any]] = []
  try:
    for line in path.read_text(encoding="utf-8", errors="ignore").splitlines():
      line = line.strip()
      if not line:
        continue
      try:
        row = json.loads(line)
      except ValueError:
        continue
      key = row.get("key")
      if key not in SPECS:
        continue
      try:
        old_val = float(row["old"])
        new_val = float(row["new"])
        ts = float(row.get("ts") or 0.0)
      except (KeyError, TypeError, ValueError):
        continue
      items.append({
        "ts": ts,
        "key": key,
        "label": SLIDER_META[key]["shortLabel"],
        "old": round(old_val, 4),
        "new": round(new_val, 4),
        "oldText": format_slider_value(key, old_val),
        "newText": format_slider_value(key, new_val),
        "reason": str(row.get("reason") or ""),
        "source": str(row.get("source") or "auto"),
        "routeId": row.get("routeId"),
      })
  except OSError:
    return []
  return items


def _append_history_file(path: Path, key: str, old_val: float, new_val: float, reason: str, *, source: str = "manual") -> None:
  try:
    path.parent.mkdir(parents=True, exist_ok=True)
    record = json.dumps({
      "ts": round(time.time(), 1),
      "key": key,
      "old": round(float(old_val), 4),
      "new": round(float(new_val), 4),
      "reason": reason,
      "source": source,
    }, separators=(",", ":")) + "\n"
    with path.open("a", encoding="utf-8") as handle:
      handle.write(record)
  except OSError:
    pass


def _merge_history(disk_items: list[dict[str, Any]], route_items: list[dict[str, Any]]) -> list[dict[str, Any]]:
  merged: list[dict[str, Any]] = []
  seen: set[tuple[str, float, float, int]] = set()
  for item in [*disk_items, *route_items]:
    bucket_ts = int(round(float(item.get("ts") or 0.0) / 10.0))
    sig = (str(item["key"]), round(float(item["old"]), 4), round(float(item["new"]), 4), bucket_ts)
    if sig in seen:
      continue
    seen.add(sig)
    merged.append(item)
  merged.sort(key=lambda row: (float(row.get("ts") or 0.0), str(row.get("key"))), reverse=True)
  return merged[:MAX_HISTORY_ITEMS]


def _discover_latest_route(log_root: Path) -> tuple[str | None, list[tuple[int, Path]]]:
  """Find the newest closed route directory group in log_root."""
  if not log_root.is_dir():
    return None, []
  routes: dict[str, list[tuple[int, Path, float]]] = {}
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
        try:
          with os.scandir(seg_dir) as files:
            for item in files:
              if item.name.endswith(".lock"):
                locked = True
                break
              if item.name in ("rlog.zst", "rlog.bz2") and item.is_file(follow_symlinks=False):
                rlog_path = Path(item.path)
                rlog_mtime = item.stat(follow_symlinks=False).st_mtime
        except OSError:
          continue
        if locked or rlog_path is None:
          continue
        route_id = match.group("route")
        seg_num = int(match.group("num"))
        routes.setdefault(route_id, []).append((seg_num, rlog_path, rlog_mtime))
  except OSError:
    return None, []

  if not routes:
    return None, []

  # Prefer routes with >= 2 segments if available; otherwise take the newest route.
  ranked = sorted(
    routes.items(),
    key=lambda kv: (len(kv[1]) >= 2, max(item[2] for item in kv[1]), len(kv[1])),
    reverse=True,
  )
  route_id, seg_rows = ranked[0]
  seg_rows.sort(key=lambda row: row[0])
  return route_id, [(num, path) for num, path, _ in seg_rows]


def _iter_rlog_events(path: Path) -> Iterable[Any]:
  """Stream Cereal log.Event records from a closed rlog.zst or rlog.bz2 file."""
  import zstandard as zstd
  from openpilot.cereal import log

  raw = path.read_bytes()
  if path.name.endswith(".zst"):
    dctx = zstd.ZstdDecompressor()
    with dctx.stream_reader(io.BytesIO(raw)) as reader:
      data = reader.read()
  elif path.name.endswith(".bz2"):
    data = bz2.decompress(raw)
  else:
    data = raw
  return log.Event.read_multiple_bytes(data, traversal_limit_in_words=1_000_000)


def _bucket_verdict(
  samples: int,
  ratio: float | None,
  *,
  lkas_limited: int = 0,
  takeover_samples: int = 0,
) -> str:
  if samples < 15 or ratio is None:
    if lkas_limited >= 15:
      return "At LKAS limit"
    if takeover_samples >= 15:
      return "Driver takeover"
    return "Few samples"
  if 0.94 <= ratio <= 1.06:
    return "On target"
  if ratio < 0.94:
    return "Slight understeer"
  return "Slight oversteer"


def _downsample_series(points: list[dict[str, Any]], max_points: int = SERIES_MAX_POINTS) -> list[dict[str, Any]]:
  if len(points) <= max_points:
    return points
  step = (len(points) - 1) / float(max_points - 1)
  return [points[int(round(i * step))] for i in range(max_points)]


def _split_contiguous_runs(points: list[dict[str, Any]], max_gap_ms: int = SERIES_MAX_GAP_MS) -> list[list[dict[str, Any]]]:
  """Split a time-ordered series into gap-free contiguous runs so PlotGraph renders one solid line."""
  if not points:
    return []
  runs: list[list[dict[str, Any]]] = []
  cur: list[dict[str, Any]] = [points[0]]
  for pt in points[1:]:
    if pt["at"] - cur[-1]["at"] > max_gap_ms:
      runs.append(cur)
      cur = [pt]
    else:
      cur.append(pt)
  runs.append(cur)
  return runs


def _rezero_series(points: list[dict[str, Any]]) -> list[dict[str, Any]]:
  if not points:
    return []
  t0 = points[0]["at"]
  return [{**pt, "at": pt["at"] - t0} for pt in points]


def _run_duration_s(points: list[dict[str, Any]]) -> float:
  if len(points) < 2:
    return 0.0
  return max(0.0, (points[-1]["at"] - points[0]["at"]) / 1000.0)


def _score_curvature_run(run: list[dict[str, Any]]) -> float:
  """Score a gap-free curvature run, rewarding sustained curves without letting single spikes dominate."""
  if len(run) < SERIES_MIN_CONTIGUOUS_PTS:
    return -1.0
  dur_s = _run_duration_s(run)
  if dur_s < 7.0:
    return -1.0
  # Cap per-sample curvature at 10 /km (0.010 rad/m) so a single tight turn doesn't beat a full 45-60s curved clip
  energy = sum(min(abs(float(p["desired"])) * 1e-3, 0.010) ** 2 for p in run)
  if energy <= 1e-9:
    return -1.0
  curved_pts = sum(1 for p in run if abs(float(p["desired"])) >= 0.5)
  dur_weight = min(dur_s / 30.0, 1.5)
  curve_bonus = 1.0 if curved_pts >= 4 else 0.25
  return energy * dur_weight * curve_bonus


def _parse_autotune_log_event(msg_text: str, route_id: str, fallback_ts: float) -> dict[str, Any] | None:
  if "AviatorAutoTune persisted" not in msg_text:
    return None
  ts = fallback_ts
  body = msg_text
  if msg_text.startswith("{"):
    try:
      parsed = json.loads(msg_text)
      if isinstance(parsed, dict):
        if isinstance(parsed.get("created"), (int, float)):
          ts = float(parsed["created"])
        msg = parsed.get("msg")
        if isinstance(msg, str):
          body = msg
    except ValueError:
      pass
  match = _AUTOTUNE_LOG_RE.search(body)
  if not match:
    return None
  key = match.group("key")
  if key not in SPECS:
    return None
  try:
    old_val = float(match.group("old"))
    new_val = float(match.group("new"))
  except ValueError:
    return None
  return {
    "ts": round(ts, 1),
    "key": key,
    "label": SLIDER_META[key]["shortLabel"],
    "old": round(old_val, 4),
    "new": round(new_val, 4),
    "oldText": format_slider_value(key, old_val),
    "newText": format_slider_value(key, new_val),
    "reason": (match.group("reason") or "").strip(),
    "source": "auto",
    "routeId": route_id,
  }


def analyze_route_segments(
  route_id: str,
  segments: list[tuple[int, Path]],
  *,
  events_loader: Callable[[Path], Iterable[Any]] = _iter_rlog_events,
  progress_cb: Callable[[int, int], None] | None = None,
  deadline_s: float = MAX_SCAN_WALL_S,
  vehicle_fp: str | None = None,
  preserve_order: bool = False,
) -> dict[str, Any]:
  """Analyze a route's rlog segments into a compact Stratosphere Angle Drive Review summary."""
  t_start = time.monotonic()
  selected = segments[:MAX_SCAN_SEGMENTS] if preserve_order else segments[-MAX_SCAN_SEGMENTS:]
  total_segs = len(selected)
  is_cd6 = (vehicle_fp is None) or (vehicle_fp in CD6_FINGERPRINTS)
  city_min_curv = 0.0012 if is_cd6 else 0.0022
  hwy_min_curv = 0.0010 if is_cd6 else 0.0015
  hwy_straight_max_curv = 0.00042

  duration_s = 0.0
  lat_active_s = 0.0
  long_active_s = 0.0
  max_speed_mps = 0.0
  long_plan_samples = 0
  long_exp_samples = 0
  long_no_throttle_samples = 0
  long_source_counts: dict[str, int] = {}
  under_set_samples = 0
  under_set_a_target_sum = 0.0
  under_set_a_ego_sum = 0.0
  steer_fault_episodes = 0
  steer_fault_active_episodes = 0
  panda_fault_episodes = 0
  lag_alert_episodes = 0
  delay_samples: list[float] = []

  # Curve tracking accumulators:
  # [samples, sum_cmd_meas, sum_cmd_sq, sum_err_sq, sum_meas_sq, sum_cmd, sum_meas, duration_s]
  buckets: dict[str, list[float]] = {
    "gentle": [0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "medium": [0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "sharp": [0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
  }
  bucket_lkas_limited: dict[str, int] = {"gentle": 0, "medium": 0, "sharp": 0}
  bucket_takeovers: dict[str, int] = {"gentle": 0, "medium": 0, "sharp": 0}
  total_lkas_limited = 0
  total_takeovers = 0
  # Speed-regime plant ID accumulators aligned with AviatorAngleAutoTuner regimes
  regimes: dict[str, list[float]] = {
    "hwyStraight": [0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "hwyCurve": [0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    "cityCurve": [0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
  }
  total_curve = [0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

  # O(1) residual phase-lag sweep (-240..+240 ms in 30 ms steps around liveDelay) on clean curved frames
  lag_offsets_ms = (-240, -210, -180, -150, -120, -90, -60, -30, 0, 30, 60, 90, 120, 150, 180, 210, 240)
  lag_sweep: list[list[float]] = [[0, 0.0, 0.0, 0.0] for _ in lag_offsets_ms]  # [n, cm, c2, m2]

  # Lane centering & straightaway weave accumulators
  lane_offsets_cm: list[float] = []
  lane_ping_pong_episodes = 0
  curv_ping_pong_episodes = 0

  # Vision stop-sign & ForceStop accumulators
  vision_stop_detections = 0
  vision_stop_confirmations = 0
  vision_stop_cadences_ms: list[float] = []
  force_stop_braking_count = 0
  force_stop_hold_count = 0

  # Best plot windows (strictly gap-free contiguous clips so PlotGraph never fragments into islands)
  best_clean_curv_score = -1.0
  best_clean_curv_seg = None
  best_clean_curv_points: list[dict[str, Any]] = []
  best_clean_curv_des_trace: list[tuple[int, float]] = []

  best_active_curv_score = -1.0
  best_active_curv_seg = None
  best_active_curv_points: list[dict[str, Any]] = []
  best_active_curv_des_trace: list[tuple[int, float]] = []

  best_clean_lane_score = -1
  best_clean_lane_seg = None
  best_clean_lane_points: list[dict[str, Any]] = []

  best_active_lane_score = -1
  best_active_lane_seg = None
  best_active_lane_points: list[dict[str, Any]] = []

  autotune_events: list[dict[str, Any]] = []
  bookmarks: list[dict[str, Any]] = []
  longitudinal_events: list[dict[str, Any]] = []
  lateral_events: list[dict[str, Any]] = []
  aol_drops: list[dict[str, Any]] = []
  from openpilot.starpilot.galaxy.plant_sysid import PlantSysIdAccumulator
  sysid = PlantSysIdAccumulator()
  segments_scanned = 0

  for idx, (seg_num, seg_path) in enumerate(selected, 1):
    if idx > 1 and (time.monotonic() - t_start) > deadline_s:
      break
    if progress_cb is not None:
      progress_cb(idx - 1, total_segs)

    try:
      seg_mtime = seg_path.stat().st_mtime if seg_path.exists() else time.time()
    except OSError:
      seg_mtime = time.time()

    def _load_segment_events(path: Path) -> Iterable[Any] | None:
      try:
        return events_loader(path)
      except Exception:
        # If a truncated trailing rlog.zst fails decompression (e.g. ignition-off power loss),
        # fall back to sibling qlog.* when available so the segment isn't completely lost.
        if path.name.startswith("rlog."):
          for fallback_name in ("qlog.zst", "qlog.bz2"):
            qpath = path.parent / fallback_name
            if qpath.is_file():
              try:
                return events_loader(qpath)
              except Exception:
                pass
        return None

    events = _load_segment_events(seg_path)
    if events is None:
      continue

    seg_had_events = False
    sysid.start_segment()
    seg_first_t: float | None = None
    seg_last_t: float | None = None
    last_ctrl_t: float | None = None
    last_lat_active_t: float = -1e9

    v_ego = 0.0
    a_ego = 0.0
    v_cruise_mps: float | None = None
    exp_mode_now: bool | None = None
    steering_pressed = False
    steering_torque = 0.0
    brake_pressed = False
    gas_pressed = False
    cruise_avail = False
    cruise_en = False
    recent_buttons: list[str] = []
    recent_buttons_t = -1e9
    last_events: list[str] = []
    axis_mode = ""
    axis_fault = ""
    axis_lat = False
    axis_long = False
    axis_ack = False
    panda_controls: bool | None = None
    lat_active = False
    prev_lat_active = False
    long_active = False
    prev_long_active = False
    last_aol_drop_t = -1e9
    desired_curv = 0.0
    model_des_curv: float | None = None
    roll_rad: float | None = None
    actual_curv_last = 0.0
    last_lat_drift_t = -1e9
    live_delay_s = DEFAULT_DELAY_S
    a_target = 0.0
    plan_should_stop = False
    long_source = ""
    fs_braking = False
    fs_holding = False
    horizon_m: float | None = None
    model_should_stop = False
    lead_present = False
    lead_radar = False
    lead_dist_m: float | None = None
    lead_v_mps: float | None = None
    prev_fs_braking = False
    prev_fs_holding = False
    prev_fcw = False
    last_long_ev_t: dict[str, float] = {}

    def _snapshot(kind: str, at_t_s: float) -> dict[str, Any]:
      rel_s = round(max(0.0, at_t_s - seg_first_t), 1) if seg_first_t is not None else 0.0
      return {
        "kind": kind,
        "seg": seg_num,
        "atS": rel_s,
        "speedMph": round(v_ego * 2.23693629, 1),
        "longActive": long_active,
        "latActive": lat_active,
        "aTarget": round(a_target, 2),
        "shouldStop": plan_should_stop,
        "forceStopBraking": fs_braking,
        "forceStopHolding": fs_holding,
        "longSource": long_source or None,
        "horizonM": round(horizon_m, 1) if horizon_m is not None else None,
        "modelShouldStop": model_should_stop,
        "leadPresent": lead_present,
        "leadRadar": lead_radar if lead_present else None,
        "leadDistM": round(lead_dist_m, 1) if (lead_present and lead_dist_m is not None) else None,
        "leadSpeedMph": round(lead_v_mps * 2.23693629, 1) if (lead_present and lead_v_mps is not None) else None,
        "brakePressed": brake_pressed,
        "gasPressed": gas_pressed,
      }

    def _record_long_ev(kind: str, at_t_s: float) -> None:
      if len(longitudinal_events) >= 20:
        return
      if at_t_s - last_long_ev_t.get(kind, -1e9) < 2.0:
        return
      last_long_ev_t[kind] = at_t_s
      longitudinal_events.append(_snapshot(kind, at_t_s))

    prev_steer_fault = False
    prev_panda_fault = False
    prev_lag_alert = False

    # O(1) delay lookup buffer: (t_s, desired_curv, clean_settled, v_ego)
    cmd_buf: deque[tuple[float, float, bool, float]] = deque(maxlen=260)
    lag_buf: deque[tuple[float, float]] = deque(maxlen=260)
    last_lag_sample_t = -1e9
    clean_since_t: float | None = None

    # Per-segment DC-removed lane-sway ping-pong state (catches biased lane waves as well as zero-crossing)
    lane_reversals: deque[tuple[float, int]] = deque(maxlen=16)
    lane_last_sign = 0
    lane_last_valid_t = -1e9
    lane_last_episode_t = -1e9
    lane_dc_m: float | None = None

    # Per-segment DC-removed straightaway curvature weave state (mirrors AviatorPingPongDamper)
    curv_reversals: deque[tuple[float, int]] = deque(maxlen=16)
    curv_last_sign = 0
    curv_last_valid_t = -1e9
    curv_last_episode_t = -1e9
    curv_dc: float | None = None
    road_k_dc: float | None = None
    road_straight_now = True

    # Per-segment vision stop-sign tracker (mirrors stop_observation.py 1.5 s max age & 0.5 s span)
    last_stop_frame_id = -1
    prev_stop_obs_ns = 0
    stop_first_seen_ns = 0
    last_stop_confirm_t = -1e9
    last_stop_seen_t = -1e9

    seg_des_trace: list[tuple[int, float]] = []
    last_des_trace_t = -1e9

    seg_clean_curv_points: list[dict[str, Any]] = []
    last_clean_curv_t = -1e9

    seg_active_curv_points: list[dict[str, Any]] = []
    last_active_curv_t = -1e9

    seg_clean_lane_points: list[dict[str, Any]] = []
    last_clean_lane_t = -1e9

    seg_active_lane_points: list[dict[str, Any]] = []
    last_active_lane_t = -1e9

    ev_count = 0
    deadline_hit = False
    yield_gil = events_loader is _iter_rlog_events
    try:
      for event in events:
        ev_count += 1
        if (ev_count & 2047) == 0:
          if yield_gil:
            # Release the Python GIL briefly (~2 ms every ~2048 capnp events) so Galaxy's
            # ThreadingHTTPServer never stalls or times out other tabs while scanning rlogs.
            time.sleep(0.002)
          if (idx > 1 or (deadline_s <= 15.0 and ev_count >= 16384)) and (time.monotonic() - t_start) > deadline_s:
            deadline_hit = True
            break
        seg_had_events = True
        which = event.which()
        if which not in (
          "carState", "controlsState", "carControl", "modelV2",
          "pandaStates", "selfdriveState", "lateralDelay", "liveDelay", "logMessage",
          "longitudinalPlan", "starpilotLongitudinalPlan", "radarState", "userBookmark",
          "slcVisionObservation", "sendcan", "can", "vehicleParameters", "liveParameters",
          "aolAxisState", "onroadEvents",
        ):
          continue

        t_s = float(event.logMonoTime) * 1e-9
        if seg_first_t is None and t_s > 0:
          seg_first_t = t_s
        if t_s > 0:
          seg_last_t = t_s

        if which == "sendcan":
          sysid.observe_sendcan(t_s, event.sendcan)
          continue

        if which == "can":
          sysid.observe_can(event.can, lat_active=lat_active, t_s=t_s)
          continue

        if which == "carState":
          cs = event.carState
          v_ego = float(cs.vEgo)
          ae_val = float(getattr(cs, "aEgo", 0.0))
          a_ego = ae_val if math.isfinite(ae_val) else 0.0
          vc_kph = float(getattr(cs, "vCruise", float("nan")))
          cs_speed = float(getattr(getattr(cs, "cruiseState", None), "speed", float("nan")))
          if math.isfinite(vc_kph) and 1.0 <= vc_kph <= 250.0:
            v_cruise_mps = vc_kph / 3.6
          elif math.isfinite(cs_speed) and 0.5 <= cs_speed <= 70.0:
            v_cruise_mps = cs_speed
          if v_ego > max_speed_mps and v_ego < 90.0:
            max_speed_mps = v_ego
          steering_pressed = bool(cs.steeringPressed)
          tq_val = float(getattr(cs, "steeringTorque", 0.0))
          steering_torque = tq_val if math.isfinite(tq_val) else 0.0
          brake_pressed = bool(getattr(cs, "brakePressed", False))
          gas_pressed = bool(getattr(cs, "gasPressed", False))
          cstate = getattr(cs, "cruiseState", None)
          if cstate is not None:
            cruise_avail = bool(getattr(cstate, "available", False))
            cruise_en = bool(getattr(cstate, "enabled", False))
          bevs = getattr(cs, "buttonEvents", ()) or ()
          if bevs:
            recent_buttons = [f"{getattr(b, 'type', '')}:{'1' if getattr(b, 'pressed', False) else '0'}" for b in bevs][:4]
            recent_buttons_t = t_s
          sf = bool(cs.steerFaultTemporary or cs.steerFaultPermanent)
          if sf and not prev_steer_fault:
            steer_fault_episodes += 1
            if lat_active or (t_s > 0.0 and (t_s - last_lat_active_t) <= 0.6):
              steer_fault_active_episodes += 1
          prev_steer_fault = sf
          sysid.observe_car_state(
            t_s,
            v_ego=v_ego,
            yaw_rate=float(getattr(cs, "yawRate", 0.0)),
            steering_angle_deg=float(getattr(cs, "steeringAngleDeg", 0.0)),
            standstill=bool(getattr(cs, "standstill", False)),
            a_ego=float(getattr(cs, "aEgo", 0.0)),
            gas_pressed=gas_pressed,
            brake_pressed=brake_pressed,
          )

        elif which == "aolAxisState":
          ax = event.aolAxisState
          axis_mode = str(getattr(ax, "mode", "") or "")
          axis_fault = str(getattr(ax, "faultReason", "") or "")
          axis_lat = bool(getattr(ax, "lateralActive", False))
          axis_long = bool(getattr(ax, "longitudinalActive", False))
          axis_ack = bool(getattr(ax, "nativeAcknowledged", False))

        elif which == "onroadEvents":
          evs = event.onroadEvents or ()
          last_events = [str(getattr(e, "name", "")) for e in evs if getattr(e, "name", None)][:6]

        elif which == "carControl":
          cc = event.carControl
          new_lat = bool(cc.latActive)
          new_long = bool(getattr(cc, "longActive", False))
          if prev_lat_active and not new_lat and cruise_avail and len(aol_drops) < 16 and (t_s - last_aol_drop_t) >= 0.5:
            last_aol_drop_t = t_s
            rel_s = round(max(0.0, t_s - seg_first_t), 1) if seg_first_t is not None else 0.0
            aol_drops.append({
              "seg": seg_num,
              "atS": rel_s,
              "speedMph": round(v_ego * 2.23693629, 1),
              "longActiveBefore": prev_long_active,
              "longActiveAfter": new_long,
              "cruiseAvail": cruise_avail,
              "cruiseEn": cruise_en,
              "brake": brake_pressed,
              "gas": gas_pressed,
              "steerFault": prev_steer_fault,
              "buttons": recent_buttons if (t_s - recent_buttons_t) <= 0.5 else [],
              "events": last_events,
              "axisMode": axis_mode or None,
              "axisFault": axis_fault or None,
              "axisLat": axis_lat,
              "axisLong": axis_long,
              "axisAck": axis_ack,
              "pandaControls": panda_controls,
            })
          prev_lat_active = new_lat
          prev_long_active = new_long
          lat_active = new_lat
          if lat_active and t_s > 0.0:
            last_lat_active_t = t_s
          long_active = new_long

        elif which == "longitudinalPlan":
          lp = event.longitudinalPlan
          a_val = float(getattr(lp, "aTarget", 0.0))
          if math.isfinite(a_val):
            a_target = a_val
          plan_should_stop = bool(getattr(lp, "shouldStop", False))
          long_source = str(getattr(lp, "longitudinalPlanSource", "") or "")
          if long_active:
            long_plan_samples += 1
            if exp_mode_now is True:
              long_exp_samples += 1
            if not bool(getattr(lp, "allowThrottle", True)):
              long_no_throttle_samples += 1
            if long_source:
              long_source_counts[long_source] = long_source_counts.get(long_source, 0) + 1
            if (not lead_present and not brake_pressed and not gas_pressed and not fs_braking
                and v_ego >= 5.0 and v_cruise_mps is not None and (v_cruise_mps - v_ego) > 2.0):
              under_set_samples += 1
              under_set_a_target_sum += a_target
              under_set_a_ego_sum += a_ego
          fcw_now = bool(getattr(lp, "fcw", False))
          if fcw_now and not prev_fcw:
            _record_long_ev("fcw", t_s)
          prev_fcw = fcw_now
          if (long_active and not lead_present and not brake_pressed and not gas_pressed
              and not fs_braking and (t_s - last_stop_seen_t) > 4.0
              and v_ego >= 6.0 and a_target <= -1.4):
            _record_long_ev("phantom_brake_candidate", t_s)
          sysid.observe_long_plan(t_s, long_active=long_active, a_target=a_target, should_stop=plan_should_stop)

        elif which == "starpilotLongitudinalPlan":
          slp = event.starpilotLongitudinalPlan
          fs_braking = bool(getattr(slp, "forceStopBraking", False))
          fs_holding = bool(getattr(slp, "forceStopHolding", False))
          if fs_braking and not prev_fs_braking:
            force_stop_braking_count += 1
            _record_long_ev("force_stop_braking", t_s)
          if fs_holding and not prev_fs_holding:
            force_stop_hold_count += 1
            _record_long_ev("force_stop_hold", t_s)
          prev_fs_braking = fs_braking
          prev_fs_holding = fs_holding

        elif which == "slcVisionObservation":
          vis = getattr(event.slcVisionObservation, "vision", None)
          ss_msg = getattr(vis, "stopSigns", None) if vis is not None else None
          if ss_msg is not None and str(getattr(ss_msg, "status", "")) == "valid":
            fid = int(getattr(ss_msg, "frameId", -1))
            if fid != last_stop_frame_id:
              last_stop_frame_id = fid
              dets = getattr(ss_msg, "detections", ()) or ()
              strong = [float(getattr(d, "confidence", 0.0)) for d in dets if float(getattr(d, "confidence", 0.0)) >= 0.70]
              if strong:
                vision_stop_detections += 1
                last_stop_seen_t = t_s
                obs_ns = int(getattr(ss_msg, "observedMonoTime", 0))
                if obs_ns > 0 and prev_stop_obs_ns > 0:
                  gap_ns = obs_ns - prev_stop_obs_ns
                  if 100_000_000 <= gap_ns <= 4_000_000_000 and len(vision_stop_cadences_ms) < 200:
                    vision_stop_cadences_ms.append(gap_ns * 1e-6)
                  if 100_000_000 <= gap_ns < 1_500_000_000:
                    if stop_first_seen_ns == 0:
                      stop_first_seen_ns = prev_stop_obs_ns
                    if (obs_ns - stop_first_seen_ns) >= 500_000_000 and (t_s - last_stop_confirm_t) >= 6.0:
                      vision_stop_confirmations += 1
                      last_stop_confirm_t = t_s
                  else:
                    stop_first_seen_ns = obs_ns
                elif obs_ns > 0:
                  stop_first_seen_ns = obs_ns
                if obs_ns > 0:
                  prev_stop_obs_ns = obs_ns
              else:
                stop_first_seen_ns = 0

        elif which == "radarState":
          lead = getattr(event.radarState, "leadOne", None)
          if lead is not None and bool(getattr(lead, "present", False)):
            d_val = float(getattr(lead, "dRel", float("nan")))
            vl_val = float(getattr(lead, "vLead", float("nan")))
            lead_present = True
            lead_radar = bool(getattr(lead, "radar", False))
            lead_dist_m = d_val if math.isfinite(d_val) else None
            lead_v_mps = vl_val if math.isfinite(vl_val) else None
          else:
            lead_present = False
            lead_radar = False
            lead_dist_m = None
            lead_v_mps = None

        elif which == "userBookmark":
          if len(bookmarks) < 16:
            bookmarks.append(_snapshot("user_bookmark", t_s))

        elif which in ("vehicleParameters", "liveParameters"):
          vp = event.vehicleParameters if which == "vehicleParameters" else event.liveParameters
          rv = float(getattr(vp, "roll", float("nan")))
          if math.isfinite(rv) and abs(rv) < 0.5:
            roll_rad = rv

        elif which in ("lateralDelay", "liveDelay"):
          msg = event.lateralDelay if which == "lateralDelay" else event.liveDelay
          d = float(msg.lateralDelay)
          if MIN_DELAY_S <= d <= MAX_DELAY_S:
            live_delay_s = d
            if len(delay_samples) < 2000:
              delay_samples.append(d)

        elif which == "pandaStates":
          any_fault = False
          any_controls = False
          for ps in event.pandaStates:
            if bool(getattr(ps, "controlsAllowed", False)):
              any_controls = True
            fs = str(getattr(ps, "faultStatus", "none"))
            faults = getattr(ps, "faults", ())
            if (fs and fs != "none") or len(faults) > 0:
              any_fault = True
          panda_controls = any_controls if len(event.pandaStates) > 0 else panda_controls
          if any_fault and not prev_panda_fault:
            panda_fault_episodes += 1
          prev_panda_fault = any_fault

        elif which == "selfdriveState":
          ss = event.selfdriveState
          em_val = getattr(ss, "experimentalMode", None)
          if isinstance(em_val, bool):
            exp_mode_now = em_val
          text = " ".join(str(getattr(ss, f, "") or "") for f in ("alertText1", "alertText2", "alertType")).lower()
          is_lag = any(needle in text for needle in _LAG_ALERT_NEEDLES)
          if is_lag and not prev_lag_alert:
            lag_alert_episodes += 1
          prev_lag_alert = is_lag

        elif which == "controlsState":
          ctrl = event.controlsState
          dt = (t_s - last_ctrl_t) if (last_ctrl_t is not None and 0.0 < (t_s - last_ctrl_t) <= 0.2) else 0.01
          last_ctrl_t = t_s
          if lat_active:
            lat_active_s += dt
          if long_active:
            long_active_s += dt

          desired_curv = float(ctrl.desiredCurvature)
          actual_curv = float(ctrl.curvature)
          if not (math.isfinite(desired_curv) and math.isfinite(actual_curv)):
            continue
          actual_curv_last = actual_curv

          # Track continuous clean hands-free steering (mirroring AviatorAngleAutoTuner settle gate
          # so driver takeovers & post-override exits on tight turns never pollute tracking stats).
          is_clean_now = (
            lat_active
            and not steering_pressed
            and abs(steering_torque) < MAX_DRIVER_TORQUE_NM
            and v_ego >= MIN_VEGO_MPS
          )
          if is_clean_now:
            if clean_since_t is None:
              clean_since_t = t_s
          else:
            clean_since_t = None
          settled_now = (clean_since_t is not None) and ((t_s - clean_since_t) >= ENGAGED_SETTLE_S)
          sysid.observe_controls(
            t_s,
            desired_curv=desired_curv,
            actual_curv=actual_curv,
            v_ego=v_ego,
            clean_settled=bool(is_clean_now and settled_now),
            live_delay_s=live_delay_s,
          )

          cmd_buf.append((t_s, desired_curv, settled_now, v_ego))
          lag_buf.append((t_s, desired_curv))
          min_lag_t = t_s - live_delay_s - 0.35
          while len(lag_buf) > 1 and lag_buf[1][0] <= min_lag_t:
            lag_buf.popleft()

          if seg_first_t is not None and (t_s - last_des_trace_t) >= 0.095:
            last_des_trace_t = t_s
            seg_des_trace.append((int(round((t_s - seg_first_t) * 1000.0)), desired_curv))

          # Straightaway curvature weave check (mirrors AviatorPingPongDamper speed-scheduled threshold)
          if lat_active and not steering_pressed and v_ego >= 11.0 and road_straight_now and abs(actual_curv) <= 0.0012:
            curv_last_valid_t = t_s
            if curv_dc is None:
              curv_dc = actual_curv
            else:
              curv_dc += (dt / (8.0 + dt)) * (actual_curv - curv_dc)
            ac_k = actual_curv - curv_dc
            frac_h = max(0.0, min(1.0, (v_ego - 18.0) / 8.0))
            k_thresh = 0.00016 + frac_h * (0.00011 - 0.00016)
            if abs(ac_k) >= k_thresh:
              k_sign = 1 if ac_k > 0.0 else -1
              if curv_last_sign != 0 and k_sign != curv_last_sign:
                if not curv_reversals or (t_s - curv_reversals[-1][0]) >= 0.50:
                  curv_reversals.append((t_s, k_sign))
              curv_last_sign = k_sign
              while curv_reversals and (t_s - curv_reversals[0][0]) > 14.0:
                curv_reversals.popleft()
              if len(curv_reversals) >= 4 and (t_s - curv_last_episode_t) > 14.0:
                curv_ping_pong_episodes += 1
                curv_last_episode_t = t_s
                curv_reversals.clear()
          elif (t_s - curv_last_valid_t) > 0.8:
            curv_reversals.clear()
            curv_last_sign = 0
            curv_dc = None

          # Delay-align commanded curvature to actual curvature (O(1) pop-left).
          target_t = t_s - live_delay_s
          while len(cmd_buf) > 1 and cmd_buf[1][0] <= target_t:
            cmd_buf.popleft()
          aligned_entry = cmd_buf[0] if (cmd_buf and abs(cmd_buf[0][0] - target_t) <= 0.15) else None
          aligned_cmd = aligned_entry[1] if aligned_entry is not None else None

          if aligned_entry is not None and aligned_cmd is not None:
            _, _, cmd_settled, cmd_v_ego = aligned_entry
            abs_cmd = abs(aligned_cmd)
            if abs_cmd >= 0.0005:
              bname = "gentle" if abs_cmd < 0.0015 else ("medium" if abs_cmd < 0.0040 else "sharp")
              if not (is_clean_now and settled_now and cmd_settled):
                if lat_active and v_ego >= MIN_VEGO_MPS:
                  bucket_takeovers[bname] += 1
                  total_takeovers += 1
              else:
                # Exclude turns beyond Ford's physical LKAS/EPS envelope (>10 /km or >2.0 m/s^2)
                # so unavoidable hardware walls are never reported as controller understeer.
                beyond_lkas = (
                  abs_cmd > FORD_LKAS_MAX_CURV
                  or (abs_cmd * cmd_v_ego * cmd_v_ego) > (FORD_LKAS_MAX_LAT_ACCEL_MPS2 + 1e-6)
                )
                if beyond_lkas:
                  bucket_lkas_limited[bname] += 1
                  total_lkas_limited += 1
                else:
                  err = actual_curv - aligned_cmd
                  for acc in (buckets[bname], total_curve):
                    acc[0] += 1
                    acc[1] += aligned_cmd * actual_curv
                    acc[2] += aligned_cmd * aligned_cmd
                    acc[3] += err * err
                    acc[4] += actual_curv * actual_curv
                    acc[5] += aligned_cmd
                    acc[6] += actual_curv
                    acc[7] += dt

            # Speed-regime plant ID breakdown (clean settled hands-free within Ford LKAS authority)
            if is_clean_now and settled_now and cmd_settled:
              within_lkas = (
                abs_cmd <= FORD_LKAS_MAX_CURV
                and (abs_cmd * cmd_v_ego * cmd_v_ego) <= (FORD_LKAS_MAX_LAT_ACCEL_MPS2 + 1e-6)
              )
              if within_lkas:
                rname = None
                if v_ego >= 22.0 and road_straight_now and abs_cmd <= hwy_straight_max_curv:
                  rname = "hwyStraight"
                elif v_ego >= 22.0 and abs_cmd >= hwy_min_curv:
                  rname = "hwyCurve"
                elif 11.0 <= v_ego < 21.0 and abs_cmd >= city_min_curv:
                  rname = "cityCurve"
                if rname is not None:
                  err = actual_curv - aligned_cmd
                  racc = regimes[rname]
                  racc[0] += 1
                  racc[1] += aligned_cmd * actual_curv
                  racc[2] += aligned_cmd * aligned_cmd
                  racc[3] += err * err
                  racc[4] += actual_curv * actual_curv
                  racc[5] += aligned_cmd
                  racc[6] += actual_curv
                  racc[7] += dt

                # Subsampled 20 Hz residual phase-lag cross-correlation on clean curved frames
                if abs_cmd >= 0.0010 and (t_s - last_lag_sample_t) >= 0.048 and len(lag_buf) >= 5:
                  last_lag_sample_t = t_s
                  m2_val = actual_curv * actual_curv
                  buf_list = lag_buf
                  buf_len = len(buf_list)
                  ptr = 0
                  # lag_offsets_ms runs -150..+150 ms; search t_s - (live_delay_s + off_s) from oldest to newest
                  for idx_off in range(len(lag_offsets_ms) - 1, -1, -1):
                    want_t = t_s - (live_delay_s + lag_offsets_ms[idx_off] * 1e-3)
                    while ptr + 1 < buf_len and buf_list[ptr + 1][0] <= want_t:
                      ptr += 1
                    best_i = ptr
                    if ptr + 1 < buf_len and abs(buf_list[ptr + 1][0] - want_t) < abs(buf_list[ptr][0] - want_t):
                      best_i = ptr + 1
                    t_c, c_val = buf_list[best_i]
                    if abs(t_c - want_t) <= 0.06:
                      ls = lag_sweep[idx_off]
                      ls[0] += 1
                      ls[1] += c_val * actual_curv
                      ls[2] += c_val * c_val
                      ls[3] += m2_val

          if lat_active and not steering_pressed and v_ego >= MIN_VEGO_MPS and aligned_cmd is not None:
            # Clean hands-free curve series (every 0.5 s) in 1/km (mrad/m)
            if t_s - last_clean_curv_t >= SERIES_CADENCE_S and seg_first_t is not None:
              last_clean_curv_t = t_s
              seg_clean_curv_points.append({
                "at": int(round((t_s - seg_first_t) * 1000.0)),
                "desired": round(aligned_cmd * 1000.0, 3),
                "actual": round(actual_curv * 1000.0, 3),
              })

          # Continuous active-steering fallback series (tolerates light wheel touch / speed dips)
          if lat_active and v_ego >= 5.0 and aligned_cmd is not None and seg_first_t is not None:
            if t_s - last_active_curv_t >= SERIES_CADENCE_S:
              last_active_curv_t = t_s
              seg_active_curv_points.append({
                "at": int(round((t_s - seg_first_t) * 1000.0)),
                "desired": round(aligned_cmd * 1000.0, 3),
                "actual": round(actual_curv * 1000.0, 3),
              })

        elif which == "modelV2":
          md = event.modelV2
          pos = getattr(md, "position", None)
          pos_x = getattr(pos, "x", None) if pos is not None else None
          if pos_x is not None and len(pos_x) > 0:
            hx = float(pos_x[-1])
            horizon_m = hx if math.isfinite(hx) else None
          act = getattr(md, "action", None)
          if act is not None:
            model_should_stop = bool(getattr(act, "shouldStop", False))
            md_c = float(getattr(act, "desiredCurvature", float("nan")))
            model_des_curv = md_c if math.isfinite(md_c) else None
          ori = getattr(md, "orientationRate", None)
          ori_z = getattr(ori, "z", None) if ori is not None else None
          if ori_z is not None and len(ori_z) >= 13 and v_ego >= 8.0:
            inv_v = 1.0 / v_ego
            k0 = float(ori_z[0]) * inv_v
            k_mid = float(ori_z[5]) * inv_v
            k_far = float(ori_z[12]) * inv_v
            if math.isfinite(k0):
              if road_k_dc is None:
                road_k_dc = k0
              else:
                road_k_dc += (0.05 / 2.55) * (k0 - road_k_dc)
              same_sign = math.isfinite(k_mid) and math.isfinite(k_far) and (k0 * k_mid > 0.0) and (k0 * k_far > 0.0)
              k_sust = min(abs(k0), abs(k_mid), abs(k_far)) if same_sign else 0.0
              road_straight_now = max(abs(road_k_dc), k_sust) <= 0.00030
          probs = md.laneLineProbs
          lines = md.laneLines
          has_lines = len(probs) >= 3 and len(lines) >= 3 and len(lines[1].y) >= 1 and len(lines[2].y) >= 1
          center_m = (0.5 * (float(lines[1].y[0]) + float(lines[2].y[0]))) if has_lines else float("nan")
          valid_center = math.isfinite(center_m) and abs(center_m) <= 2.5

          # Continuous active-lane fallback series (tolerates brief wheel touch / gentle bends)
          if (lat_active and v_ego >= 10.0 and abs(desired_curv) <= 0.0025 and valid_center
              and float(probs[1]) >= 0.40 and float(probs[2]) >= 0.40 and seg_first_t is not None):
            if t_s - last_active_lane_t >= SERIES_CADENCE_S:
              last_active_lane_t = t_s
              seg_active_lane_points.append({
                "at": int(round((t_s - seg_first_t) * 1000.0)),
                "offsetCm": round(center_m * 100.0, 2),
                "zero": 0.0,
              })

          # Hands-free lane-drift event logger (|offset| >= 55 cm with valid both lines, 4 s debounce, max 20)
          if (lat_active and not steering_pressed and v_ego >= 11.0 and valid_center
              and float(probs[1]) >= 0.50 and float(probs[2]) >= 0.50 and seg_first_t is not None
              and abs(center_m) >= 0.55 and (t_s - last_lat_drift_t) >= 4.0 and len(lateral_events) < 20):
            ly = float(lines[1].y[0])
            ry = float(lines[2].y[0])
            if 2.4 <= (ry - ly) <= 5.2:
              last_lat_drift_t = t_s
              lateral_events.append({
                "kind": "lane_drift",
                "seg": seg_num,
                "atS": round(max(0.0, t_s - seg_first_t), 1),
                "speedMph": round(v_ego * 2.23693629, 1),
                "offCm": round(center_m * 100.0, 1),
                "leftM": round(ly, 2),
                "rightM": round(ry, 2),
                "desCurvMrad": round(desired_curv * 1000.0, 2),
                "actCurvMrad": round(actual_curv_last * 1000.0, 2),
                "steerTorque": round(steering_torque, 2),
              })

          if not (lat_active and not steering_pressed and v_ego >= LANE_MIN_VEGO_MPS and abs(desired_curv) <= LANE_MAX_CURV):
            if t_s - lane_last_valid_t > LANE_DROPOUT_GRACE_S:
              lane_reversals.clear()
              lane_last_sign = 0
              lane_dc_m = None
            continue
          if not has_lines or float(probs[1]) < 0.50 or float(probs[2]) < 0.50:
            if t_s - lane_last_valid_t > LANE_DROPOUT_GRACE_S:
              lane_reversals.clear()
              lane_last_sign = 0
              lane_dc_m = None
            continue
          if not valid_center:
            continue
          lane_last_valid_t = t_s
          lc_delta = (desired_curv - model_des_curv) if model_des_curv is not None else None
          sysid.observe_lane_centering(
            v_ego=v_ego,
            center_m=center_m,
            roll_rad=roll_rad,
            lc_curv=lc_delta,
            clean_both_lines=bool(road_straight_now and abs(steering_torque) < MAX_DRIVER_TORQUE_NM),
          )
          offset_cm = center_m * 100.0
          if len(lane_offsets_cm) < 50000:
            lane_offsets_cm.append(offset_cm)

          # DC-removed lane-sway ping-pong check (catches biased lane waves as well as zero-crossing swings)
          if lane_dc_m is None:
            lane_dc_m = center_m
          else:
            lane_dc_m += (0.05 / 8.05) * (center_m - lane_dc_m)
          ac_lane_m = center_m - lane_dc_m
          if abs(ac_lane_m) >= LANE_PINGPONG_AMP_M:
            sign = 1 if ac_lane_m > 0.0 else -1
            if lane_last_sign != 0 and sign != lane_last_sign:
              if not lane_reversals or (t_s - lane_reversals[-1][0]) >= LANE_PINGPONG_MIN_SPACING_S:
                lane_reversals.append((t_s, sign))
            lane_last_sign = sign
            while lane_reversals and (t_s - lane_reversals[0][0]) > LANE_PINGPONG_WINDOW_S:
              lane_reversals.popleft()
            if len(lane_reversals) >= LANE_PINGPONG_MIN_REVERSALS and (t_s - lane_last_episode_t) > LANE_PINGPONG_WINDOW_S:
              lane_ping_pong_episodes += 1
              lane_last_episode_t = t_s
              lane_reversals.clear()

          if t_s - last_clean_lane_t >= SERIES_CADENCE_S and seg_first_t is not None:
            last_clean_lane_t = t_s
            seg_clean_lane_points.append({
              "at": int(round((t_s - seg_first_t) * 1000.0)),
              "offsetCm": round(offset_cm, 2),
              "zero": 0.0,
            })

        elif which == "logMessage":
          text = str(event.logMessage)
          parsed = _parse_autotune_log_event(text, route_id, seg_mtime)
          if parsed is not None:
            autotune_events.append(parsed)
    except Exception:
      # Corrupt trailing event in one segment should not discard the rest of the drive.
      pass

    if seg_had_events:
      segments_scanned += 1
    if seg_first_t is not None and seg_last_t is not None and seg_last_t > seg_first_t:
      duration_s += min(120.0, seg_last_t - seg_first_t)

    for run in _split_contiguous_runs(seg_clean_curv_points):
      score = _score_curvature_run(run)
      if score > best_clean_curv_score:
        best_clean_curv_score = score
        best_clean_curv_seg = seg_num
        best_clean_curv_points = run
        best_clean_curv_des_trace = list(seg_des_trace)

    for run in _split_contiguous_runs(seg_active_curv_points):
      score = _score_curvature_run(run)
      if score > best_active_curv_score:
        best_active_curv_score = score
        best_active_curv_seg = seg_num
        best_active_curv_points = run
        best_active_curv_des_trace = list(seg_des_trace)

    for run in _split_contiguous_runs(seg_clean_lane_points):
      if len(run) >= 12 and len(run) > best_clean_lane_score:
        best_clean_lane_score = len(run)
        best_clean_lane_seg = seg_num
        best_clean_lane_points = run

    for run in _split_contiguous_runs(seg_active_lane_points):
      if len(run) >= 12 and len(run) > best_active_lane_score:
        best_active_lane_score = len(run)
        best_active_lane_seg = seg_num
        best_active_lane_points = run

    if deadline_hit:
      break

  if progress_cb is not None:
    progress_cb(total_segs, total_segs)

  # Finalize curve buckets & AutoTune regimes
  def _format_bucket(
    name: str,
    label: str,
    range_text: str,
    acc: list[float],
    *,
    lkas_limited: int = 0,
    takeover_samples: int = 0,
    crown_removed: bool = False,
    target_param: str | None = None,
  ) -> dict[str, Any]:
    n = int(acc[0])
    cm, c2, e2, m2, sc, sm_sum, dur_s = acc[1], acc[2], acc[3], acc[4], acc[5], acc[6], acc[7]
    ratio: float | None = None
    corr: float | None = None
    if n >= 5 and c2 > 1e-12:
      if crown_removed and m2 > 1e-12:
        mean_c = sc / n
        mean_m = sm_sum / n
        mean_c2 = c2 / n
        mean_m2 = m2 / n
        mean_cm = cm / n
        var_c = max(0.0, mean_c2 - mean_c * mean_c)
        var_m = max(0.0, mean_m2 - mean_m * mean_m)
        cov_cm = mean_cm - mean_c * mean_m
        if var_c >= 0.25 * mean_c2 and var_m > 1e-15:
          # Unbiased AC OLS (cov_cm / var_c) matching AviatorAngleAutoTuner exactly
          ratio = cov_cm / var_c
          corr = max(-1.0, min(1.0, cov_cm / math.sqrt(var_c * var_m)))
        else:
          ratio = cm / c2
          corr = max(-1.0, min(1.0, cm / math.sqrt(c2 * m2)))
      else:
        ratio = cm / c2
        if m2 > 1e-12:
          corr = max(-1.0, min(1.0, cm / math.sqrt(c2 * m2)))
    rmse = math.sqrt(e2 / n) if n > 0 else None
    row: dict[str, Any] = {
      "id": name,
      "label": label,
      "range": range_text,
      "samples": n,
      "durationS": round(dur_s, 1),
      "lkasLimitedSamples": int(lkas_limited),
      "takeoverSamples": int(takeover_samples),
      "trackingRatio": round(ratio, 4) if ratio is not None else None,
      "trackingPct": round(ratio * 100.0, 1) if ratio is not None else None,
      "correlation": round(corr, 4) if corr is not None else None,
      "correlationPct": round(corr * 100.0, 1) if corr is not None else None,
      "rmseMrad": round(rmse * 1000.0, 3) if rmse is not None else None,
      "verdict": _bucket_verdict(n, ratio, lkas_limited=lkas_limited, takeover_samples=takeover_samples),
    }
    if target_param is not None:
      row["targetParam"] = target_param
    return row

  bucket_list = [
    _format_bucket(
      "gentle", "Gentle sweepers", "0.5 – 1.5 /km", buckets["gentle"],
      lkas_limited=bucket_lkas_limited["gentle"], takeover_samples=bucket_takeovers["gentle"],
    ),
    _format_bucket(
      "medium", "Medium curves", "1.5 – 4.0 /km", buckets["medium"],
      lkas_limited=bucket_lkas_limited["medium"], takeover_samples=bucket_takeovers["medium"],
    ),
    _format_bucket(
      "sharp", "Sharp turns", "4.0 – 10.0 /km", buckets["sharp"],
      lkas_limited=bucket_lkas_limited["sharp"], takeover_samples=bucket_takeovers["sharp"],
    ),
  ]
  overall_n = int(total_curve[0])
  overall_ratio = (total_curve[1] / total_curve[2]) if (overall_n >= 10 and total_curve[2] > 1e-12) else None
  overall_corr = (
    max(-1.0, min(1.0, total_curve[1] / math.sqrt(total_curve[2] * total_curve[4])))
    if (overall_n >= 10 and total_curve[2] > 1e-12 and total_curve[4] > 1e-12) else None
  )
  overall_rmse_mrad = (math.sqrt(total_curve[3] / overall_n) * 1000.0) if overall_n > 0 else None

  # Residual steering phase lag beyond liveDelay (ms) via peak cross-correlation + parabolic refine
  residual_lag_ms: int | None = None
  lag_corrs: list[float | None] = []
  for ls in lag_sweep:
    if ls[0] >= 40 and ls[2] > 1e-12 and ls[3] > 1e-12:
      lag_corrs.append(ls[1] / math.sqrt(ls[2] * ls[3]))
    else:
      lag_corrs.append(None)
  valid_lags = [(i, c) for i, c in enumerate(lag_corrs) if c is not None]
  if len(valid_lags) >= 5:
    best_i, best_c = max(valid_lags, key=lambda pair: pair[1])
    if best_c >= 0.75:
      est_ms = float(lag_offsets_ms[best_i])
      if 0 < best_i < len(lag_offsets_ms) - 1:
        c_l, c_r = lag_corrs[best_i - 1], lag_corrs[best_i + 1]
        if c_l is not None and c_r is not None:
          denom_p = (c_l - 2.0 * best_c + c_r)
          if denom_p < -1e-9:
            frac = max(-0.5, min(0.5, 0.5 * (c_l - c_r) / denom_p))
            est_ms += frac * 30.0
      residual_lag_ms = int(round(est_ms))

  # Finalize lane centering stats
  if lane_offsets_cm:
    bias_cm = sum(lane_offsets_cm) / len(lane_offsets_cm)
    var_cm = sum((x - bias_cm) ** 2 for x in lane_offsets_cm) / len(lane_offsets_cm)
    std_cm = math.sqrt(var_cm)
    abs_mean_cm = sum(abs(x) for x in lane_offsets_cm) / len(lane_offsets_cm)
  else:
    bias_cm = std_cm = abs_mean_cm = None

  live_delay_med = round(statistics.median(delay_samples), 3) if delay_samples else None
  effective_delay_s = (
    round(max(0.0, live_delay_med + residual_lag_ms * 1e-3), 3)
    if (live_delay_med is not None and residual_lag_ms is not None) else live_delay_med
  )

  # Prefer clean hands-free contiguous clips >= 20 s; fall back to continuous lat_active clips when hands touched the wheel.
  if best_clean_curv_points and _run_duration_s(best_clean_curv_points) >= SERIES_PREFERRED_CLEAN_DUR_S:
    best_curv_seg, best_curv_points, best_curv_trace = best_clean_curv_seg, best_clean_curv_points, best_clean_curv_des_trace
  elif best_active_curv_points and (
    not best_clean_curv_points
    or _run_duration_s(best_active_curv_points) > _run_duration_s(best_clean_curv_points) * 1.25
  ):
    best_curv_seg, best_curv_points, best_curv_trace = best_active_curv_seg, best_active_curv_points, best_active_curv_des_trace
  else:
    best_curv_seg, best_curv_points, best_curv_trace = best_clean_curv_seg, best_clean_curv_points, best_clean_curv_des_trace

  if best_clean_lane_points and _run_duration_s(best_clean_lane_points) >= SERIES_PREFERRED_CLEAN_DUR_S:
    best_lane_seg, best_lane_points = best_clean_lane_seg, best_clean_lane_points
  elif best_active_lane_points and len(best_active_lane_points) > len(best_clean_lane_points):
    best_lane_seg, best_lane_points = best_active_lane_seg, best_active_lane_points
  else:
    best_lane_seg, best_lane_points = best_clean_lane_seg, best_clean_lane_points

  # Re-align curvature plot desired line by true effectiveDelayS (compensating FOPDT FF lead)
  plot_align_s = (
    effective_delay_s
    if (effective_delay_s is not None and 0.0 <= effective_delay_s <= 0.65)
    else (live_delay_med if live_delay_med is not None else DEFAULT_DELAY_S)
  )
  curv_down = _downsample_series(best_curv_points)
  if curv_down and best_curv_trace and len(best_curv_trace) >= 2:
    align_ms = int(round(plot_align_s * 1000.0))
    aligned_pts: list[dict[str, Any]] = []
    t_idx = 0
    n_tr = len(best_curv_trace)
    for pt in curv_down:
      want_ms = pt["at"] - align_ms
      while t_idx + 1 < n_tr and best_curv_trace[t_idx + 1][0] <= want_ms:
        t_idx += 1
      t0_ms, d0 = best_curv_trace[t_idx]
      if t_idx + 1 < n_tr:
        t1_ms, d1 = best_curv_trace[t_idx + 1]
        if t0_ms <= want_ms <= t1_ms and (t1_ms - t0_ms) > 0:
          des_k = d0 + (d1 - d0) * ((want_ms - t0_ms) / float(t1_ms - t0_ms))
        elif abs(t0_ms - want_ms) <= abs(t1_ms - want_ms):
          des_k = d0
        else:
          des_k = d1
      else:
        des_k = d0
      aligned_pts.append({**pt, "desired": round(des_k * 1000.0, 3)})
    curv_points_norm = _rezero_series(aligned_pts)
  else:
    curv_points_norm = _rezero_series(curv_down)
  lane_points_norm = _rezero_series(_downsample_series(best_lane_points))

  curv_series = {
    "segment": best_curv_seg,
    "units": "1/km",
    "durationS": round(_run_duration_s(curv_points_norm), 1),
    "alignedDelayS": round(plot_align_s, 3),
    "points": curv_points_norm,
  } if curv_points_norm else None

  lane_series = {
    "segment": best_lane_seg,
    "units": "cm",
    "durationS": round(_run_duration_s(lane_points_norm), 1),
    "points": lane_points_norm,
  } if lane_points_norm else None

  total_ping_pong = lane_ping_pong_episodes + curv_ping_pong_episodes
  city_range_label = "25 – 47 mph · ≥1.2 /km" if is_cd6 else "25 – 47 mph · ≥2.2 /km"
  hwy_curve_range_label = "49+ mph · ≥1.0 /km" if is_cd6 else "49+ mph · ≥1.5 /km"

  bookmarks.sort(key=lambda b: (int(b.get("seg", 0)), float(b.get("atS", 0.0))))
  longitudinal_events.sort(key=lambda e: (int(e.get("seg", 0)), float(e.get("atS", 0.0))))
  lateral_events.sort(key=lambda e: (int(e.get("seg", 0)), float(e.get("atS", 0.0))))

  longitudinal_summary: dict[str, Any] | None = None
  if long_plan_samples > 0 or long_active_s > 0.0:
    longitudinal_summary = {
      "longActiveS": round(long_active_s, 1),
      "planSamples": long_plan_samples,
      "experimentalModePct": round((long_exp_samples / long_plan_samples) * 100.0, 1) if long_plan_samples > 0 else None,
      "allowThrottleFalsePct": round((long_no_throttle_samples / long_plan_samples) * 100.0, 1) if long_plan_samples > 0 else None,
      "sourceCounts": dict(sorted(long_source_counts.items())),
      "underSetSamples": under_set_samples,
      "underSetMeanATarget": round(under_set_a_target_sum / under_set_samples, 3) if under_set_samples > 0 else None,
      "underSetMeanAEgo": round(under_set_a_ego_sum / under_set_samples, 3) if under_set_samples > 0 else None,
    }

  return {
    "schemaVersion": CACHE_SCHEMA_VERSION,
    "routeId": route_id,
    "segmentsTotal": len(segments),
    "segmentsScanned": segments_scanned,
    "analyzedAt": round(time.time(), 1),
    "durationS": round(duration_s, 1),
    "latActiveS": round(lat_active_s, 1),
    "maxSpeedMph": round(max_speed_mps * 2.23693629, 1),
    **({"longitudinal": longitudinal_summary} if longitudinal_summary is not None else {}),
    "health": {
      "steerFaults": steer_fault_episodes,
      "steerFaultsWhileActive": steer_fault_active_episodes,
      "pandaFaults": panda_fault_episodes,
      "lagAlerts": lag_alert_episodes,
      "liveDelayS": live_delay_med,
      "residualLagMs": residual_lag_ms,
      "effectiveDelayS": effective_delay_s,
    },
    "curves": {
      "samples": overall_n,
      "durationS": round(total_curve[7], 1),
      "lkasLimitedSamples": int(total_lkas_limited),
      "takeoverSamples": int(total_takeovers),
      "lkasMaxCurvMrad": round(FORD_LKAS_MAX_CURV * 1000.0, 1),
      "lkasMaxLatAccelMps2": round(FORD_LKAS_MAX_LAT_ACCEL_MPS2, 1),
      "trackingRatio": round(overall_ratio, 4) if overall_ratio is not None else None,
      "trackingPct": round(overall_ratio * 100.0, 1) if overall_ratio is not None else None,
      "correlation": round(overall_corr, 4) if overall_corr is not None else None,
      "correlationPct": round(overall_corr * 100.0, 1) if overall_corr is not None else None,
      "residualLagMs": residual_lag_ms,
      "rmseMrad": round(overall_rmse_mrad, 3) if overall_rmse_mrad is not None else None,
      "verdict": _bucket_verdict(
        overall_n, overall_ratio,
        lkas_limited=total_lkas_limited, takeover_samples=total_takeovers,
      ),
      "buckets": bucket_list,
    },
    "regimes": {
      "cityCurve": _format_bucket(
        "cityCurve", "City curves", city_range_label, regimes["cityCurve"],
        target_param=SLIDER_META[KEY_LOW_SPEED]["shortLabel"],
      ),
      "hwyCurve": _format_bucket(
        "hwyCurve", "Highway curves", hwy_curve_range_label, regimes["hwyCurve"],
        target_param=SLIDER_META[KEY_HIGH_SPEED]["shortLabel"],
      ),
      "hwyStraight": _format_bucket(
        "hwyStraight", "Highway straight", "49+ mph · ≤0.42 /km · crown-free OLS", regimes["hwyStraight"],
        crown_removed=True,
        target_param=SLIDER_META[KEY_HIGH_DAMPENING]["shortLabel"],
      ),
    },
    "laneCentering": {
      "samples": len(lane_offsets_cm),
      "biasCm": round(bias_cm, 1) if bias_cm is not None else None,
      "stdCm": round(std_cm, 1) if std_cm is not None else None,
      "absMeanCm": round(abs_mean_cm, 1) if abs_mean_cm is not None else None,
      "lanePingPongEpisodes": lane_ping_pong_episodes,
      "curvatureWeaveEpisodes": curv_ping_pong_episodes,
      "pingPongEpisodes": total_ping_pong,
    },
    "stopSigns": {
      "visionDetections": vision_stop_detections,
      "visionConfirmations": vision_stop_confirmations,
      "visionCadenceMs": round(statistics.median(vision_stop_cadences_ms)) if vision_stop_cadences_ms else None,
      "forceStopBrakingCount": force_stop_braking_count,
      "forceStopHoldCount": force_stop_hold_count,
    },
    "curvatureSeries": curv_series,
    "laneSeries": lane_series,
    "routeAdaptations": autotune_events,
    "bookmarks": bookmarks,
    "longitudinalEvents": longitudinal_events,
    "lateralEvents": lateral_events,
    **({"aolDrops": aol_drops} if aol_drops else {}),
    "plantSystemId": sysid.finalize(),
  }


class AviatorReviewManager:
  """Cached, non-blocking Galaxy owner for AviatorPilot Angle Auto-Tune & Drive Review."""

  def __init__(
    self,
    *,
    params: Any = None,
    log_root: Path | None = None,
    cache_path: Path | None = None,
    history_path: Path | None = None,
    events_loader: Callable[[Path], Iterable[Any]] = _iter_rlog_events,
    vehicle_detector: Callable[[Any], tuple[bool, str | None, bool | None, Any]] | None = None,
  ):
    self._params = params
    self._log_root = log_root
    self._cache_path = cache_path
    self._history_path = history_path
    self._events_loader = events_loader
    self._vehicle_detector = vehicle_detector or _detect_vehicle

    self._lock = threading.Lock()
    self._cached_review: dict[str, Any] | None = None
    self._cache_loaded = False
    self._scanning = False
    self._scan_route_id: str | None = None
    self._scan_done = 0
    self._scan_total = 0
    self._last_scan_error: str = ""
    self._last_route_check_t = 0.0
    self._latest_route_sig: tuple[str | None, int] = (None, 0)

  def _get_params(self) -> Any:
    if self._params is None:
      from openpilot.common.params import Params
      self._params = Params()
    return self._params

  def _get_log_root(self) -> Path:
    return self._log_root if self._log_root is not None else _default_log_root()

  def _get_cache_path(self) -> Path:
    return self._cache_path if self._cache_path is not None else (_default_storage_root() / CACHE_FILENAME)

  def _get_history_path(self) -> Path:
    return self._history_path if self._history_path is not None else (_default_storage_root() / HISTORY_FILENAME)

  def _load_cache_locked(self) -> None:
    if self._cache_loaded:
      return
    self._cache_loaded = True
    path = self._get_cache_path()
    if not path.is_file():
      return
    try:
      data = json.loads(path.read_text(encoding="utf-8"))
      if isinstance(data, dict) and data.get("schemaVersion") in (1, 4, 5, CACHE_SCHEMA_VERSION) and isinstance(data.get("routeId"), str):
        self._cached_review = data
    except (OSError, ValueError):
      pass

  def _save_cache(self, data: dict[str, Any]) -> None:
    path = self._get_cache_path()
    try:
      path.parent.mkdir(parents=True, exist_ok=True)
      tmp = path.with_suffix(".json.tmp")
      tmp.write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")
      tmp.replace(path)
    except OSError:
      pass

  def _start_scan_locked(
    self,
    route_id: str,
    segments: list[tuple[int, Path]],
    *,
    vehicle_fp: str | None = None,
  ) -> bool:
    if self._scanning:
      return False
    self._scanning = True
    self._scan_route_id = route_id
    self._scan_done = 0
    self._scan_total = min(len(segments), MAX_SCAN_SEGMENTS)
    self._last_scan_error = ""

    def worker() -> None:
      try:
        def on_progress(done: int, total: int) -> None:
          with self._lock:
            self._scan_done = done
            self._scan_total = total

        result = analyze_route_segments(
          route_id,
          segments,
          events_loader=self._events_loader,
          progress_cb=on_progress,
          vehicle_fp=vehicle_fp,
        )
        with self._lock:
          prior = self._cached_review
          if prior is not None and prior.get("routeId") and prior.get("routeId") != route_id:
            prev_summary = {
              "routeId": prior.get("routeId"),
              "curveTrackingPct": (prior.get("curves") or {}).get("trackingPct"),
              "curveRmseMrad": (prior.get("curves") or {}).get("rmseMrad"),
              "laneBiasCm": (prior.get("laneCentering") or {}).get("biasCm"),
              "laneStdCm": (prior.get("laneCentering") or {}).get("stdCm"),
              "pingPongEpisodes": (prior.get("laneCentering") or {}).get("pingPongEpisodes"),
              "steerFaults": (prior.get("health") or {}).get("steerFaults"),
              "pandaFaults": (prior.get("health") or {}).get("pandaFaults"),
              "lagAlerts": (prior.get("health") or {}).get("lagAlerts"),
              "liveDelayS": (prior.get("health") or {}).get("liveDelayS"),
            }
          elif prior is not None and isinstance(prior.get("previousDrive"), dict):
            prev_summary = prior["previousDrive"]
          else:
            prev_summary = None
        if prev_summary is not None:
          result["previousDrive"] = prev_summary
        self._save_cache(result)
        with self._lock:
          self._cached_review = result
          self._last_scan_error = ""
      except Exception as exc:
        with self._lock:
          self._last_scan_error = str(exc) or "Drive review scan failed"
      finally:
        with self._lock:
          self._scanning = False
          self._scan_route_id = None

    thread = threading.Thread(target=worker, name="aviator-drive-review", daemon=True)
    thread.start()
    return True

  def _maybe_schedule_scan(self, *, parked: bool | None, force: bool = False, vehicle_fp: str | None = None) -> None:
    if parked is False and not force:
      return
    now = time.monotonic()
    with self._lock:
      self._load_cache_locked()
      if self._scanning:
        return
      if not force and (now - self._last_route_check_t) < 15.0 and self._cached_review is not None:
        return
      self._last_route_check_t = now

    route_id, segments = _discover_latest_route(self._get_log_root())
    if not route_id or not segments:
      return

    with self._lock:
      self._latest_route_sig = (route_id, len(segments))
      cached = self._cached_review
      cache_fresh = (
        cached is not None
        and cached.get("schemaVersion") == CACHE_SCHEMA_VERSION
        and cached.get("routeId") == route_id
        and int(cached.get("segmentsTotal") or 0) == len(segments)
      )
      if force or not cache_fresh:
        self._start_scan_locked(route_id, segments, vehicle_fp=vehicle_fp)

  def _build_sliders(self, params: Any, vehicle_fp: str) -> list[dict[str, Any]]:
    baselines = _baselines_for_vehicle(vehicle_fp)
    rows: list[dict[str, Any]] = []
    for key in AUTOTUNE_KEYS:
      spec = SPECS[key]
      meta = SLIDER_META[key]
      val = _read_float_param(params, key, spec.default)
      baseline = baselines[key]
      rows.append({
        "key": key,
        "label": meta["label"],
        "shortLabel": meta["shortLabel"],
        "description": meta["description"],
        "group": meta["group"],
        "unit": meta["unit"],
        "isPercent": meta["isPercent"],
        "value": round(val, 4),
        "displayValue": format_slider_value(key, val),
        "baseline": baseline,
        "baselineLabel": format_slider_value(key, baseline),
        "defaultValue": spec.default,
        "min": spec.ui_min,
        "max": spec.ui_max,
        "step": spec.step,
        "autoMin": spec.auto_min,
        "autoMax": spec.auto_max,
        "gridOrigin": spec.ui_min if spec.grid_origin is None else spec.grid_origin,
        "atBaseline": abs(val - baseline) < 1e-4,
      })
    return rows

  def snapshot(self, *, allow_auto_scan: bool = True) -> dict[str, Any]:
    params = self._get_params()
    is_angle_ford, vehicle, parked, cp = self._vehicle_detector(params)
    if not is_angle_ford:
      return {
        "version": 1,
        "isAviator": False,
        "vehicle": vehicle,
        "parked": parked,
      }

    vehicle_fp = vehicle if vehicle in FORD_ANGLE_FINGERPRINTS else AVIATOR_FINGERPRINT
    if allow_auto_scan:
      self._maybe_schedule_scan(parked=parked, force=False, vehicle_fp=vehicle_fp)
    else:
      with self._lock:
        self._load_cache_locked()

    with self._lock:
      review = dict(self._cached_review) if self._cached_review is not None else None
      scanning = self._scanning
      scan_state = {
        "active": scanning,
        "routeId": self._scan_route_id,
        "done": self._scan_done,
        "total": self._scan_total,
        "error": self._last_scan_error,
      }

    is_cd6 = vehicle_fp in CD6_FINGERPRINTS
    is_nexteer = vehicle_fp in NEXTEER_T3T6_FINGERPRINTS
    is_canfd = vehicle_fp in FORD_CANFD_FINGERPRINTS
    is_ev = vehicle_fp in FORD_EV_FINGERPRINTS
    platform = "CD6" if is_cd6 else ("Ford CAN-FD" if is_canfd else "Ford CAN")
    _, mode_label, is_curvature = _resolve_controller(params, vehicle_fp)
    sliders = self._build_sliders(params, vehicle_fp)
    auto_learn = _read_auto_learn_status(params, cp, is_curvature=is_curvature)
    disk_history = _read_history_file(self._get_history_path())
    route_history = list(review.get("routeAdaptations") or []) if review else []
    history = _merge_history(disk_history, route_history)

    # Strip raw routeAdaptations from review body to avoid duplicating payload bytes
    if review is not None:
      review.pop("routeAdaptations", None)

    op_long = _read_bool_param(params, "AlphaLongitudinalEnabled", False)
    nextgen_features = [
      "100 Hz FOPDT Plant Inverse" if is_cd6 else "20 Hz FOPDT Plant Inverse",
      "Filtered Smith Predictor",
      "Straightaway Anti-Hunt",
    ]
    if is_nexteer:
      nextgen_features.append("Verified Nexteer EPS Guards")
    if op_long and not is_ev:
      nextgen_features.append("10-Speed Shift Guard")
    nextgen_features.append("Online Angle Auto-Tune")

    try:
      from opendbc.bluepilot_lateral.core.values_ext import FORD_PINION_GEOMETRY_INDEX
      pinion_supported = vehicle_fp in FORD_PINION_GEOMETRY_INDEX
    except Exception:
      pinion_supported = is_cd6
    return {
      "version": 1,
      "isAviator": True,
      "isCd6": is_cd6,
      "vehicle": vehicle_fp,
      "vehicleLabel": FORD_VEHICLE_LABELS.get(vehicle_fp, vehicle_fp),
      "platform": platform,
      "baselineLabel": "CD6 Baseline" if is_cd6 else "Ford Baseline",
      "baselineSummary": _baseline_summary(vehicle_fp),
      "parked": parked,
      "autoLearnEnabled": auto_learn,
      "controller": {
        "mode": mode_label,
        "curvatureMode": is_curvature,
        "pinionSupported": pinion_supported,
        "isNexteer": is_nexteer,
        "isCanfd": is_canfd,
        "isEv": is_ev,
        "blueCruiseClusterSupported": is_canfd,
        "blueCruiseClusterUi": bool(is_canfd and _read_bool_param(params, "FordHandsFreeCluster", False)),
        "steerAngleCurvature": bool(pinion_supported and _read_bool_param(params, "FordPrefSteerAngleCurvature", is_cd6)),
        "laneCentering": _read_bool_param(params, "LaneCentering", False),
        "laneCenterOffsetCm": round(_read_float_param(params, "LaneCenterOffset", 0.0) * 100.0, 1),
        "alwaysOnLateral": _read_bool_param(params, "AlwaysOnLateral", False),
        "opLong": op_long,
        "forceStops": _read_bool_param(params, "ForceStops", False),
        "curveSpeed": _read_bool_param(params, "CurveSpeedController", False),
        "nextGenFeatures": nextgen_features,
      },
      "sliders": sliders,
      "allAtBaseline": all(row["atBaseline"] for row in sliders),
      "scan": scan_state,
      "review": review,
      "history": history,
    }

  def trigger_refresh(self) -> dict[str, Any]:
    params = self._get_params()
    is_angle_ford, vehicle, parked, _ = self._vehicle_detector(params)
    if not is_angle_ford:
      raise AviatorReviewError("Angle Drive Review is only available on supported angle-steering Ford & Lincoln vehicles.")
    vehicle_fp = vehicle if vehicle in FORD_ANGLE_FINGERPRINTS else AVIATOR_FINGERPRINT
    self._maybe_schedule_scan(parked=parked, force=True, vehicle_fp=vehicle_fp)
    return self.snapshot(allow_auto_scan=False)

  def set_slider(self, key: str, value: float) -> dict[str, Any]:
    if key not in SPECS:
      raise AviatorReviewError(f"Unknown Ford angle parameter: {key}")
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
      raise AviatorReviewError("Slider value must be a finite number.")
    params = self._get_params()
    is_angle_ford, _, _, _ = self._vehicle_detector(params)
    if not is_angle_ford:
      raise AviatorReviewError("Ford angle tuning is only available on supported angle-steering Ford & Lincoln vehicles.")
    if _read_bool_param(params, "SafeMode", False):
      raise AviatorReviewError("Ford angle tuning cannot be modified while Safe Mode is enabled.")
    spec = SPECS[key]
    old_val = _read_float_param(params, key, spec.default)
    snapped = snap_to_step(float(value), spec, clamp_auto=False)
    _write_float_param(params, key, snapped)
    if abs(snapped - old_val) >= 1e-4:
      _append_history_file(self._get_history_path(), key, old_val, snapped, "manual_galaxy", source="manual")
    snap = self.snapshot(allow_auto_scan=False)
    snap["updated"] = {"key": key, "value": snapped, "displayValue": format_slider_value(key, snapped)}
    return snap

  def reset_baseline(self) -> dict[str, Any]:
    params = self._get_params()
    is_angle_ford, vehicle, _, _ = self._vehicle_detector(params)
    if not is_angle_ford:
      raise AviatorReviewError("Ford angle tuning is only available on supported angle-steering Ford & Lincoln vehicles.")
    if _read_bool_param(params, "SafeMode", False):
      raise AviatorReviewError("Ford angle tuning cannot be reset while Safe Mode is enabled.")
    vehicle_fp = vehicle if vehicle in FORD_ANGLE_FINGERPRINTS else AVIATOR_FINGERPRINT
    baselines = _baselines_for_vehicle(vehicle_fp)
    reason = "reset_aviator_baseline" if vehicle_fp in CD6_FINGERPRINTS else "reset_ford_baseline"
    changed: list[str] = []
    for key, target in baselines.items():
      spec = SPECS[key]
      old_val = _read_float_param(params, key, spec.default)
      snapped = snap_to_step(target, spec, clamp_auto=False)
      _write_float_param(params, key, snapped)
      if abs(snapped - old_val) >= 1e-4:
        _append_history_file(self._get_history_path(), key, old_val, snapped, reason, source="reset")
        changed.append(key)
    snap = self.snapshot(allow_auto_scan=False)
    snap["resetKeys"] = changed
    return snap

  def set_bluecruise_cluster_ui(self, enabled: bool) -> dict[str, Any]:
    if type(enabled) is not bool:
      raise AviatorReviewError("Cluster UI toggle must be true or false.")
    params = self._get_params()
    is_angle_ford, vehicle, _, _ = self._vehicle_detector(params)
    if not is_angle_ford or vehicle not in FORD_CANFD_FINGERPRINTS:
      raise AviatorReviewError("Show BlueCruise UI on Cluster is only available on supported Ford & Lincoln CAN-FD vehicles.")
    if _read_bool_param(params, "SafeMode", False):
      raise AviatorReviewError("Cluster display settings cannot be modified while Safe Mode is enabled.")
    if hasattr(params, "put_bool"):
      params.put_bool("FordHandsFreeCluster", enabled)
    else:
      params.put("FordHandsFreeCluster", b"1" if enabled else b"0")
    snap = self.snapshot(allow_auto_scan=False)
    snap["updated"] = {"key": "FordHandsFreeCluster", "value": enabled}
    return snap
