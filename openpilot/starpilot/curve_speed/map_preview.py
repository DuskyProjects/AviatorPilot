"""Map-ahead blind curve preview from active navigation geometry and offline map data."""

from __future__ import annotations

from collections.abc import Sequence
import math

from openpilot.starpilot.curve_speed.learning import MAX_CURVATURE, finite_number
from openpilot.starpilot.curve_speed.target import APPROACH_DECEL, CurveProfile, MAX_PROFILE_POINTS, MIN_SPEED
from openpilot.starpilot.navigation.intent import current_instruction


METERS_PER_DEG_LAT = 111_320.0
MIN_SPACING_M = 8.0
MIN_LOOKAHEAD_M = 25.0
MAX_LOOKAHEAD_M = 320.0
MIN_SIGNIFICANT_CURVATURE = 0.0015
MAX_ROUTE_POINTS = 160
MAPD_MAX_AGE_NS = 5_000_000_000
MAX_ADVISORY_DIST_M = 350.0


def route_profile(points: Sequence[tuple[float, float]], *, observed_ns: int,
                  traveled_m: float = 0.0) -> CurveProfile | None:
  """Compute a smoothed curvature profile 25-320 m ahead from a lat/lon route polyline."""
  if (type(observed_ns) is not int or observed_ns < 0 or
      not finite_number(traveled_m) or traveled_m < 0 or len(points) < 5):
    return None
  limit = min(len(points), MAX_ROUTE_POINTS)
  lat0, lon0 = points[0]
  if not (finite_number(lat0) and finite_number(lon0) and -90.0 <= lat0 <= 90.0 and -180.0 <= lon0 <= 180.0):
    return None
  cos_lat = math.cos(math.radians(lat0))
  if cos_lat < 1e-4:
    return None

  # Project to local East-North meters and resample to suppress noisy sub-8m vertices.
  vertices: list[tuple[float, float, float]] = [(0.0, 0.0, 0.0)]
  last_x, last_y, total_d = 0.0, 0.0, 0.0
  max_arc = traveled_m + MAX_LOOKAHEAD_M + 40.0
  for index in range(1, limit):
    lat, lon = points[index]
    if not (finite_number(lat) and finite_number(lon) and -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
      return None
    x = (lon - lon0) * METERS_PER_DEG_LAT * cos_lat
    y = (lat - lat0) * METERS_PER_DEG_LAT
    step = math.hypot(x - last_x, y - last_y)
    if step < MIN_SPACING_M:
      continue
    total_d += step
    vertices.append((x, y, total_d))
    last_x, last_y = x, y
    if total_d > max_arc:
      break

  if len(vertices) < 5:
    return None

  raw_kappas: list[float] = []
  raw_dists: list[float] = []
  for i in range(1, len(vertices) - 1):
    x0, y0, _ = vertices[i - 1]
    x1, y1, d1 = vertices[i]
    x2, y2, _ = vertices[i + 1]
    ux, uy = x1 - x0, y1 - y0
    vx, vy = x2 - x1, y2 - y1
    wx, wy = x2 - x0, y2 - y0
    a = math.hypot(ux, uy)
    b = math.hypot(vx, vy)
    c = math.hypot(wx, wy)
    if a < 4.0 or b < 4.0 or c < 6.0:
      raw_kappas.append(0.0)
      raw_dists.append(d1 - traveled_m)
      continue
    cos_turn = (ux * vx + uy * vy) / (a * b)
    if cos_turn < -0.5:
      # Reject acute backtracking/seam glitches rather than braking for phantom hairpins.
      raw_kappas.append(0.0)
      raw_dists.append(d1 - traveled_m)
      continue
    cross = ux * vy - uy * vx
    kappa = max(-MAX_CURVATURE, min((2.0 * cross) / (a * b * c), MAX_CURVATURE))
    raw_kappas.append(kappa)
    raw_dists.append(d1 - traveled_m)

  if len(raw_kappas) < 3:
    return None

  # 3-point same-sign median eliminates single-vertex GPS/map kinks (+, -, +) while preserving real curves.
  curvatures: list[float] = []
  distances: list[float] = []
  n = len(raw_kappas)
  for i in range(n):
    dist = raw_dists[i]
    if dist < MIN_LOOKAHEAD_M or dist > MAX_LOOKAHEAD_M:
      continue
    if 0 < i < n - 1:
      window = (raw_kappas[i - 1], raw_kappas[i], raw_kappas[i + 1])
      if all(k > 0.0 for k in window) or all(k < 0.0 for k in window):
        smoothed = abs(sorted(window)[1])
      else:
        smoothed = 0.0
    elif i == 0:
      smoothed = min(abs(raw_kappas[0]), abs(raw_kappas[1])) if raw_kappas[0] * raw_kappas[1] > 0.0 else 0.0
    else:
      smoothed = min(abs(raw_kappas[-2]), abs(raw_kappas[-1])) if raw_kappas[-2] * raw_kappas[-1] > 0.0 else 0.0
    if smoothed >= MIN_SIGNIFICANT_CURVATURE:
      curvatures.append(min(smoothed, MAX_CURVATURE))
      distances.append(dist)
      if len(curvatures) >= MAX_PROFILE_POINTS:
        break

  if not curvatures:
    return None
  return CurveProfile(tuple(curvatures), tuple(distances), observed_ns)


def mapd_speed_cap(sm, *, boot_now_ns: int | None = None) -> float | None:
  """Read conservative curve/advisory speed cap from fresh offline mapdOut when available."""
  try:
    if 'mapdOut' not in sm.logMonoTime:
      return None
    stamp = sm.logMonoTime.get('mapdOut', 0)
    if (type(stamp) is not int or stamp <= 0 or
        not sm.valid.get('mapdOut', False) or not sm.alive.get('mapdOut', False)):
      return None
    if boot_now_ns is not None and not (0 <= boot_now_ns - stamp <= MAPD_MAX_AGE_NS):
      return None
    out = sm['mapdOut']
    if getattr(out, 'tileLoaded', True) is False:
      return None
    if str(getattr(out, 'roadStatus', '')) in ('noGps', 'noCoverage', 'noMatch'):
      return None
    cap: float | None = None
    map_curve = getattr(out, 'mapCurveSpeed', 0.0)
    if finite_number(map_curve) and MIN_SPEED <= map_curve < 60.0:
      cap = float(map_curve)
    adv_speed = getattr(out, 'nextAdvisorySpeed', 0.0)
    adv_dist = getattr(out, 'nextAdvisorySpeedDistance', -1.0)
    if (finite_number(adv_speed) and MIN_SPEED <= adv_speed < 60.0 and
        finite_number(adv_dist) and 0.0 <= adv_dist <= MAX_ADVISORY_DIST_M):
      approach_cap = math.sqrt(float(adv_speed) ** 2 + 2.0 * APPROACH_DECEL * float(adv_dist))
      cap = approach_cap if cap is None else min(cap, approach_cap)
    return cap
  except (KeyError, AttributeError, TypeError, ValueError, OverflowError):
    return None


def map_ahead_preview(sm, now_ns: int, *, boot_now_ns: int | None = None,
                      model_ns: int) -> tuple[CurveProfile | None, float | None]:
  """Combine active navigation route geometry and offline mapdOut curve/advisory caps."""
  profile: CurveProfile | None = None
  try:
    nav = current_instruction(sm, now_ns)
    if nav is not None and len(nav.route) >= 5:
      v_ego = float(sm['carState'].vEgo)
      traveled = max(0.0, v_ego * ((now_ns - int(nav.locationMonoTime)) / 1e9)) if finite_number(v_ego) and v_ego >= 0 else 0.0
      pts = [(float(coord.latitude), float(coord.longitude)) for coord in nav.route[:MAX_ROUTE_POINTS]]
      profile = route_profile(pts, observed_ns=model_ns, traveled_m=traveled)
  except (KeyError, AttributeError, TypeError, ValueError, OverflowError):
    profile = None
  speed_cap = mapd_speed_cap(sm, boot_now_ns=boot_now_ns)
  return profile, speed_cap
