"""Universal self-calibrating camera mount & radar geometry estimator.

Learns three physical installation offsets that openpilot normally hardcodes,
without requiring the user to reposition their comma device or run external
alignment tools:

  1. Longitudinal camera-to-radar distance (`radar_to_camera_m`, stock 1.52 m)
     from straight-road moving radar+vision lead matches.
  2. Radar-to-camera lateral offset + horizontal yaw (`radar_y_offset_m`,
     `radar_yaw_rad`) via ridge-regularized exponentially weighted regression
     on raw (uncorrected) radar points vs. vision lead lateral positions.
  3. Lateral camera mount offset (`camera_y_offset_m`, +right in modelV2 frame)
     strictly during disengaged (`latActive=False`) straight human driving so
     there is zero closed-loop feedback with Lane Centering.

All corrections ramp smoothly after warmup, are strictly bounded to physically
safe ranges, persist atomically in the background, and reset automatically if
the vehicle fingerprint, VIN, or extrinsics calibration shifts.
"""

from collections import deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import statistics
import threading
import time
from typing import Any


SCHEMA_VERSION = 1
DEFAULT_PATH = Path('/data/starpilot/mount_geometry.json')
ENV_PATH_KEY = 'AVIATOR_MOUNT_GEOMETRY_PATH'

DEFAULT_RADAR_TO_CAMERA_M = 1.52
MIN_RADAR_TO_CAMERA_M = 1.20
MAX_RADAR_TO_CAMERA_M = 2.50
RAW_DX_MIN_M = 0.80
RAW_DX_MAX_M = 3.20
RADAR_OBS_MIN_INTERVAL_S = 0.50  # 2 Hz max so warmup spans multiple cars/distances, not one 2 s clip
DX_WARMUP_SAMPLES = 30
DX_FULL_SAMPLES = 60
DX_EMA_ALPHA = 0.008
DX_HUBER_DELTA_M = 0.30

MAX_RADAR_Y_OFFSET_M = 0.25
MAX_RADAR_YAW_RAD = 0.025  # ~1.43 deg
RAW_DY_MAX_M = 0.80
RADAR_ALIGN_WARMUP_SAMPLES = 40
RADAR_ALIGN_FULL_SAMPLES = 80
RADAR_RLS_GAMMA = 0.995
RADAR_RLS_D_CENTER_M = 25.0
RADAR_RLS_RIDGE_Y = 12.0
RADAR_RLS_RIDGE_YAW = 4000.0
RADAR_RLS_HUBER_DELTA_M = 0.25

MAX_CAMERA_Y_OFFSET_M = 0.12  # +-12 cm (~4.7 in)
RAW_LANE_MID_MAX_M = 0.30
MIN_LANE_WIDTH_M = 2.90
MAX_LANE_WIDTH_M = 4.20
CAMERA_Y_MIN_INTERVAL_S = 1.50  # 0.67 Hz max so 25-50 samples span multiple roads without starving engaged drivers
CAMERA_Y_WARMUP_SAMPLES = 25
CAMERA_Y_FULL_SAMPLES = 50
CAMERA_Y_MAX_IQR_M = 0.18       # allow normal human lane spread while rejecting erratic weaving
CAMERA_Y_MIN_SIGN_FRAC = 0.80   # require >= 80% same-sign consistency for non-zero mount offsets
CAMERA_Y_MAX_HEADING_DRIFT_M = 0.15  # require parallel travel in lane (|mid(10m) - mid(0m)| <= 15 cm)
CAMERA_Y_EMA_ALPHA = 0.008
CAMERA_Y_HUBER_DELTA_M = 0.08
CAMERA_Y_DISENGAGE_SETTLE_S = 2.0

CALIB_SHIFT_RESET_RAD = 0.020  # ~1.15 deg physical remount detection
SAVE_MIN_INTERVAL_S = 30.0
READ_CACHE_INTERVAL_S = 5.0


def _clip(value: float, low: float, high: float) -> float:
  return low if value < low else high if value > high else value


def _finite(value: Any) -> bool:
  return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def geometry_path(explicit: Path | str | None = None) -> Path:
  if explicit is not None:
    return Path(explicit)
  env = os.environ.get(ENV_PATH_KEY)
  if env:
    return Path(env)
  return DEFAULT_PATH


@dataclass(frozen=True)
class MountGeometry:
  version: int = SCHEMA_VERSION
  fingerprint: str = ''
  vin: str = ''
  calib_pitch_rad: float | None = None
  calib_yaw_rad: float | None = None
  radar_to_camera_m: float = DEFAULT_RADAR_TO_CAMERA_M
  radar_to_camera_samples: int = 0
  radar_y_offset_m: float = 0.0
  radar_yaw_rad: float = 0.0
  radar_align_samples: int = 0
  camera_y_offset_m: float = 0.0
  camera_y_samples: int = 0

  @property
  def dx_blend(self) -> float:
    if self.radar_to_camera_samples < DX_WARMUP_SAMPLES:
      return 0.0
    span = max(1, DX_FULL_SAMPLES - DX_WARMUP_SAMPLES)
    return _clip((self.radar_to_camera_samples - DX_WARMUP_SAMPLES) / span, 0.0, 1.0)

  @property
  def effective_radar_to_camera_m(self) -> float:
    b = self.dx_blend
    val = DEFAULT_RADAR_TO_CAMERA_M + b * (self.radar_to_camera_m - DEFAULT_RADAR_TO_CAMERA_M)
    return _clip(val, MIN_RADAR_TO_CAMERA_M, MAX_RADAR_TO_CAMERA_M)

  @property
  def radar_align_blend(self) -> float:
    if self.radar_align_samples < RADAR_ALIGN_WARMUP_SAMPLES:
      return 0.0
    span = max(1, RADAR_ALIGN_FULL_SAMPLES - RADAR_ALIGN_WARMUP_SAMPLES)
    return _clip((self.radar_align_samples - RADAR_ALIGN_WARMUP_SAMPLES) / span, 0.0, 1.0)

  @property
  def camera_y_blend(self) -> float:
    if self.camera_y_samples < CAMERA_Y_WARMUP_SAMPLES:
      return 0.0
    span = max(1, CAMERA_Y_FULL_SAMPLES - CAMERA_Y_WARMUP_SAMPLES)
    return _clip((self.camera_y_samples - CAMERA_Y_WARMUP_SAMPLES) / span, 0.0, 1.0)

  @property
  def effective_camera_y_offset_m(self) -> float:
    return _clip(self.camera_y_blend * self.camera_y_offset_m, -MAX_CAMERA_Y_OFFSET_M, MAX_CAMERA_Y_OFFSET_M)

  def align_radar_y(self, d_rel: float, raw_y_rel: float) -> float:
    """Project a raw radar point's lateral position (+left) into the camera centerline frame."""
    if not (_finite(d_rel) and _finite(raw_y_rel)):
      return float(raw_y_rel)
    b = self.radar_align_blend
    if b <= 0.0:
      return float(raw_y_rel)
    d = _clip(float(d_rel), 0.0, 120.0)
    return float(raw_y_rel) + b * (self.radar_y_offset_m + d * self.radar_yaw_rad)


def load_geometry(path: Path | str | None = None, *, fingerprint: str | None = None,
                  vin: str | None = None) -> MountGeometry:
  target = geometry_path(path)
  try:
    raw = json.loads(target.read_text(encoding='utf-8'))
  except (OSError, ValueError, TypeError):
    return MountGeometry(fingerprint=fingerprint or '', vin=vin or '')
  if type(raw) is not dict or raw.get('version') != SCHEMA_VERSION:
    return MountGeometry(fingerprint=fingerprint or '', vin=vin or '')

  stored_fp = str(raw.get('fingerprint', ''))
  stored_vin = str(raw.get('vin', ''))
  if fingerprint and stored_fp and stored_fp != fingerprint:
    return MountGeometry(fingerprint=fingerprint, vin=vin or '')
  if vin and stored_vin and stored_vin != vin:
    return MountGeometry(fingerprint=fingerprint or stored_fp, vin=vin)

  def fval(key: str, default: float, low: float, high: float) -> float:
    v = raw.get(key, default)
    return _clip(float(v), low, high) if _finite(v) else default

  def ival(key: str) -> int:
    v = raw.get(key, 0)
    return max(0, int(v)) if isinstance(v, int) and not isinstance(v, bool) else 0

  def opt_fval(key: str) -> float | None:
    v = raw.get(key)
    return float(v) if _finite(v) and abs(float(v)) < 1.0 else None

  return MountGeometry(
    version=SCHEMA_VERSION,
    fingerprint=fingerprint or stored_fp,
    vin=vin or stored_vin,
    calib_pitch_rad=opt_fval('calib_pitch_rad'),
    calib_yaw_rad=opt_fval('calib_yaw_rad'),
    radar_to_camera_m=fval('radar_to_camera_m', DEFAULT_RADAR_TO_CAMERA_M, MIN_RADAR_TO_CAMERA_M, MAX_RADAR_TO_CAMERA_M),
    radar_to_camera_samples=ival('radar_to_camera_samples'),
    radar_y_offset_m=fval('radar_y_offset_m', 0.0, -MAX_RADAR_Y_OFFSET_M, MAX_RADAR_Y_OFFSET_M),
    radar_yaw_rad=fval('radar_yaw_rad', 0.0, -MAX_RADAR_YAW_RAD, MAX_RADAR_YAW_RAD),
    radar_align_samples=ival('radar_align_samples'),
    camera_y_offset_m=fval('camera_y_offset_m', 0.0, -MAX_CAMERA_Y_OFFSET_M, MAX_CAMERA_Y_OFFSET_M),
    camera_y_samples=ival('camera_y_samples'),
  )


def _atomic_write_json(target: Path, payload: dict[str, Any]) -> bool:
  tmp = target.with_suffix(target.suffix + '.tmp')
  try:
    target.parent.mkdir(parents=True, exist_ok=True)
    data = json.dumps(payload, sort_keys=True, separators=(',', ':')) + '\n'
    with open(tmp, 'w', encoding='utf-8') as f:
      f.write(data)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, target)
    return True
  except OSError:
    try:
      tmp.unlink(missing_ok=True)
    except OSError:
      pass
    return False


class CachedMountOffsetReader:
  """Lightweight cached reader for LaneCenteringHost; zero hot-path disk I/O."""

  def __init__(self, path: Path | str | None = None, *, refresh_s: float = READ_CACHE_INTERVAL_S):
    self._path = geometry_path(path)
    self._refresh_s = refresh_s
    self._last_check_s = -1e9
    self._last_mtime_ns = -1
    self._cached = MountGeometry()

  def read(self, *, now_s: float | None = None, fingerprint: str | None = None) -> MountGeometry:
    t = time.monotonic() if now_s is None else now_s
    if t - self._last_check_s < self._refresh_s:
      return self._cached
    self._last_check_s = t
    try:
      st = self._path.stat()
    except OSError:
      self._last_mtime_ns = -1
      self._cached = MountGeometry()
      return self._cached
    if st.st_mtime_ns != self._last_mtime_ns:
      self._last_mtime_ns = st.st_mtime_ns
      self._cached = load_geometry(self._path, fingerprint=fingerprint)
    return self._cached


class MountGeometryLearner:
  """Online mount & radar geometry estimator for radard (20 Hz, non-blocking saves)."""

  def __init__(self, *, fingerprint: str = '', vin: str = '', path: Path | str | None = None,
               enabled: bool = True, async_save: bool = True):
    self.path = geometry_path(path)
    self.fingerprint = fingerprint
    self.vin = vin
    self.enabled = enabled
    self._async_save = async_save
    self._save_lock = threading.Lock()
    self._saving = False
    self._dirty = False
    self._last_save_s = 0.0
    self._last_radar_obs_s = -1e9
    self._last_camera_y_s = -1e9
    self._last_lat_active_s = -1e9
    self._override_start_s: float | None = None
    self._last_override_seen_s = -1e9

    self._dx_buf: deque[float] = deque(maxlen=DX_WARMUP_SAMPLES)
    self._cam_y_buf: deque[float] = deque(maxlen=CAMERA_Y_WARMUP_SAMPLES)

    # Ridge-regularized exponentially-weighted normal equations for dy = a + b*(d - D0)
    self._rls_w = 0.0
    self._rls_d = 0.0
    self._rls_dd = 0.0
    self._rls_y = 0.0
    self._rls_dy = 0.0

    self._last_saved_mtime_ns = -1
    self._geometry = load_geometry(self.path, fingerprint=fingerprint or None, vin=vin or None)
    self._restore_rls()
    try:
      st = self.path.stat()
      self._last_saved_mtime_ns = st.st_mtime_ns
      raw = json.loads(self.path.read_text(encoding='utf-8'))
      if type(raw) is dict:
        fp_mismatch = bool(self.fingerprint and raw.get('fingerprint') not in ('', self.fingerprint))
        vin_mismatch = bool(self.vin and raw.get('vin') not in ('', self.vin))
        if fp_mismatch or vin_mismatch:
          self._dirty = True
    except (OSError, ValueError, TypeError):
      self._last_saved_mtime_ns = -1

  def _restore_rls(self) -> None:
    try:
      raw = json.loads(self.path.read_text(encoding='utf-8'))
    except (OSError, ValueError, TypeError):
      return
    if type(raw) is not dict or raw.get('version') != SCHEMA_VERSION:
      return
    if self.fingerprint and raw.get('fingerprint') not in ('', self.fingerprint):
      return
    if self.vin and raw.get('vin') not in ('', self.vin):
      return
    rls = raw.get('rls')
    if type(rls) is dict and all(_finite(rls.get(k)) for k in ('w', 'd', 'dd', 'y', 'dy')):
      if float(rls['w']) >= 0.0 and float(rls['dd']) >= 0.0:
        self._rls_w = float(rls['w'])
        self._rls_d = float(rls['d'])
        self._rls_dd = float(rls['dd'])
        self._rls_y = float(rls['y'])
        self._rls_dy = float(rls['dy'])
    # Restore partial warmup buffers across drives so short commutes never lose progress.
    dx_buf = raw.get('dx_buf')
    if isinstance(dx_buf, list):
      for v in dx_buf[-DX_WARMUP_SAMPLES:]:
        if _finite(v) and RAW_DX_MIN_M <= float(v) <= RAW_DX_MAX_M:
          self._dx_buf.append(float(v))
    cam_y_buf = raw.get('cam_y_buf')
    if isinstance(cam_y_buf, list):
      valid_cam = [float(v) for v in cam_y_buf if _finite(v) and abs(float(v)) <= RAW_LANE_MID_MAX_M]
      for v in valid_cam[-CAMERA_Y_WARMUP_SAMPLES:]:
        self._cam_y_buf.append(v)
      # If an existing persisted warmup buffer already meets the consistency gate (e.g. saved under a
      # higher warmup threshold with camera_y_offset_m still 0.0), promote immediately.
      if ((self._geometry.camera_y_samples < CAMERA_Y_WARMUP_SAMPLES or self._geometry.camera_y_offset_m == 0.0)
          and len(valid_cam) >= CAMERA_Y_WARMUP_SAMPLES):
        ordered = sorted(valid_cam)
        q1 = ordered[len(ordered) // 4]
        q3 = ordered[(3 * len(ordered)) // 4]
        med = float(statistics.median(ordered))
        same_sign_ok = True
        if abs(med) >= 0.04:
          same_cnt = sum(1 for v in ordered if (v > 0.0 if med > 0.0 else v < 0.0))
          same_sign_ok = (same_cnt / len(ordered)) >= CAMERA_Y_MIN_SIGN_FRAC
        if (q3 - q1) <= CAMERA_Y_MAX_IQR_M and same_sign_ok:
          g = self._geometry
          self._geometry = MountGeometry(
            version=g.version, fingerprint=g.fingerprint, vin=g.vin,
            calib_pitch_rad=g.calib_pitch_rad, calib_yaw_rad=g.calib_yaw_rad,
            radar_to_camera_m=g.radar_to_camera_m, radar_to_camera_samples=g.radar_to_camera_samples,
            radar_y_offset_m=g.radar_y_offset_m, radar_yaw_rad=g.radar_yaw_rad,
            radar_align_samples=g.radar_align_samples,
            camera_y_offset_m=_clip(med, -MAX_CAMERA_Y_OFFSET_M, MAX_CAMERA_Y_OFFSET_M),
            camera_y_samples=len(valid_cam),
          )
          self._dirty = True

  @property
  def geometry(self) -> MountGeometry:
    return self._geometry

  def reset(self, *, calib_pitch_rad: float | None = None, calib_yaw_rad: float | None = None) -> None:
    self._dx_buf.clear()
    self._cam_y_buf.clear()
    self._rls_w = 0.0
    self._rls_d = 0.0
    self._rls_dd = 0.0
    self._rls_y = 0.0
    self._rls_dy = 0.0
    self._geometry = MountGeometry(
      fingerprint=self.fingerprint,
      vin=self.vin,
      calib_pitch_rad=calib_pitch_rad,
      calib_yaw_rad=calib_yaw_rad,
    )
    self._dirty = True

  def observe_calibration(self, pitch_rad: float, yaw_rad: float, *, valid: bool = True) -> bool:
    """Detect a physical remount (> ~1.15 deg shift in extrinsicsCalibration) and reset cleanly."""
    if not valid or not (_finite(pitch_rad) and _finite(yaw_rad)):
      return False
    p = float(pitch_rad)
    y = float(yaw_rad)
    if abs(p) > 0.5 or abs(y) > 0.5:
      return False
    g = self._geometry
    if g.calib_pitch_rad is None or g.calib_yaw_rad is None:
      self._geometry = MountGeometry(
        version=g.version, fingerprint=g.fingerprint, vin=g.vin,
        calib_pitch_rad=p, calib_yaw_rad=y,
        radar_to_camera_m=g.radar_to_camera_m, radar_to_camera_samples=g.radar_to_camera_samples,
        radar_y_offset_m=g.radar_y_offset_m, radar_yaw_rad=g.radar_yaw_rad,
        radar_align_samples=g.radar_align_samples,
        camera_y_offset_m=g.camera_y_offset_m, camera_y_samples=g.camera_y_samples,
      )
      self._dirty = True
      return False
    if abs(p - g.calib_pitch_rad) > CALIB_SHIFT_RESET_RAD or abs(y - g.calib_yaw_rad) > CALIB_SHIFT_RESET_RAD:
      self.reset(calib_pitch_rad=p, calib_yaw_rad=y)
      return True
    return False

  def observe_radar_vision_lead(
    self, *, v_ego: float, steering_angle_deg: float, yaw_rate: float,
    raw_radar_d_rel: float, raw_radar_y_rel: float, v_lead: float,
    model_x: float, model_y: float, model_prob: float,
    gas_pressed: bool = False, brake_pressed: bool = False,
    now_s: float | None = None,
  ) -> None:
    """Update longitudinal RADAR_TO_CAMERA and lateral radar-to-camera alignment from raw radar + vision."""
    if not self.enabled:
      return
    vals = (v_ego, steering_angle_deg, yaw_rate, raw_radar_d_rel, raw_radar_y_rel, v_lead, model_x, model_y, model_prob)
    if not all(_finite(v) for v in vals):
      return
    if gas_pressed or brake_pressed:
      return
    if now_s is not None:
      if not _finite(now_s) or (float(now_s) - self._last_radar_obs_s) < RADAR_OBS_MIN_INTERVAL_S:
        return
    if v_ego < 8.0 or abs(steering_angle_deg) > 4.0 or abs(yaw_rate) > 0.010:
      return
    if model_prob < 0.85 or v_lead < 3.0 or abs(raw_radar_y_rel) > 1.2:
      return

    g = self._geometry
    dx_est = g.radar_to_camera_m
    dx_n = g.radar_to_camera_samples
    y0_est = g.radar_y_offset_m
    yaw_est = g.radar_yaw_rad
    align_n = g.radar_align_samples
    changed = False

    # 1. Longitudinal RADAR_TO_CAMERA: require close, steady following (8-28 m, |dv| <= 2.5 m/s)
    # where monocular vision depth has minimal scale error.
    if 8.0 <= raw_radar_d_rel <= 28.0 and abs(float(v_ego) - float(v_lead)) <= 2.5:
      dx = float(model_x) - float(raw_radar_d_rel)
      if RAW_DX_MIN_M <= dx <= RAW_DX_MAX_M:
        if dx_n < DX_WARMUP_SAMPLES:
          self._dx_buf.append(dx)
          dx_n += 1
          if dx_n == DX_WARMUP_SAMPLES and self._dx_buf:
            dx_est = _clip(float(statistics.median(self._dx_buf)), MIN_RADAR_TO_CAMERA_M, MAX_RADAR_TO_CAMERA_M)
        else:
          resid = _clip(dx - dx_est, -DX_HUBER_DELTA_M, DX_HUBER_DELTA_M)
          dx_est = _clip(dx_est + DX_EMA_ALPHA * resid, MIN_RADAR_TO_CAMERA_M, MAX_RADAR_TO_CAMERA_M)
          dx_n += 1
        changed = True

    # 2. Lateral radar-to-camera alignment: dy = (-model_y) - raw_radar_y_rel = a + b * (d - D0)
    # Require tight straight-road gating (|yaw| <= 0.004 rad/s, |steer| <= 2.0 deg, d <= 45 m)
    # so curve foreshortening (0.5 * d^2 * kappa) cannot bias y0 into the clamp.
    if 10.0 <= raw_radar_d_rel <= 45.0 and abs(steering_angle_deg) <= 2.0 and abs(yaw_rate) <= 0.004:
      dy = (-float(model_y)) - float(raw_radar_y_rel)
      if abs(dy) <= RAW_DY_MAX_M:
        # Huber-clamp measurement around current prediction once warmed up
        if align_n >= RADAR_ALIGN_WARMUP_SAMPLES:
          pred = y0_est + float(raw_radar_d_rel) * yaw_est
          dy = pred + _clip(dy - pred, -RADAR_RLS_HUBER_DELTA_M, RADAR_RLS_HUBER_DELTA_M)
        dc = float(raw_radar_d_rel) - RADAR_RLS_D_CENTER_M
        gamma = RADAR_RLS_GAMMA
        self._rls_w = gamma * self._rls_w + 1.0
        self._rls_d = gamma * self._rls_d + dc
        self._rls_dd = gamma * self._rls_dd + dc * dc
        self._rls_y = gamma * self._rls_y + dy
        self._rls_dy = gamma * self._rls_dy + dc * dy
        align_n += 1

        # Solve 2x2 ridge-regularized normal equations
        a11 = self._rls_w + RADAR_RLS_RIDGE_Y
        a12 = self._rls_d
        a22 = self._rls_dd + RADAR_RLS_RIDGE_YAW
        det = a11 * a22 - a12 * a12
        if det > 1e-6:
          a_val = (a22 * self._rls_y - a12 * self._rls_dy) / det
          b_val = (a11 * self._rls_dy - a12 * self._rls_y) / det
          yaw_est = _clip(b_val, -MAX_RADAR_YAW_RAD, MAX_RADAR_YAW_RAD)
          y0_est = _clip(a_val - RADAR_RLS_D_CENTER_M * yaw_est, -MAX_RADAR_Y_OFFSET_M, MAX_RADAR_Y_OFFSET_M)
        changed = True

    if changed:
      if now_s is not None:
        self._last_radar_obs_s = float(now_s)
      self._geometry = MountGeometry(
        version=g.version, fingerprint=g.fingerprint, vin=g.vin,
        calib_pitch_rad=g.calib_pitch_rad, calib_yaw_rad=g.calib_yaw_rad,
        radar_to_camera_m=dx_est, radar_to_camera_samples=dx_n,
        radar_y_offset_m=y0_est, radar_yaw_rad=yaw_est, radar_align_samples=align_n,
        camera_y_offset_m=g.camera_y_offset_m, camera_y_samples=g.camera_y_samples,
      )
      self._dirty = True

  def observe_straight_lanes(
    self, *, now_s: float, lat_active: bool, v_ego: float, steering_angle_deg: float, yaw_rate: float,
    left_blinker: bool, right_blinker: bool, lane_change_active: bool,
    left_y: float, right_y: float, left_prob: float, right_prob: float,
    left_std: float, right_std: float, steering_pressed: bool = False,
    heading_drift_m: float = 0.0,
  ) -> None:
    """Learn lateral camera mount offset strictly during clean disengaged straight human driving.

    Never learns during engaged steering overrides (drivers override specifically to correct
    drift or dodge trucks/shoulders, which systematically biases lane_mid and creates false
    off-center estimates on dead-centered mirror mounts). Requires parallel lane travel and
    multi-minute consistency (2 s min sample interval, IQR <= 12 cm).
    """
    if not self.enabled or not _finite(now_s):
      return
    now_f = float(now_s)
    if lat_active:
      self._last_lat_active_s = now_f
      self._override_start_s = None
      return
    self._override_start_s = None
    if (now_f - self._last_lat_active_s) < CAMERA_Y_DISENGAGE_SETTLE_S:
      return
    if left_blinker or right_blinker or lane_change_active:
      return
    vals = (now_s, v_ego, steering_angle_deg, yaw_rate, left_y, right_y, left_prob, right_prob, left_std, right_std, heading_drift_m)
    if not all(_finite(v) for v in vals):
      return
    if now_f - self._last_camera_y_s < CAMERA_Y_MIN_INTERVAL_S:
      return
    if v_ego < 12.0 or abs(steering_angle_deg) > 2.5 or abs(yaw_rate) > 0.004:
      return
    if left_prob < 0.88 or right_prob < 0.88 or left_std > 0.18 or right_std > 0.18:
      return
    if abs(float(heading_drift_m)) > CAMERA_Y_MAX_HEADING_DRIFT_M:
      return
    width = float(right_y) - float(left_y)
    if not (MIN_LANE_WIDTH_M <= width <= MAX_LANE_WIDTH_M):
      return
    lane_mid = 0.5 * (float(left_y) + float(right_y))
    if abs(lane_mid) > RAW_LANE_MID_MAX_M:
      return

    # Camera mounted +c right of car center sees centered lane midpoint at -c in modelV2 (+right) frame.
    sample = -lane_mid
    self._last_camera_y_s = now_f

    g = self._geometry
    cam_y = g.camera_y_offset_m
    cam_n = g.camera_y_samples

    if cam_n < CAMERA_Y_WARMUP_SAMPLES:
      self._cam_y_buf.append(sample)
      if len(self._cam_y_buf) < CAMERA_Y_WARMUP_SAMPLES:
        cam_n = len(self._cam_y_buf)
      else:
        ordered = sorted(self._cam_y_buf)
        q1 = ordered[len(ordered) // 4]
        q3 = ordered[(3 * len(ordered)) // 4]
        med = float(statistics.median(ordered))
        same_sign_ok = True
        if abs(med) >= 0.04:
          same_cnt = sum(1 for v in ordered if (v > 0.0 if med > 0.0 else v < 0.0))
          same_sign_ok = (same_cnt / len(ordered)) >= CAMERA_Y_MIN_SIGN_FRAC
        if (q3 - q1) <= CAMERA_Y_MAX_IQR_M and same_sign_ok:
          cam_y = _clip(med, -MAX_CAMERA_Y_OFFSET_M, MAX_CAMERA_Y_OFFSET_M)
          cam_n = CAMERA_Y_WARMUP_SAMPLES
        else:
          # Inconsistent weaving: keep sliding window until clean consistency is reached
          return
    else:
      resid = _clip(sample - cam_y, -CAMERA_Y_HUBER_DELTA_M, CAMERA_Y_HUBER_DELTA_M)
      cam_y = _clip(cam_y + CAMERA_Y_EMA_ALPHA * resid, -MAX_CAMERA_Y_OFFSET_M, MAX_CAMERA_Y_OFFSET_M)
      cam_n += 1

    self._geometry = MountGeometry(
      version=g.version, fingerprint=g.fingerprint, vin=g.vin,
      calib_pitch_rad=g.calib_pitch_rad, calib_yaw_rad=g.calib_yaw_rad,
      radar_to_camera_m=g.radar_to_camera_m, radar_to_camera_samples=g.radar_to_camera_samples,
      radar_y_offset_m=g.radar_y_offset_m, radar_yaw_rad=g.radar_yaw_rad,
      radar_align_samples=g.radar_align_samples,
      camera_y_offset_m=cam_y, camera_y_samples=cam_n,
    )
    self._dirty = True

  def _serialize(self) -> dict[str, Any]:
    g = self._geometry
    return {
      'version': SCHEMA_VERSION,
      'fingerprint': g.fingerprint,
      'vin': g.vin,
      'calib_pitch_rad': g.calib_pitch_rad,
      'calib_yaw_rad': g.calib_yaw_rad,
      'radar_to_camera_m': round(g.radar_to_camera_m, 4),
      'radar_to_camera_samples': g.radar_to_camera_samples,
      'radar_y_offset_m': round(g.radar_y_offset_m, 4),
      'radar_yaw_rad': round(g.radar_yaw_rad, 6),
      'radar_align_samples': g.radar_align_samples,
      'camera_y_offset_m': round(g.camera_y_offset_m, 4),
      'camera_y_samples': g.camera_y_samples,
      'dx_buf': [round(v, 4) for v in self._dx_buf] if g.radar_to_camera_samples < DX_WARMUP_SAMPLES else [],
      'cam_y_buf': [round(v, 4) for v in self._cam_y_buf] if g.camera_y_samples < CAMERA_Y_WARMUP_SAMPLES else [],
      'rls': {
        'w': round(self._rls_w, 4),
        'd': round(self._rls_d, 4),
        'dd': round(self._rls_dd, 4),
        'y': round(self._rls_y, 5),
        'dy': round(self._rls_dy, 5),
      },
    }

  def maybe_save(self, *, now_s: float | None = None, force: bool = False) -> bool:
    # Detect external deletion or reset (e.g., Galaxy reset_saved_geometry) before writing
    # so a running radard process never resurrects cleared calibration on disk.
    if self._last_saved_mtime_ns != -1:
      try:
        ext_changed = (self.path.stat().st_mtime_ns != self._last_saved_mtime_ns)
      except OSError:
        ext_changed = True
      if ext_changed:
        with self._save_lock:
          saving = self._saving
        if not saving:
          self.reset()
          self._dirty = False
          self._last_saved_mtime_ns = -1
          return False
    if not self._dirty:
      return False
    t = time.monotonic() if now_s is None else now_s
    if not force and (t - self._last_save_s) < SAVE_MIN_INTERVAL_S:
      return False
    payload = self._serialize()
    if not self._async_save:
      self._dirty = False
      if _atomic_write_json(self.path, payload):
        self._last_save_s = t
        try:
          self._last_saved_mtime_ns = self.path.stat().st_mtime_ns
        except OSError:
          pass
        return True
      self._dirty = True
      return False
    with self._save_lock:
      if self._saving:
        return False
      self._saving = True
    self._dirty = False
    self._last_save_s = t

    def _worker() -> None:
      ok = False
      try:
        ok = _atomic_write_json(self.path, payload)
        if ok:
          try:
            self._last_saved_mtime_ns = self.path.stat().st_mtime_ns
          except OSError:
            pass
      finally:
        with self._save_lock:
          self._saving = False
          if not ok:
            self._dirty = True

    threading.Thread(target=_worker, name='mount-geometry-save', daemon=True).start()
    return True


def snapshot_geometry(path: Path | str | None = None, *, fingerprint: str | None = None,
                      vin: str | None = None) -> dict[str, Any]:
  """Return a plain-English JSON snapshot of learned mount & radar geometry for Stratosphere UI."""
  target = geometry_path(path)
  exists = target.is_file()
  g = load_geometry(target, fingerprint=fingerprint, vin=vin)
  return {
    'version': SCHEMA_VERSION,
    'hasData': exists and (g.radar_align_samples > 0 or g.radar_to_camera_samples > 0 or g.camera_y_samples > 0),
    'fingerprint': g.fingerprint,
    'radarToCamera': {
      'learnedM': round(g.radar_to_camera_m, 3),
      'effectiveM': round(g.effective_radar_to_camera_m, 3),
      'defaultM': DEFAULT_RADAR_TO_CAMERA_M,
      'samples': g.radar_to_camera_samples,
      'warmupSamples': DX_WARMUP_SAMPLES,
      'fullSamples': DX_FULL_SAMPLES,
      'blendPercent': round(g.dx_blend * 100.0, 1),
    },
    'radarAlignment': {
      'yOffsetCm': round(g.radar_y_offset_m * 100.0, 2),
      'yawDeg': round(math.degrees(g.radar_yaw_rad), 3),
      'samples': g.radar_align_samples,
      'warmupSamples': RADAR_ALIGN_WARMUP_SAMPLES,
      'fullSamples': RADAR_ALIGN_FULL_SAMPLES,
      'blendPercent': round(g.radar_align_blend * 100.0, 1),
    },
    'cameraMount': {
      'yOffsetCm': round(g.camera_y_offset_m * 100.0, 2),
      'effectiveYOffsetCm': round(g.effective_camera_y_offset_m * 100.0, 2),
      'samples': g.camera_y_samples,
      'warmupSamples': CAMERA_Y_WARMUP_SAMPLES,
      'fullSamples': CAMERA_Y_FULL_SAMPLES,
      'blendPercent': round(g.camera_y_blend * 100.0, 1),
    },
  }


def reset_saved_geometry(path: Path | str | None = None) -> dict[str, Any]:
  """Atomically clear saved mount & radar calibration so the next drive learns fresh."""
  target = geometry_path(path)
  try:
    target.unlink(missing_ok=True)
  except OSError:
    _atomic_write_json(target, {'version': SCHEMA_VERSION})
  return snapshot_geometry(target)
