"""Canonical exact-GM geometry projection and explicit learner intent."""
from dataclasses import dataclass
import math
import time

from opendbc.car.ford.values import FORD_CD6_CARS
from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, MAX_DOCUMENT_BYTES, GeometryProfile, parse_document
from openpilot.starpilot.saved_source import read_saved

# Ford CD6 (Aviator / Explorer) Nexteer T3T6 PSCM sub-highway straightaway residual delay offset:
# lagd only calibrates above 50 mph on curves (~0.41 s), whereas Route 27/29 100 Hz system-ID
# measured ~0.49 s post-cancelled yaw lag on 22-45 mph straightaways while loaded curves stay
# near lagd's ~0.41 s baseline. Smoothly project +0.08 s across 10-20 m/s (tapered 6-10 & 20-24 m/s)
# and fade cleanly to 0 in curves (0.5 -> 1.5 /km) so suburban curves never over-advance turn-in.
CD6_SUBHWY_DELAY_BOOST_S = 0.08
CD6_SUBHWY_MAX_DELAY_S = 0.65
CD6_SUBHWY_CURV_FADE_START = 0.0005
CD6_SUBHWY_CURV_FADE_END = 0.0015


def cd6_subhighway_delay_boost(car_fingerprint: str, v_ego: float | None,
                               abs_curvature: float | None = None) -> float:
  if car_fingerprint not in FORD_CD6_CARS or v_ego is None or not math.isfinite(v_ego):
    return 0.0
  if abs_curvature is None:
    curv_fade = 1.0
  elif not math.isfinite(abs_curvature):
    return 0.0
  else:
    curv_fade = max(0.0, min(1.0, (CD6_SUBHWY_CURV_FADE_END - abs(float(abs_curvature))) /
                             (CD6_SUBHWY_CURV_FADE_END - CD6_SUBHWY_CURV_FADE_START)))
  if curv_fade <= 0.0:
    return 0.0
  ramp_up = max(0.0, min(1.0, (float(v_ego) - 6.0) / 4.0))
  ramp_down = max(0.0, min(1.0, (24.0 - float(v_ego)) / 4.0))
  return CD6_SUBHWY_DELAY_BOOST_S * min(ramp_up, ramp_down) * curv_fade


@dataclass(frozen=True)
class GeometrySelection:
  profile: GeometryProfile | None = None
  force_off: bool = False

  @property
  def force_auto(self):
    return self.profile is not None and self.profile.learning == 'force_auto' and not self.force_off


def geometry_basis(CP):
  return float(CP.steerRatio), float(CP.steerActuatorDelay) + .2


def read_geometry(params, CP):
  from openpilot.starpilot.lateral.torque_runtime import gm_manual_supported_cp
  if not gm_manual_supported_cp(CP):
    return GeometrySelection()
  try:
    raw, readable = read_saved(params, DOCUMENT_KEY, MAX_DOCUMENT_BYTES)
    if not readable or raw is None:
      return GeometrySelection()
    profile = parse_document(raw).get(str(CP.carFingerprint))
    tune = CP.lateralTuning.torque
    if (profile is None or profile.geometry is None or
        profile.basis != (tune.latAccelFactor, tune.latAccelOffset, tune.friction) or
        profile.geometry.basis != geometry_basis(CP)):
      return GeometrySelection()
    from openpilot.starpilot.lateral.learning_preferences import read_preference
    preference = read_preference(params, CP)
    if not preference.valid:
      return GeometrySelection()
    return GeometrySelection(profile.geometry, not preference.enabled or profile.geometry.learning == 'force_off')
  except (OSError, ValueError, TypeError, UnicodeError, OverflowError):
    return GeometrySelection()


class GeometryPublicationOwner:
  """Project a copy only; estimator messages/state/cache remain upstream-owned."""
  def __init__(self, params, CP):
    self.params, self.CP = params, CP
    self.last_read_ns = None
    self.selected = GeometrySelection()
    self.delay_read_ns = None
    self.delay_selected = None

  def selection(self):
    now = time.monotonic_ns()
    if self.last_read_ns is None or not 0 <= now - self.last_read_ns < 1_000_000_000:
      self.selected = read_geometry(self.params, self.CP)
      self.last_read_ns = now
    return self.selected

  def parameters(self, original):
    selection = self.selection()
    profile = selection.profile
    if profile is None:
      return original
    ratio = profile.ratio.custom_value if profile.ratio.mode == 'custom' and not selection.force_auto else None
    if selection.force_off and ratio is None:
      ratio = profile.basis[0]
    if ratio is None and not selection.force_off:
      return original
    message = original.as_reader().as_builder()
    if ratio is not None:
      message.vehicleParameters.steerRatio = ratio
    if selection.force_off:
      message.vehicleParameters.stiffnessFactor = 1.
    return message

  def delay(self, original, *, v_ego: float | None = None, abs_curvature: float | None = None):
    from openpilot.starpilot.lateral.delay_preferences import read_delay
    now = time.monotonic_ns()
    if self.delay_read_ns is None or not 0 <= now - self.delay_read_ns < 1_000_000_000:
      self.delay_selected = read_delay(self.params, self.CP)
      self.delay_read_ns = now
    delay = self.delay_selected
    if delay is not None and delay.value is not None:
      message = original.as_reader().as_builder()
      message.lateralDelay.lateralDelay = delay.value
      return message
    boost = cd6_subhighway_delay_boost(str(getattr(self.CP, 'carFingerprint', '')), v_ego, abs_curvature)
    if boost > 1e-6:
      base_delay = float(original.lateralDelay.lateralDelay)
      if math.isfinite(base_delay):
        projected = min(CD6_SUBHWY_MAX_DELAY_S, base_delay + boost)
        if projected > base_delay + 1e-6:
          message = original.as_reader().as_builder()
          message.lateralDelay.lateralDelay = projected
          return message
    return original
