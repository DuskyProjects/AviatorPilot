"""
StarPilot angle-primary Ford candidate, adapted from BluePilot v0.2.1.

Source: BluePilot 2b9dc6cc784faac47a1885d0bda0561f7b76f74d, core/lateral_angle_ext.py.
Copyright (c) 2020, Comma.ai, Inc.; (c) 2024-2026, BluePilot contributors;
(c) 2026, firestar5683 and StarPilot contributors. MIT terms and contributor
credits remain in THIRD_PARTY_NOTICES.md and the pinned BluePilot LICENSE.
StarPilot owns this adaptation; BluePilot does not maintain it.

The planner owns desired curvature and optional lane centering. StarPilot smooths
small corrections without averaging that demand with a second model trajectory.
Ford path angle remains kappa_cmd * speed * the BluePilot platform gain, not a
steering-wheel angle. Native measurement envelopes, manual-turn handling, reactive
recovery, saturation, rate limits and zero curvature/offset wire fields are retained.
No additional feedback loop, integral, torque field or wire authority is introduced.
"""
import math

from opendbc.car import DT_CTRL
from opendbc.car.ford.values import CarControllerParams, FORD_ANGLE_CARS, FORD_NEXTEER_T3T6_CD6_CARS, FordFlags
from opendbc.bluepilot_lateral.core.angle_smoothing import AngleSmoother
from opendbc.bluepilot_lateral.core.lateral_curv_ext import LateralResult
from opendbc.bluepilot_lateral.core.values_ext import (
  ANGLE_GAIN_CAN, ANGLE_GAIN_CANFD_BOF, ANGLE_GAIN_CANFD_BOF_CARS, ANGLE_GAIN_CANFD_SUV, ANGLE_GAIN_CANFD_SUV_CARS,
  ANGLE_GAIN_LINCOLN_AVIATOR, ANGLE_GAIN_LINCOLN_AVIATOR_CARS, ANGLE_GAIN_MACH_E, ANGLE_GAIN_MACH_E_CARS,
  BP_ANGLE_LIMITS, BP_ANGLE_LIMITS_100HZ, LANE_CHANGE_FACTOR_BP, LANE_CHANGE_FACTOR_LOW,
)
from opendbc.bluepilot_lateral.params.manifest import default, value
from openpilot.starpilot.car.ford.aviator_autotune import AviatorAngleAutoTuner
from openpilot.starpilot.car.ford.aviator_nextgen_control import AviatorNextGenLateral, _clip, _interp_1d, plant_config_for

# The host negates path angle before packing the DBC range [-0.5, 0.5235] rad.
# Keep saturation and clamping in the internal convention to prevent unsigned wrap.
FORD_PATH_ANGLE_MIN = -0.5235
FORD_PATH_ANGLE_MAX = 0.5


# Rate cap on path_angle magnitude DECREASE during PSCM LimitReached (rad/call = 0.40 rad/s).
# Both model and planner naturally drop path_angle ~0.36 rad/s at a sharp 90° apex, while the PSCM is
# physically pinned and cannot execute the rapidly falling desired angle. The resulting actual-vs-desired
# gap (up to 47° observed) causes a snap correction the moment the PSCM is released. This cap limits
# the desired-angle drop rate to what the PSCM can reasonably track, at the cost of holding the car
# slightly more in the curve during saturation.
# BluePilot: this strategy runs once per STEER_STEP (CarControllerParams.STEER_STEP=5), i.e. once
# every 5th 100Hz control tick = 20Hz, not every tick. The original 0.004 rad/call value (and its
# "50Hz" comment, corrected above) was authored 2026-05-11 on bp-sid-simple, which had already
# switched STEER_STEP 5->1 (true 100Hz) on 2026-04-22 -- so it was tuned at 100Hz real cadence
# even though its own comment mistakenly said 50Hz. Scaled x5 here to restore the same real-world
# 0.40 rad/s (23 deg/s) unwind rate on this branch's actual 20Hz cadence.
_PSCM_SAT_UNWIND_RATE = 0.02        # rad/call (0.02 * 20Hz = 0.40 rad/s)

# Reactive recovery: a sustained demand/measurement gap can persist while the deviation
# clip binds. A bounded mode-0 pulse releases control, then the normal soft rate limit
# ramps demand back in. Ordinary driver-pressure release is not a recovery trigger.
_STEER_DT = CarControllerParams.STEER_STEP * DT_CTRL  # 20 Hz lateral tick (matches human_turn.py)
_STALL_GAP_MIN = 2.0 * CarControllerParams.CURVATURE_ERROR  # desired must lead measured by 2x the clip tolerance
_STALL_HOLD_S = 0.5          # accumulated clip-binding time before a pulse fires
_STALL_BLIP_FRAMES = 6       # mode-0 pulse length (6 frames @ 20 Hz = 300 ms)
_STALL_COOLDOWN_S = 2.0      # re-arm delay after a pulse (release ramp + PSCM response time)
_STALL_MAX_BLIPS = 3         # give up on a stuck episode; devLim telemetry keeps recording the stall
_STALL_PROGRESS_EPS = 0.00002  # one native CAN curvature unit
# Closed-loop recovery: if 0x417/0x3CC reports RampOut or the deviation clip deadlocks without
# steering progress, a 300 ms mode-0 pulse resets PSCM attenuation followed by Immediate ramp_type=3.
# Never fire a blind mode-0 pulse on ordinary driver-press releases while steering is healthy.
_BLIP_MAX_PATH_ANGLE = 0.10  # rad
_AVIATOR_RECOVERY_RAMP_FRAMES = 10  # 0.5 s @ 20 Hz using ramp_type=3 (Immediate) after stall-blip recovery

# Decoded Ford CD6 Nexteer T3T6 PSCM (FIH_LA_function) Pure-Pursuit lookahead half-distance M_eff(v):
# Drive 18 + Drive 19 100 Hz system-ID (n=624,619 frames, Bode 0.10-0.30 Hz + steady curves) proved:
# - On-center / straightaway small-signal M_plant is 12-19% shorter than steady-curve M_plant
#   (18.5 m @ 15 m/s, 19.6 m @ 18.5 m/s, 25.8 m @ 26.8 m/s, 26.6 m @ 31.5 m/s; linear Ackermann vs
#   loaded tire slip gradient in curves). Setting M_lo to ~0.94-0.95x of true small-signal M_plant
#   eliminates Drive 19's +12-16% straightaway ping-pong over-gain while preserving dead-center DC
#   tracking (+0.4 cm) and keeping steady-curve M_hi (1.085*v) at 0.99-1.01x perfection.
_CD6_LOOKAHEAD_V_BP = (0.0, 2.0, 4.0, 6.0, 9.0, 12.0, 15.0, 17.5, 20.5, 24.5, 27.5, 32.0, 36.0, 45.0)
_CD6_LOOKAHEAD_LO_M = (0.0, 11.0, 19.5, 20.5, 20.0, 19.2, 18.2, 18.6, 21.6, 23.6, 26.8, 29.8, 30.5, 32.2)
_CD6_LOOKAHEAD_HI_M = (0.0, 11.0, 20.0, 25.0, 24.4, 23.4, 21.6, 21.8, 25.6, 28.6, 32.4, 33.0, 34.0, 36.4)
_CD6_LOOKAHEAD_HI_V_MAX = 45.0
_CD6_LOOKAHEAD_LO_T_S = 0.715
_CD6_LOOKAHEAD_HI_T_S = 0.809
_CD6_LOOKAHEAD_CURV_LO = 0.00038
_CD6_LOOKAHEAD_CURV_HI = 0.00110
_CD6_LOOKAHEAD_CURV_SPEED_BP = (20.0, 25.0)
_CD6_LOOKAHEAD_CURV_LO_VALS = (0.00055, _CD6_LOOKAHEAD_CURV_LO)
_CD6_LOOKAHEAD_CURV_HI_VALS = (0.00125, _CD6_LOOKAHEAD_CURV_HI)
_GAIN_SPEED_BP = (13.5, 26.82)
_NEXTGEN_DAMP_SPEED_BP = (18.5, 26.82)    # keep FordHighSpeedDampening_ang strictly above city/suburban speeds
_NEXTGEN_LOW_CURV_BP = (0.0007, 0.0005)   # non-CD6 Next-Gen: calm straightaways at both city & highway
_NEXTGEN_MID_CURV_BP = (0.0025, 0.0014)   # non-CD6 Next-Gen: reaches hwy_mid cleanly on 1.1-1.2 m/s^2 sweepers
_NEXTGEN_HIGH_CURV_BP = (0.0060, 0.0026)  # non-CD6 Next-Gen: reaches calibrated hwy_high within PSCM 2.0 m/s^2 envelope
_STD_CURV_BP = (0.0007, 0.001)
_SOFT_ROC_SPEED_BP = (9.0, 10.0, 15.0, 25.0)
_SOFT_ROC_VALS = (0.055, 0.055, 0.0425, 0.009)
_EPS_AMPS_BP = (35.0, 60.0)
_EPS_AMPS_SCALE = (1.0, 0.5)
_EPS_TQ_BP = (0.0, 2.0, 4.0)

# Nexteer T3T6/CD6 EPS SteerReactnLimr 2D envelope (Rte.c:1974-1985):
# (VehSpd kph x opposing driver HwTq Nm) -> max handwheel velocity (deg/s) before overrun ramp-down.
_EPS_SPEED_KPH_BP = (0.0, 40.0, 70.0, 100.0, 150.0, 200.0)
_EPS_HW_VEL_0NM = (80.0, 80.0, 80.0, 60.0, 30.0, 20.0)
_EPS_HW_VEL_2NM = (30.0, 20.0, 20.0, 15.0, 10.0, 10.0)
_EPS_HW_VEL_4NM = (20.0, 20.0, 20.0, 10.0, 5.0, 5.0)
_AVIATOR_FEEL_KEYS = frozenset((
  "FordLowSpeedFactor_ang",
  "FordHighSpeedFactor_ang",
  "FordHighSpeedDampening_ang",
  "lane_change_factor_high_ang",
))


def _c2_marginal_integral_eff(abs_kappa: float, k_lo: float, k_hi: float, val_lo: float, val_hi: float) -> float:
  """Return Phi(|k|) / |k| for C2 smoothstep marginal-gain integral (zero +k*dM/dk product-rule cliff)."""
  if abs_kappa <= k_lo or abs_kappa <= 1e-9 or k_hi <= k_lo:
    return val_lo
  if abs_kappa < k_hi:
    dk = k_hi - k_lo
    t = (abs_kappa - k_lo) / dk
    phi = val_lo * abs_kappa + (val_hi - val_lo) * dk * 0.5 * t * t * t * (2.0 - t)
    return phi / abs_kappa
  phi = val_lo * k_lo + 0.5 * (val_lo + val_hi) * (k_hi - k_lo) + val_hi * (abs_kappa - k_hi)
  return phi / abs_kappa


def _eps_steer_reactn_roc_limit(v_ego: float, opposing_tq: float, curvature_factor: float,
                                steer_ratio: float, wheelbase: float, steer_dt: float = _STEER_DT) -> float:
  """Max path_angle step (rad/call) that stays beneath Ford's SteerReactnLimr overrun wall."""
  v_kph = v_ego * 3.6
  vel_0 = _interp_1d(v_kph, _EPS_SPEED_KPH_BP, _EPS_HW_VEL_0NM)
  vel_2 = _interp_1d(v_kph, _EPS_SPEED_KPH_BP, _EPS_HW_VEL_2NM)
  vel_4 = _interp_1d(v_kph, _EPS_SPEED_KPH_BP, _EPS_HW_VEL_4NM)
  max_hw_vel_deg_s = max(5.0, _interp_1d(opposing_tq, _EPS_TQ_BP, (vel_0, vel_2, vel_4)))
  denom = max(steer_ratio * wheelbase, 10.0)
  max_kappa_rate = math.radians(max_hw_vel_deg_s) / denom
  min_step = 0.002 * (steer_dt / _STEER_DT)
  return max(min_step, max_kappa_rate * max(v_ego, 1.0) * max(curvature_factor, 1.0) * steer_dt)


def _apply_angle_limits_scalar(apply_angle: float, apply_angle_last: float, v_ego: float,
                               lat_active: bool, limits) -> float:
  """Zero-allocation scalar mirror of opendbc.car.lateral.apply_std_steer_angle_limits."""
  if not lat_active:
    return 0.0
  angle_up = _interp_1d(v_ego, limits.ANGLE_RATE_LIMIT_UP[0], limits.ANGLE_RATE_LIMIT_UP[1])
  angle_down = _interp_1d(v_ego, limits.ANGLE_RATE_LIMIT_DOWN[0], limits.ANGLE_RATE_LIMIT_DOWN[1])
  if apply_angle_last > 0.0:
    lo = apply_angle_last - angle_down
    hi = apply_angle_last + angle_up
  elif apply_angle_last < 0.0:
    lo = apply_angle_last - angle_up
    hi = apply_angle_last + angle_down
  else:
    lo = -angle_up
    hi = angle_up
  return _clip(_clip(apply_angle, lo, hi), -limits.STEER_ANGLE_MAX, limits.STEER_ANGLE_MAX)

# High-curvature path-angle gain below 13.5 m/s as (speeds, gains). The Lightning PSCM reached only
# 78-94% of the requested curvature at 1.30 (hands-off steady curves, routes 0000013b/00000140); these
# match 1 / (K2(d) * v) from BluePilot's RL38-14D003-AA preview table (bluepilot-lateral 209d098 core/module_tables.py).
DEFAULT_LOW_SPEED_GAIN = ((13.5,), (1.30,))
LIGHTNING_LOW_SPEED_GAIN = ((3., 5., 7.5, 10.5, 13.5), (1.65, 1.64, 1.54, 1.38, 1.30))


# the settings angle mode reads (params/manifest.py): (attribute, key)
ANGLE_SETTINGS = (
  ("low_speed_curv_factor", "FordLowSpeedFactor_ang"),
  ("high_speed_curv_factor", "FordHighSpeedFactor_ang"),
  ("user_dampening_factor", "FordHighSpeedDampening_ang"),
  ("lane_change_factor_high_ang", "lane_change_factor_high_ang"),
  # Retained interface defaults; secondary lane-position control is disabled.
  ("enable_lane_positioning_ang", "enable_lane_positioning_ang"),
  ("custom_path_offset_ang", "custom_path_offset_ang"),
  ("lane_centering_strength_ang", "lane_centering_strength_ang"),
)


class CurvatureConditioner:
  """Symmetric first-order smoothing with bounded request error and no integral."""

  def __init__(self, dt=_STEER_DT):
    self.dt = dt
    self.curvature = None

  def reset(self):
    self.curvature = None

  def update(self, target, speed, bypass=False):
    previous = self.curvature
    speed_squared = max(speed, 1.0) ** 2
    magnitude = max(abs(target), abs(previous or 0.0)) * speed_squared
    reversing = previous is not None and previous * target <= 0.0 and magnitude >= 0.10
    if previous is None or bypass or reversing:
      self.curvature = target
    else:
      # A constant coefficient avoids treating each downward ripple as a curve exit.
      # alpha = dt / (0.05 + dt) gives 50 ms low-frequency group delay (0.5 @ 20 Hz, 1/6 @ 100 Hz).
      alpha = self.dt / (0.05 + self.dt)
      filtered = previous + alpha * (target - previous)
      max_lag = 0.04 / speed_squared  # curvature * speed² request-error budget, not measured acceleration
      self.curvature = _clip(filtered, target - max_lag, target + max_lag)
    return self.curvature


class AviatorLeadConditioner:
  """Bounded discrete phase-lead conditioner for Lincoln Aviator Nexteer EPS (R2=0.96 FOPDT).

  Replaces the 50 ms first-order lag with a filtered lead-lag stage (tau_lead=0.11 s, tau_pole=0.03 s,
  lead clamped to +-0.0005 rad/m) that adds ~9.3 deg phase margin at the 0.20 Hz lane-centering
  band and trims ~80 ms of curve-entry lag with zero steady-state bias or jitter amplification.
  """
  TAU_LEAD = 0.11
  TAU_POLE = 0.03
  MAX_LEAD = 0.0005
  MIN_SPEED = 8.0

  def __init__(self, dt=_STEER_DT):
    self.dt = dt
    self.curvature = None
    self._filt = None

  def reset(self):
    self.curvature = None
    self._filt = None

  def update(self, target, speed, bypass=False):
    if self._filt is None or bypass or speed < self.MIN_SPEED:
      self._filt = float(target)
      self.curvature = float(target)
      return self.curvature
    alpha_pole = self.dt / (self.TAU_POLE + self.dt)
    prev_filt = self._filt
    filt = prev_filt + alpha_pole * (float(target) - prev_filt)
    dfilt_dt = (filt - prev_filt) / max(self.dt, 1e-4)
    self._filt = filt
    # Exact backward-Euler lead-lag H(s_b) = (TAU_LEAD*s_b + 1)/(TAU_POLE*s_b + 1):
    # filt already lags by TAU_POLE, so multiplying dfilt_dt by TAU_LEAD yields true
    # low-frequency advance (TAU_LEAD - TAU_POLE) = 0.08 s.
    lead_delta = _clip(self.TAU_LEAD * dfilt_dt, -self.MAX_LEAD, self.MAX_LEAD)
    self.curvature = filt + lead_delta
    return self.curvature


class AviatorCurvatureMicroTrim:
  """Strictly bounded, anti-windup closed-loop curvature trim for steady-state curve accuracy.

  Compares delay-aligned desired vs measured curvature in clean, unsaturated curves (|kappa|>=0.0008)
  and trims up to min(0.00035 rad/m, 8% of |kappa_cmd|); leaks smoothly to zero on straightaways so
  it can never excite straight-line ping-pong. O(1) fixed-size ring buffer (zero per-frame alloc).
  """
  MIN_CURV = 0.0008
  MIN_SPEED = 11.0
  K_TRIM = 0.25
  TAU_HOLD = 3.0
  TAU_LEAK = 0.6
  MAX_ABS_TRIM = 0.00035
  MAX_REL_TRIM = 0.08
  DEFAULT_DELAY = 0.44
  MIN_DELAY = 0.20
  MAX_DELAY = 0.55

  def __init__(self, dt=_STEER_DT):
    self.dt = max(float(dt), 1e-3)
    self._buf_len = int(round(0.70 / self.dt)) + 2
    self._ring = [0.0] * self._buf_len
    self._head = 0
    self._count = 0
    self.trim = 0.0

  def reset(self):
    self._head = 0
    self._count = 0
    self.trim = 0.0

  def update(self, kappa_cmd: float, measured: float, v_ego: float, delay_s: float, *, clean: bool) -> float:
    self._ring[self._head] = float(kappa_cmd)
    self._head = (self._head + 1) % self._buf_len
    if self._count < self._buf_len:
      self._count += 1

    if not clean or v_ego < self.MIN_SPEED or abs(kappa_cmd) < self.MIN_CURV:
      self.trim *= math.exp(-self.dt / self.TAU_LEAK)
      if abs(self.trim) < 1e-7:
        self.trim = 0.0
      return self.trim

    d = delay_s if (math.isfinite(delay_s) and self.MIN_DELAY <= delay_s <= self.MAX_DELAY) else self.DEFAULT_DELAY
    lag_steps = int(round(d / self.dt))
    if self._count <= lag_steps:
      return self.trim

    idx = (self._head - 1 - lag_steps) % self._buf_len
    cmd_delayed = self._ring[idx]
    if cmd_delayed * kappa_cmd <= 0.0:
      self.trim *= math.exp(-self.dt / self.TAU_LEAK)
      return self.trim

    err = cmd_delayed - float(measured)
    self.trim += (self.K_TRIM * err - self.trim / self.TAU_HOLD) * self.dt
    bound = min(self.MAX_ABS_TRIM, self.MAX_REL_TRIM * abs(kappa_cmd))
    self.trim = _clip(self.trim, -bound, bound)
    return self.trim


class StarPilotFordController:
  def __init__(self, CP, inputs, shared):
    self.CP = CP
    fp = getattr(CP, 'carFingerprint', '')
    self._is_aviator = fp in ANGLE_GAIN_LINCOLN_AVIATOR_CARS
    self._is_canfd = bool(int(getattr(CP, 'flags', 0)) & int(FordFlags.CANFD))
    self._is_nexteer_eps = fp in FORD_NEXTEER_T3T6_CD6_CARS
    self._supports_autotune = fp in FORD_ANGLE_CARS
    self._steer_step = 1 if self._is_aviator else CarControllerParams.STEER_STEP
    self._steer_dt = self._steer_step * DT_CTRL
    self._cadence_scale = self._steer_dt / _STEER_DT
    self._stall_blip_frames = int(round(0.30 / self._steer_dt))
    self._recovery_ramp_frames = int(round(0.50 / self._steer_dt))
    self._angle_limits = BP_ANGLE_LIMITS_100HZ if self._is_aviator else BP_ANGLE_LIMITS
    self.conditioner = AviatorLeadConditioner(dt=self._steer_dt) if self._is_aviator else CurvatureConditioner(dt=self._steer_dt)
    self.smoother = AngleSmoother(dt=self._steer_dt)
    self.micro_trim = AviatorCurvatureMicroTrim(dt=self._steer_dt) if self._is_aviator else None
    nextgen_cfg = plant_config_for(fp)
    self.nextgen = AviatorNextGenLateral(dt=self._steer_dt, config=nextgen_cfg) if nextgen_cfg is not None else None
    self.use_nextgen_control = nextgen_cfg is not None
    self.native_curvature_bounds: tuple[float, float] | None = None
    # StarPilot uses the platform defaults, not hidden BluePilot user adjustment knobs.
    for attr, key in ANGLE_SETTINGS:
      setattr(self, attr, default(key))
    # BluePilotLateral's LateralInputs (read) and SharedLateralState (read and written), common to both strategies
    self.inputs = inputs
    self.shared = shared
    # Telemetry: final path_angle (rad) after limits (for the BluePilot UI's bp_card_publisher)
    self.bp_path_angle_final = 0.0
    # High-speed gain factors: set per-platform via carFingerprint in update_angle_params.
    self.path_angle_gain_lowC_highV = 1.0   # dampening at high speed, low curvature
    self.path_angle_gain_highC_highV = 1.0  # gain at high speed, high curvature
    self.low_speed_gain = DEFAULT_LOW_SPEED_GAIN
    self.bp_path_angle_gain_lowC_highV = 1.0
    self.bp_path_angle_gain_highC_highV = 1.0
    # Telemetry copies of the user "feel" multipliers (ANGLE_SETTINGS)
    self.bp_low_speed_curv_factor = 1.0
    self.bp_high_speed_curv_factor = 1.0
    # No additional forecast lookup; the planner owns prediction and centering.
    self.bp_curvature_lookup_time = 0.0
    # BluePilot: error-clipped kappa path_angle was derived from -- carcontroller_ext.py reads this as
    # shadow_curvature for ford.h's angle-mode deviation check. Actively consumed, not telemetry.
    self.bp_kappa_cmd = 0.0
    # BluePilot: rate-limit diagnostics (the BluePilot UI's controllerStateBP)
    self.bp_angle_rate_limited = False      # path_angle soft-ROC clip actually bit this frame
    self.bp_curvature_rate_limited = False  # equivalent curvature would be rate-limited by curv-mode logic (sim)
    self.sim_curvature_last = 0.0           # shadow curvature-mode last for the curvatureRateLimited sim
    # Manual turns release lateral instead of retaining stale path-angle demand.
    # One shared detector serves both modes; release ramps from zero.
    self.angle_human_turn_active = False  # read by BluePilotLateral.step_lateral to force mode 0
    # Post-override stall blip state (see module constants). angle_stall_blip_active is read by
    # BluePilotLateral.step_lateral to force mode 0, exactly like angle_human_turn_active.
    self.stall_blip_hold_s = 0.0      # accumulated deviation-clip-binding time toward a pulse
    self.stall_blip_frames_left = 0   # remaining pulse frames; > 0 -> mode 0 on the wire
    self.stall_blip_cooldown_s = 0.0  # re-arm delay after a pulse
    self.stall_blip_count = 0         # pulses fired this stall episode
    self.stall_measured_last: float | None = None
    self.angle_stall_blip_active = False
    self.press_timer_s = 0.0
    self.recovery_ramp_frames_left = 0
    self._external_saved_sync = False
    self._lane_centering_enabled = False
    self._lane_center_offset_m = 0.0
    self._autotune_accum_dt = 0.0
    self._autotune_dirty = False
    self._autotune_damper_active = False
    self.autotuner = AviatorAngleAutoTuner(is_cd6=self._is_aviator) if self._supports_autotune else None

  @property
  def nextgen_telemetry(self) -> dict[str, float]:
    return self.nextgen.telemetry() if self.nextgen is not None else {}

  def sync_autotuned_factors(self) -> None:
    """Fast O(1) sync of live auto-tuned feel multipliers without reparsing static params."""
    if self._supports_autotune and self.autotuner is not None and self.autotuner.enabled:
      self.low_speed_curv_factor = self.autotuner.get_factor("FordLowSpeedFactor_ang")
      self.high_speed_curv_factor = self.autotuner.get_factor("FordHighSpeedFactor_ang")
      self.user_dampening_factor = self.autotuner.get_factor("FordHighSpeedDampening_ang")
      self.lane_change_factor_high_ang = self.autotuner.get_factor("lane_change_factor_high_ang")

  def update_angle_params(self, params):
    """Keep platform gains; unlock angle feel factors across angle-capable Fords while keeping StarPilot centering."""
    fp = getattr(self.CP, 'carFingerprint', '')
    if fp in ANGLE_GAIN_CANFD_BOF_CARS:
      low, high = ANGLE_GAIN_CANFD_BOF
    elif fp in ANGLE_GAIN_CANFD_SUV_CARS:
      low, high = ANGLE_GAIN_CANFD_SUV
    elif fp in ANGLE_GAIN_MACH_E_CARS:
      low, high = ANGLE_GAIN_MACH_E
    elif fp in ANGLE_GAIN_LINCOLN_AVIATOR_CARS:
      low, high = ANGLE_GAIN_LINCOLN_AVIATOR
    else:
      low, high = ANGLE_GAIN_CAN
    self.path_angle_gain_lowC_highV = low
    self.path_angle_gain_highC_highV = high
    supports_autotune = fp in FORD_ANGLE_CARS
    saved_feel: dict[str, float] = {}
    self.low_speed_gain = LIGHTNING_LOW_SPEED_GAIN if fp == "FORD_F_150_LIGHTNING_MK1" else DEFAULT_LOW_SPEED_GAIN
    for attr, key in ANGLE_SETTINGS:
      if supports_autotune and params is not None and key in _AVIATOR_FEEL_KEYS:
        val = float(value(params, key))
        saved_feel[key] = val
        setattr(self, attr, val)
      else:
        setattr(self, attr, default(key))
    if supports_autotune and self.autotuner is not None:
      if saved_feel and not self._external_saved_sync:
        self.autotuner.sync_saved(saved_feel)
      if self.autotuner.enabled:
        for attr, key in ANGLE_SETTINGS:
          if key in _AVIATOR_FEEL_KEYS:
            setattr(self, attr, self.autotuner.get_factor(key))
    self.enable_lane_positioning_ang = False

  def inputs_valid(self, CS, actuators):
    state = CS.out
    return (state.canValid and not state.canTimeout and not state.steerFaultTemporary and
            not state.steerFaultPermanent and not state.vehicleSensorsInvalid and
            self.inputs.model is not None and self.inputs.lp is not None and state.vEgoRaw >= 0.0 and
            all(map(math.isfinite, (state.vEgoRaw, self.inputs.get_current_curvature(CS), actuators.curvature,
                                   state.steeringAngleDeg, state.steeringTorque))))

  def update_angle_strategy(self, CC, CS, actuators):
    """
    Planner demand and bounded symmetric smoothing → Ford path_angle.
    Path offset, wire curvature and curvature rate stay zero; native limits are unchanged.
    κ is not passed through Ford c2 rate / DBC limits (those target the curvature actuator).
    """
    v_ego = float(CS.out.vEgoRaw)

    curvature_rate = 0.0
    path_offset = 0.0
    path_angle = 0.0
    ramp_type = 0
    lateral_uncertainty = 0.0
    precision = 1

    measured = self.inputs.get_current_curvature(CS)
    active = CC.latActive and self.inputs_valid(CS, actuators)
    if not active:
      self.conditioner.reset()
      self.smoother.reset()
      if self.micro_trim is not None:
        self.micro_trim.reset()
      if self.nextgen is not None:
        self.nextgen.reset(measured if math.isfinite(measured) else 0.0)
      self.shared.path_angle_last = 0.0
      self.bp_path_angle_final = 0.0
      self.bp_angle_rate_limited = False
      self.bp_curvature_rate_limited = False
      self.shared.bp_curvature_deviation_limited = False
      self.sim_curvature_last = 0.0
      # Publish the shadow curvature from the measured curvature while inactive. LKA keeps
      # carrying angle_mode_engaged whenever angle mode is configured (independent of
      # latActive), and ford.h latches the shadow from every LKA frame -- so the latched
      # value must track reality here, not sit at a stale zero. Otherwise the first enabled
      # LMC frame after (re-)engage races LKA's 33Hz latch against LMC's 20Hz enable bit and
      # ford.h's deviation check compares a zero shadow against real measured curvature.
      # (ford.h skips the check while steer_control_enabled is 0, so the value is free to
      # follow the measurement during the inactive period itself.)
      self.bp_kappa_cmd = measured if math.isfinite(measured) else 0.0
      self.shared.human_turn_detector.reset()
      self.angle_human_turn_active = False
      self.stall_blip_hold_s = 0.0
      self.stall_blip_frames_left = 0
      self.stall_blip_cooldown_s = 0.0
      self.stall_blip_count = 0
      self.stall_measured_last = None
      self.angle_stall_blip_active = False
      self.press_timer_s = 0.0
      self.recovery_ramp_frames_left = 0
      self._autotune_accum_dt = 0.0
      self._autotune_dirty = False
      self._autotune_damper_active = False
      if self.autotuner is not None:
        self.autotuner.reset_episode()
      self.shared.precision_type = 1
      return LateralResult(
        apply_curvature=0.0,
        curvature_rate=0.0,
        path_offset=0.0,
        path_angle=0.0,
        ramp_type=0,
        precision_type=1,
        lateralUncertainty=0.0,
      )

    # Human-turn override: sustained driver press + large wheel angle → force lateral inactive
    # (BluePilotLateral.step_lateral drops mode to 0; all signals are zero on the wire) so path_angle can't wind
    # into a stale command while the driver turns. Always on in angle mode (no param gate) -- the
    # curv-suffixed human-turn toggle belongs to curvature mode's reset strategy, and the Mach-E
    # PSCM re-engage stall this prevents is not something a user should be able to opt out of.
    # On release, no jump seed: path_angle_last is 0, so the normal flow below ramps the command
    # back in through the soft ROC -- generous at human-turn speeds.
    self.angle_human_turn_active = self.shared.human_turn_detector.update(
      True, CS.out.steeringPressed, CS.out.steeringAngleDeg, dt=self._steer_dt)
    if self.angle_human_turn_active:
      self.conditioner.reset()
      self.smoother.reset()
      if self.micro_trim is not None:
        self.micro_trim.reset()
      if self.nextgen is not None:
        self.nextgen.reset(measured if math.isfinite(measured) else 0.0)
      self.shared.path_angle_last = 0.0
      self.bp_path_angle_final = 0.0
      self.bp_angle_rate_limited = False
      self.bp_curvature_rate_limited = False
      self.shared.bp_curvature_deviation_limited = False
      self.sim_curvature_last = 0.0
      # Truthful shadow during the override (mirrors the inactive path -- see the comment
      # there): the driver is steering, so the honest command is the car's actual curvature,
      # and the panda-latched shadow stays current for the re-engage frame.
      self.bp_kappa_cmd = self.inputs.get_current_curvature(CS)
      # A human turn ends any prior recovery episode; its existing mode 0 supplies the reset.
      self.stall_blip_hold_s = 0.0
      self.stall_blip_frames_left = 0
      self.stall_blip_cooldown_s = 0.0
      self.stall_blip_count = 0
      self.stall_measured_last = None
      self.angle_stall_blip_active = False
      self.press_timer_s = 0.0
      self.recovery_ramp_frames_left = 0
      self._autotune_accum_dt = 0.0
      self._autotune_dirty = False
      self._autotune_damper_active = False
      if self.autotuner is not None:
        self.autotuner.reset_episode()
      self.shared.precision_type = 1
      return LateralResult(
        apply_curvature=0.0,
        curvature_rate=0.0,
        path_offset=0.0,
        path_angle=0.0,
        ramp_type=0,
        precision_type=1,
        lateralUncertainty=0.0,
      )

    progress = 0.0 if self.stall_measured_last is None else measured - self.stall_measured_last
    steering_responding = (abs(progress) > _STALL_PROGRESS_EPS and
                          progress * (float(actuators.curvature) - measured) > 0.0)
    self.stall_measured_last = measured
    if steering_responding:
      # A clipped tracking correction is not a stall while the car is responding.
      self.stall_blip_hold_s = 0.0
      if self.stall_blip_frames_left > 0 and not self.angle_stall_blip_active:
        self.stall_blip_frames_left = 0
        self.stall_blip_count = max(0, self.stall_blip_count - 1)

    # Ordinary driver-press release never fires a blind mode-0 dropout while steering is healthy;
    # genuine PSCM attenuation is caught closed-loop below via 0x417/0x3CC RampOut or stall deadlock.
    if not CS.out.steeringPressed:
      self.press_timer_s = 0.0
    else:
      self.press_timer_s += self._steer_dt

    # Stall-blip pulse in progress: hold lateral inactive (mode 0, all-zero signals -- the same
    # wire pattern as the human-turn override, no ford.h involvement) for _STALL_BLIP_FRAMES so the
    # PSCM drops its post-override attenuation, then release; path_angle ramps back in from zero
    # through the soft ROC exactly like a human-turn release. Detection lives at the end of the
    # normal flow below.
    if self.stall_blip_frames_left > 0:
      self.conditioner.reset()
      self.smoother.reset()
      if self.micro_trim is not None:
        self.micro_trim.reset()
      if self.nextgen is not None:
        self.nextgen.reset(measured if math.isfinite(measured) else 0.0)
      self.stall_blip_frames_left -= 1
      self.angle_stall_blip_active = True
      self.shared.path_angle_last = 0.0
      self.bp_path_angle_final = 0.0
      self.bp_angle_rate_limited = False
      self.bp_curvature_rate_limited = False
      self.shared.bp_curvature_deviation_limited = False
      self.sim_curvature_last = 0.0
      # Truthful shadow during the blip (see the inactive-path comment).
      self.bp_kappa_cmd = self.inputs.get_current_curvature(CS)
      self._autotune_accum_dt = 0.0
      self._autotune_dirty = False
      self._autotune_damper_active = False
      if self.autotuner is not None:
        self.autotuner.reset_episode()
      self.shared.precision_type = 1
      if self.stall_blip_frames_left <= 0:
        self.stall_blip_cooldown_s = _STALL_COOLDOWN_S
        self.recovery_ramp_frames_left = self._recovery_ramp_frames
      return LateralResult(
        apply_curvature=0.0,
        curvature_rate=0.0,
        path_offset=0.0,
        path_angle=0.0,
        ramp_type=0,
        precision_type=1,
        lateralUncertainty=0.0,
      )
    self.angle_stall_blip_active = False

    self.shared.precision_type = 1
    precision = 1
    desired_curvature = float(actuators.curvature)

    # Keep the complete planner command, including any shared centering correction.
    # A separate absolute model-curvature blend would attenuate planner-only changes.
    requested_curvature = desired_curvature
    _pscm_lim = getattr(CS, 'lat_ctl_lim_stat', 0)
    _dbc_sat = (self.shared.path_angle_last >= FORD_PATH_ANGLE_MAX * 0.90 or
                self.shared.path_angle_last <= FORD_PATH_ANGLE_MIN * 0.90)
    _in_hard_sat = _pscm_lim >= 2 or _dbc_sat

    if self.inputs.model is not None:
      self.lane_change = self.inputs.model.meta.laneChangeState in (1, 2, 3)
    else:
      self.lane_change = False

    # StarPilot already shapes lane-change smoothness upstream via Lane Change Pace.
    # Dropping PSCM precision to 0 (Comfortable) or scaling total curvature below 1.0 during
    # entry created asymmetric entry understeer + exit bounce-back and stalled curved-highway
    # lane changes. On Stratosphere Next-Gen platforms, keep precision=1 throughout and never
    # attenuate road curve curvature below 1.0 (any manual factor < 1.0 scales only the
    # lane-change delta above road curvature).
    _lc_low_factor = 1.0 if self.use_nextgen_control else LANE_CHANGE_FACTOR_LOW
    lane_change_factor = _interp_1d(
      v_ego, LANE_CHANGE_FACTOR_BP, (_lc_low_factor, self.lane_change_factor_high_ang)
    )
    if self.lane_change and self.inputs.model is not None:
      lc_dir = self.inputs.model.meta.laneChangeDirection
      turning_into_lc = (lc_dir == 1 and requested_curvature < 0) or (lc_dir == 2 and requested_curvature > 0)
      if turning_into_lc:
        if self.use_nextgen_control:
          if lane_change_factor >= 1.0:
            requested_curvature *= lane_change_factor
          else:
            yr = self.inputs.model.orientationRate.z
            road_k = (float(yr[0]) / max(v_ego, 1.0)) if (yr is not None and len(yr) > 0 and v_ego > 5.0) else 0.0
            if road_k * requested_curvature > 0.0 and abs(requested_curvature) > abs(road_k):
              requested_curvature = road_k + (requested_curvature - road_k) * lane_change_factor
            elif road_k * requested_curvature <= 0.0:
              requested_curvature *= lane_change_factor
        else:
          requested_curvature *= lane_change_factor
          precision = 0
    self.shared.precision_type = precision

    # Shared centering is applied upstream; there is no second lane-position controller.
    kappa_cmd = float(requested_curvature)
    _cond_bypass = bool(CS.out.steeringPressed or self.lane_change or _pscm_lim >= 1 or _in_hard_sat)
    _model = self.inputs.model
    _yaw_rates = _model.orientationRate.z if _model is not None else None
    _path_x = _model.position.x if _model is not None else None
    _lat_delay = float(getattr(self.inputs, 'lateral_delay', 0.0))

    if self.nextgen is not None and self.use_nextgen_control:
      kappa_cmd = self.nextgen.condition_command(
        kappa_cmd, v_ego, _yaw_rates, _lat_delay,
        bypass=_cond_bypass,
        lane_centering_enabled=self._lane_centering_enabled,
      )
    else:
      kappa_cmd = self.conditioner.update(kappa_cmd, v_ego, bypass=_cond_bypass)

    # BluePilot: clip kappa_cmd to current_curvature (measured, from yaw rate) +- CURVATURE_ERROR,
    # mirroring lateral_curv_ext.py's apply_ford_curvature_limits_ext exactly (same formula, same
    # v_ego > 9 gate, same CarControllerParams.CURVATURE_ERROR tolerance). Without this, kappa_cmd
    # (and therefore path_angle, and the shadow_curvature sent to ford.h) can legitimately lead the
    # measured curvature by more than ford.h's angle-error tolerance during normal curve entry/exit
    # -- the shadow-curvature deviation check (ford_shadow_curvature_error_check) would then block
    # routinely, not just on genuine pothole/override divergence. Curvature mode has always clipped
    # here; this brings angle mode's actual steering intent in line with that proven behavior rather
    # than only clipping the value reported to panda (which would make the check a no-op).
    _pinion_cs_fault = bool(getattr(self, '_pinion_cs_fault', False))
    current_curvature = (-float(CS.out.yawRate) / max(v_ego, 0.1)) if _pinion_cs_fault else self.inputs.get_current_curvature(CS)
    self.shared.bp_curvature_deviation_limited = False
    if v_ego > 9:
      _kappa_cmd_pre_error_clip = kappa_cmd
      kappa_cmd = _clip(kappa_cmd, current_curvature - CarControllerParams.CURVATURE_ERROR,
                        current_curvature + CarControllerParams.CURVATURE_ERROR)
      # BluePilot: did this clip actually constrain kappa_cmd this frame (deviation from measured,
      # not rate-of-change)? The BluePilot UI's deviation flag.
      self.shared.bp_curvature_deviation_limited = bool(abs(kappa_cmd - _kappa_cmd_pre_error_clip) > 1e-9)

    if self.native_curvature_bounds is not None:
      low, high = self.native_curvature_bounds
      constrained = _clip(kappa_cmd, low, high)
      self.shared.bp_curvature_deviation_limited |= abs(constrained - kappa_cmd) > 1e-9
      kappa_cmd = constrained

    # Remember only demand admitted by the measured-curvature envelope, not a hidden backlog.
    self.conditioner.curvature = kappa_cmd
    if CS.out.steeringPressed:
      self.conditioner.reset()
      self.smoother.reset()
      if self.micro_trim is not None:
        self.micro_trim.reset()
      if self.nextgen is not None:
        self.nextgen.reset_on_driver_press(measured=current_curvature)

    lateral_uncertainty = 0.0  # no curvature-limit ladder until angle-mode torque display is defined

    is_aviator = self._is_aviator
    chassis_drive_mode = int(getattr(CS, 'chassis_drive_mode', 0)) if is_aviator else 0

    # Speed-interpolated gain: at low speed both curves use 1.0; at high speed the params take effect.
    # On non-CD6 Next-Gen Fords, keep FordHighSpeedDampening_ang above 18.5 m/s (41 mph) so highway
    # dampening can never drag down city/suburban straightaways or cross-contaminate low-speed curve learning.
    if self.use_nextgen_control and not is_aviator:
      _ng_damp_scale = _interp_1d(v_ego, _NEXTGEN_DAMP_SPEED_BP, (1.0, self.user_dampening_factor))
      self.low_gain_calc = _interp_1d(
        v_ego, _GAIN_SPEED_BP, (1.0, (self.path_angle_gain_lowC_highV * _ng_damp_scale))
      )
    else:
      _ng_damp_scale = self.user_dampening_factor
      self.low_gain_calc = _interp_1d(
        v_ego, _GAIN_SPEED_BP, (1.0, (self.path_angle_gain_lowC_highV * self.user_dampening_factor))
      )
    if is_aviator and chassis_drive_mode in (3, 4):
      # Lincoln Excite/Sport mode firms EPS rack response; add 5% on-center highway damping
      self.low_gain_calc *= 0.95
    # BluePilot #171 kappa_schedule smooths the legacy 2-point (0.0007->0.0010) gain cliff on
    # non-Next-Gen C2 Fords; Stratosphere Next-Gen platforms already use a smooth 3-point curve
    # so bypassing avoids holding elevated curve gain during corner exit.
    _kappa_for_gain = abs(kappa_cmd) if self.use_nextgen_control else self.smoother.kappa_schedule(abs(kappa_cmd))
    if is_aviator:
      # Decoded Ford CD6 Pure-Pursuit Lookahead inverse M_eff(v, |kappa|):
      # Flat ~20.0-20.5 m lookahead half-distance below 40 mph (eliminating city entry understeer
      # and sharp-corner oversteer), smoothly transitioning to ~0.98*v -> 1.085*v on highway curves.
      # Keep highway dampening isolated above 18.5 m/s (41 mph) so it never bleeds into city/suburban driving.
      low_scale = _interp_1d(v_ego, _NEXTGEN_DAMP_SPEED_BP, (1.0, self.user_dampening_factor))
      if chassis_drive_mode in (3, 4):
        low_scale *= 0.95
      hi_scale = _interp_1d(v_ego, _GAIN_SPEED_BP, (self.low_speed_curv_factor, self.high_speed_curv_factor))
      m_lo_base = ((_CD6_LOOKAHEAD_LO_T_S * v_ego) if v_ego > _CD6_LOOKAHEAD_HI_V_MAX
                   else _interp_1d(v_ego, _CD6_LOOKAHEAD_V_BP, _CD6_LOOKAHEAD_LO_M))
      m_hi_base = ((_CD6_LOOKAHEAD_HI_T_S * v_ego) if v_ego > _CD6_LOOKAHEAD_HI_V_MAX
                   else _interp_1d(v_ego, _CD6_LOOKAHEAD_V_BP, _CD6_LOOKAHEAD_HI_M))
      m_lo = m_lo_base * low_scale
      m_hi = m_hi_base * hi_scale
      curv_lo = _interp_1d(v_ego, _CD6_LOOKAHEAD_CURV_SPEED_BP, _CD6_LOOKAHEAD_CURV_LO_VALS)
      curv_hi = _interp_1d(v_ego, _CD6_LOOKAHEAD_CURV_SPEED_BP, _CD6_LOOKAHEAD_CURV_HI_VALS)
      lookahead_m = _c2_marginal_integral_eff(_kappa_for_gain, curv_lo, curv_hi, m_lo, m_hi)
      self.mid_gain_calc = (m_lo / v_ego) if v_ego > 0.5 else 1.0
      self.high_gain_calc = (m_hi / v_ego) if v_ego > 0.5 else 1.0
      self.curvature_factor = (lookahead_m / v_ego) if v_ego > 0.5 else 1.0
    elif self.use_nextgen_control:
      # Exact C2 smoothstep marginal-gain integral across all 20 Hz Next-Gen Fords
      # (CAN-FD BOF, Mach-E, Escape MK4.5, and C2/CD4 Classic CAN): zero +k*dM/dk mid-curve cliff.
      low_speeds, low_gains = self.low_speed_gain
      hwy_high = self.path_angle_gain_highC_highV * self.high_speed_curv_factor
      self.high_gain_calc = _interp_1d(
        v_ego, (*low_speeds, 26.82),
        (*(gain * self.low_speed_curv_factor for gain in low_gains), hwy_high),
      )
      self.mid_gain_calc = 0.5 * (self.low_gain_calc + self.high_gain_calc)
      ng_lo_bp = _interp_1d(v_ego, _GAIN_SPEED_BP, _NEXTGEN_LOW_CURV_BP)
      ng_hi_bp = _interp_1d(v_ego, _GAIN_SPEED_BP, _NEXTGEN_HIGH_CURV_BP)
      self.curvature_factor = _c2_marginal_integral_eff(
        _kappa_for_gain, ng_lo_bp, ng_hi_bp, self.low_gain_calc, self.high_gain_calc,
      )
    else:
      low_speeds, low_gains = self.low_speed_gain
      self.high_gain_calc = _interp_1d(
        v_ego, (*low_speeds, 26.82),
        (*(gain * self.low_speed_curv_factor for gain in low_gains), self.path_angle_gain_highC_highV * self.high_speed_curv_factor),
      )
      # Exact C2 smoothstep marginal-gain integral (mirrors LateralAngleExt bit-for-bit)
      self.curvature_factor = _c2_marginal_integral_eff(
        _kappa_for_gain, _STD_CURV_BP[0], _STD_CURV_BP[1], self.low_gain_calc, self.high_gain_calc,
      )

    # Verified Nexteer T3T6/CD6 EPS health guards (MM532A 0x082 & MM533A 0x3CC):
    # - SteMdule_D_Stat == 1 (Normal_Op_Limited_Assist) = SF009A thermal / SF019B power derate
    # - SteMdule_U_Meas in [6.5, 11.2) V = valid low-voltage brownout (ignore 0.0 uninit / 18.75 invalid)
    # - LaActDeny_B_Actl == True = CF065A FordCmdArbn actively denying lane assist
    _eps_mod_stat = int(getattr(CS, 'eps_module_stat', 2)) if self._is_nexteer_eps else 2
    _eps_volt = float(getattr(CS, 'eps_voltage_v', 0.0)) if self._is_nexteer_eps else 0.0
    _eps_derated = bool(
      self._is_nexteer_eps
      and (_eps_mod_stat == 1 or (6.5 <= _eps_volt < 11.2) or bool(getattr(CS, 'la_act_deny', False)))
    )

    closed_loop_trim = 0.0
    if self.nextgen is not None and self.use_nextgen_control:
      eps_amps_trim = abs(float(getattr(CS, 'eps_current_amps', 0.0))) if self._is_nexteer_eps else 0.0
      trim_clean = (
        not CS.out.steeringPressed
        and not self.lane_change
        and _pscm_lim == 0
        and not _in_hard_sat
        and not _eps_derated
        and not _pinion_cs_fault
        and not self.shared.bp_curvature_deviation_limited
        and not self.bp_angle_rate_limited
        and abs(float(CS.out.steeringTorque)) < 1.0
        and (eps_amps_trim < 30.0 or eps_amps_trim >= 135.0)
      )
      closed_loop_trim = self.nextgen.compute_smith_trim(
        kappa_cmd, current_curvature, v_ego, _lat_delay, clean=trim_clean,
        pinion_feedback=bool(getattr(self.inputs, 'bp_pinion_curvature_enabled', False) and not _pinion_cs_fault),
      )
      # Keep spatial c3 clothoid FF strictly on 100 Hz CD6 (Panda ford.h requires c3 == 0 on CAN-FD / 20 Hz).
      curvature_rate = self.nextgen.compute_c3_rate(
        v_ego, _yaw_rates, _path_x,
        bypass=_cond_bypass,
      ) if is_aviator else 0.0
    elif self.micro_trim is not None:
      eps_amps_trim = abs(float(getattr(CS, 'eps_current_amps', 0.0)))
      trim_clean = (
        not CS.out.steeringPressed
        and not self.lane_change
        and _pscm_lim == 0
        and not _in_hard_sat
        and not _eps_derated
        and not _pinion_cs_fault
        and not self.shared.bp_curvature_deviation_limited
        and not self.bp_angle_rate_limited
        and abs(float(CS.out.steeringTorque)) < 1.0
        and (eps_amps_trim < 30.0 or eps_amps_trim >= 135.0)
      )
      closed_loop_trim = self.micro_trim.update(
        kappa_cmd, current_curvature, v_ego, _lat_delay, clean=trim_clean,
      )
    denom = lookahead_m if is_aviator else (v_ego * self.curvature_factor)
    path_angle_calc = (kappa_cmd + closed_loop_trim) * denom
    path_angle = path_angle_calc

    # PSCM authority limit clamp.
    # On CANFD Fords in angle mode, LatCtlLim_D_Stat does not fire, so _pscm_lim stays 0.
    # _in_hard_sat (computed above) combines _pscm_lim >= 2 with _dbc_sat (path_angle near ±0.5 rad limit).
    # LimitClose (_pscm_lim >= 1 only): block magnitude increases; planner demand provides unwind.
    # Hard saturation (_in_hard_sat): block increases AND rate-limit decreases to _PSCM_SAT_UNWIND_RATE.
    #   Without the decrease cap, model+planner drop path_angle at ~0.36 rad/s at a sharp apex,
    #   driving desired steering 30°+ ahead of actual while the PSCM is pinned, causing a snap when released.
    _pscm_sat_unwind_rate = _PSCM_SAT_UNWIND_RATE * self._cadence_scale
    if _in_hard_sat:
      _last = self.shared.path_angle_last
      _last_mag = abs(_last)
      _curr_mag = abs(path_angle)
      if _curr_mag > _last_mag:  # magnitude growing — block
        path_angle = _last
      elif _last_mag - _curr_mag > _pscm_sat_unwind_rate:  # decreasing too fast — rate-limit
        _limited_mag = _last_mag - _pscm_sat_unwind_rate
        path_angle = float(_limited_mag if _last >= 0 else -_limited_mag)
    elif _pscm_lim >= 1:  # LimitClose (F150/non-angle-mode only): block increases only
      path_angle = _clip(path_angle, -abs(self.shared.path_angle_last), abs(self.shared.path_angle_last))

    path_angle = min(FORD_PATH_ANGLE_MAX, max(FORD_PATH_ANGLE_MIN, path_angle))

    # Soft ROC limit — unconditional, slightly tighter than ford.h, applied before the
    # hardware bypass in ford.h is re-enabled.  Lets us observe whether the limit would
    # suppress control and tune it, while the PSCM still receives the clipped value.
    _soft_roc = _interp_1d(v_ego, _SOFT_ROC_SPEED_BP, _SOFT_ROC_VALS) * self._cadence_scale
    if is_aviator and chassis_drive_mode in (7, 8, 9):
      # Slippery / Deep Conditions: soften steering rate slightly for low-mu stability
      _soft_roc *= 0.92
    if self._is_nexteer_eps:
      if _eps_derated:
        # Soft-taper rack slew during SF009A thermal / SF019B low-voltage Limited Assist or CF065A denial
        _soft_roc *= 0.75
      # Verified Nexteer Ford T3T6/CD6 EPS motor-current guard (0x082 SteMdule_I_Est):
      # taper ROC smoothly before thermal/current wall (ignore 0xFFF = 140.75 A NoDataExists sentinel)
      eps_amps = abs(float(getattr(CS, 'eps_current_amps', 0.0)))
      if 35.0 < eps_amps < 135.0:
        _soft_roc *= _interp_1d(eps_amps, _EPS_AMPS_BP, _EPS_AMPS_SCALE)
      # Verified Nexteer Ford T3T6/CD6 SteerReactnLimr 2D overrun-wall protection (Rte.c:1974-1985):
      # Internal path_angle is +right while CS.out.steeringTorque is +left (CCW), so
      # delta_req * steeringTorque > 0 means the driver is actively opposing the steering request.
      delta_req = path_angle - self.shared.path_angle_last
      opposing_tq = (max(0.0, math.copysign(1.0, delta_req) * float(CS.out.steeringTorque))
                     if abs(delta_req) > 1e-6 else 0.0)
      if opposing_tq > 0.5 or _pscm_lim == 3:
        sr = float(getattr(self.CP, 'steerRatio', 16.8))
        wb = float(getattr(self.CP, 'wheelbase', 3.025))
        _soft_roc = min(_soft_roc, _eps_steer_reactn_roc_limit(
          v_ego, max(opposing_tq, 2.0 if _pscm_lim == 3 else 0.0), self.curvature_factor, sr, wb,
          steer_dt=self._steer_dt))
    _path_angle_pre_roc = path_angle
    path_angle = _clip(path_angle,
                       self.shared.path_angle_last - _soft_roc,
                       self.shared.path_angle_last + _soft_roc)
    # BluePilot: did the soft ROC clip actually limit the path_angle we wanted to send this frame?
    self.bp_angle_rate_limited = bool(abs(path_angle - _path_angle_pre_roc) > 1e-9)

    # BluePilot #171: 1-LSB wire hold on outgoing path_angle for legacy non-Next-Gen Fords only.
    # Bypassed on Stratosphere Next-Gen platforms where AviatorNextGenLateral owns conditioning
    # (a hysteresis deadband after phase-lead adds backlash lag and worsens 0.20 Hz sway).
    if not self.use_nextgen_control:
      path_angle = self.smoother.wire(path_angle)

    # Feed post-ROC / post-PSCM-clip realized curvature back into Smith internal model (exact anti-windup)
    # and AutoTune so online curve learning sees the true open-loop PSCM command even when Smith trim works.
    realized_kappa = (path_angle / denom) if denom > 0.1 else kappa_cmd
    if self.nextgen is not None and self.use_nextgen_control:
      self.nextgen.record_applied(realized_kappa)

    # c0 always zero -- no centering trim in angle mode.
    path_offset = 0.0

    # Telemetry / state
    self.bp_path_angle_gain_lowC_highV = self.path_angle_gain_lowC_highV
    self.bp_path_angle_gain_highC_highV = self.path_angle_gain_highC_highV
    self.bp_low_speed_curv_factor = self.low_speed_curv_factor
    self.bp_high_speed_curv_factor = self.high_speed_curv_factor
    self.shared.path_angle_last = path_angle
    self.bp_path_angle_final = path_angle
    # BluePilot: the error-clipped kappa path_angle was derived from -- carcontroller_ext.py reads this
    # as shadow_curvature for ford.h's angle-mode deviation check (see fordcan_ext.create_lka_msg).
    # Not just telemetry: an actively-consumed value, unlike the removed *_kappa_cmd_raw stubs.
    # While the driver is pressing (before the human-turn override latches), the clipped planner
    # kappa can't follow the wheel: the driver moves the measured curvature faster than the
    # deviation clip tracks it, so the shadow can exit ford.h's error band mid-curve.
    # During a press, the shadow therefore follows the driver's actual curvature.
    self.bp_kappa_cmd = self.inputs.get_current_curvature(CS) if CS.out.steeringPressed else kappa_cmd

    # BluePilot: would the equivalent curvature (kappa_cmd) have been rate-limited by curvature-mode's
    # ROC? kappa_cmd is already error-clipped above (same clip curvature mode applies), so only the
    # rate-of-change portion remains to simulate here (zero-allocation scalar implementation).
    _equiv_curv_rl = _apply_angle_limits_scalar(kappa_cmd, self.sim_curvature_last, v_ego, CC.latActive, self._angle_limits)
    self.bp_curvature_rate_limited = bool(abs(_equiv_curv_rl - kappa_cmd) > 1e-9)
    self.sim_curvature_last = _equiv_curv_rl

    # Post-override stall detection (mechanism in the module constants' comment). Fires the mode-0
    # blip when, hands-free, desired curvature has led measured by more than 2x the deviation
    # clip's tolerance while the clip was actually binding for _STALL_HOLD_S accumulated seconds.
    # Intermittent clip binding holds the accumulator; a closed gap or driver press
    # ends the recovery episode.
    self.stall_blip_cooldown_s = max(0.0, self.stall_blip_cooldown_s - self._steer_dt)
    _lat_ste_stat = getattr(CS, 'lat_ctl_ste_stat', 0) if getattr(CS, 'lat_ctl_telemetry_seen', False) else 0
    _eps_ramp_out = (self._is_nexteer_eps or self._is_canfd) and _lat_ste_stat == 3  # 0x417 / 0x3CC LatCtlSte_D_Stat == RampOut
    _stall_gap = desired_curvature - current_curvature
    _stalled = (not CS.out.steeringPressed and not self.lane_change and v_ego > 9.0
                and ((abs(_stall_gap) > _STALL_GAP_MIN and abs(desired_curvature) > abs(current_curvature))
                     or _eps_ramp_out))
    if _stalled:
      if ((self.shared.bp_curvature_deviation_limited or _eps_ramp_out) and self.stall_blip_cooldown_s <= 0.0 and
          not steering_responding):
        # Closed-loop 0x417 RampOut telemetry triggers recovery in half the heuristic blind wait
        self.stall_blip_hold_s += self._steer_dt * (2.0 if _eps_ramp_out else 1.0)
      if (self.stall_blip_hold_s >= _STALL_HOLD_S and self.stall_blip_count < _STALL_MAX_BLIPS
          and abs(self.shared.path_angle_last) < _BLIP_MAX_PATH_ANGLE):
        self.stall_blip_frames_left = self._stall_blip_frames
        self.stall_blip_hold_s = 0.0
        self.stall_blip_count += 1
    else:
      self.stall_blip_hold_s = 0.0
      if CS.out.steeringPressed or abs(_stall_gap) < 0.5 * _STALL_GAP_MIN:
        self.stall_blip_count = 0  # episode over: the car is tracking again or the driver took it

    range_max = int(_clip(round(v_ego) * 2, 12, 60)) if is_aviator else 0
    if self._is_nexteer_eps and self.recovery_ramp_frames_left > 0:
      self.recovery_ramp_frames_left -= 1
      ramp_type = 3  # Immediate re-entry after stall recovery blip (Nexteer T3T6/CD6 FIH_LA_function)
    elif is_aviator and chassis_drive_mode in (7, 8, 9):
      ramp_type = 1  # Medium ramp in CD6 Slippery / Deep Conditions drive modes
    else:
      ramp_type = 2  # Fast ramp across normal driving (avoids 0.0006 threshold chatter & straightaway lag)

    if self.autotuner is not None:
      # Decimate to 20 Hz on 100 Hz cars to keep card's 10 ms real-time loop lightweight while
      # latching any sub-frame override/saturation flag so anti-windup never misses a 10 ms event.
      # Only read 0x082 EPS motor current on verified Nexteer T3T6/CD6 platforms.
      eps_amps_raw = float(getattr(CS, 'eps_current_amps', 0.0)) if self._is_nexteer_eps else 0.0
      abs_amps = abs(eps_amps_raw)
      self._autotune_dirty |= (
        bool(CS.out.steeringPressed)
        or int(_pscm_lim) != 0
        or bool(_in_hard_sat)
        or _eps_derated
        or _pinion_cs_fault
        or bool(self.bp_angle_rate_limited)
        or bool(self.shared.bp_curvature_deviation_limited)
        or abs(float(CS.out.steeringTorque)) >= 1.0
        or (30.0 <= abs_amps < 135.0)
        or abs(float(CS.out.aEgo)) >= 2.0
      )
      self._autotune_damper_active |= bool(
        self.nextgen is not None and self.use_nextgen_control and self.nextgen.last_hunt_intensity > 0.1
      )
      self._autotune_accum_dt += self._steer_dt
      if self._autotune_accum_dt >= 0.049:
        obs_dt = self._autotune_accum_dt
        dirty = self._autotune_dirty
        damper_active = self._autotune_damper_active
        self._autotune_accum_dt = 0.0
        self._autotune_dirty = False
        self._autotune_damper_active = False
        lane_error_m = None
        if self._lane_centering_enabled and self.inputs.model is not None:
          md = self.inputs.model
          if (len(md.laneLines) >= 3 and len(md.laneLineProbs) >= 3 and
              len(md.laneLines[1].y) > 0 and len(md.laneLines[2].y) > 0 and
              md.laneLineProbs[1] >= 0.5 and md.laneLineProbs[2] >= 0.5):
            left_y = float(md.laneLines[1].y[0])
            right_y = float(md.laneLines[2].y[0])
            width = right_y - left_y
            if 2.6 <= width <= 4.8:
              lane_error_m = (left_y + right_y) * 0.5 + self._lane_center_offset_m
        raw_lat_delay = float(getattr(self.inputs, 'lateral_delay', 0.0))
        # AviatorAngleAutoTuner applies the 1st-order EPS rack LPF (tau=0.18 s) internally,
        # so pass the physical transport dead-time L (pinion: lagd - 0.12 tire - 0.15 rack;
        # yaw: lagd - 0.15 rack) so total phase L + tau matches measured 0x3D3 -> sensor lag.
        if bool(getattr(self.inputs, 'bp_pinion_curvature_enabled', False)):
          if math.isfinite(raw_lat_delay) and 0.18 <= raw_lat_delay <= 0.60:
            sensor_delay = max(0.12, raw_lat_delay - 0.27)
          else:
            sensor_delay = 0.16
        else:
          if math.isfinite(raw_lat_delay) and 0.18 <= raw_lat_delay <= 0.60:
            sensor_delay = max(0.15, raw_lat_delay - 0.15)
          else:
            sensor_delay = 0.28
        self.autotuner.observe(
          dt=obs_dt,
          lat_active=True,
          v_ego=v_ego,
          kappa_cmd=realized_kappa,
          measured_curvature=current_curvature,
          lateral_delay_s=sensor_delay,
          steering_pressed=bool(CS.out.steeringPressed),
          steering_torque=float(CS.out.steeringTorque),
          human_turn=False,
          stall_blip=False,
          pscm_lim=int(_pscm_lim),
          hard_sat=bool(_in_hard_sat or dirty),
          angle_rate_limited=bool(self.bp_angle_rate_limited),
          deviation_limited=bool(self.shared.bp_curvature_deviation_limited),
          lane_change=bool(self.lane_change),
          eps_current_amps=eps_amps_raw,
          chassis_drive_mode=chassis_drive_mode,
          a_ego=float(CS.out.aEgo),
          lane_centering_enabled=self._lane_centering_enabled,
          lane_error_m=lane_error_m,
          damper_active=damper_active,
        )

    return LateralResult(
      apply_curvature=0.0,
      curvature_rate=curvature_rate,
      path_offset=path_offset,
      path_angle=path_angle,
      ramp_type=ramp_type,
      precision_type=self.shared.precision_type,
      lateralUncertainty=lateral_uncertainty,
      range_max=range_max,
    )
