import math
import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY

MAX_LAT_ACCEL = 2.8
HEAVY_VEHICLE_LAT_ACCEL = 1.95
MASS_LAT_ACCEL_BP = (1650.0, 2150.0)
MASS_LAT_ACCEL_VALS = (MAX_LAT_ACCEL, HEAVY_VEHICLE_LAT_ACCEL)
MAX_ACCEL_OFFSET = 0.5
MAX_OFFSET_JERK = 0.5
LOOKAHEAD_TIME = 6.0
CRUISE_LOOKAHEAD_TIME = 5.0
CRUISE_MAX_CURVATURE = 0.08
CRUISE_MIN_SPEED = 5.5
CRUISE_BRAKE_RAMP_END_SPEED = 7.0
CRUISE_MIN_DIST_M = 14.0
CRUISE_COAST_MAX = 0.50
CRUISE_TRUE_COAST = -0.15
CRUISE_MAX_BRAKE = 1.45
CRUISE_HIGH_CURV_LO = 0.0042
CRUISE_HIGH_CURV_HI = 0.0060
CRUISE_HIGH_CURV_MIN_SPEED = 7.0
CRUISE_SHARP_CURV_START = 0.0075
CRUISE_SHARP_CURV_LAT_A = 0.95
STEER_SHORTFALL_MIN_SPEED = 6.5
STEER_SHORTFALL_MIN_CURV = 0.0020
STEER_SHORTFALL_MIN_LAT_A = 1.10
STEER_SHORTFALL_CONFIRM_S = 0.15
STEER_SHORTFALL_SHAVE_S = 0.55
CRUISE_LIFT_JERK = 1.60
CRUISE_BRAKE_JERK = 0.85
CRUISE_RELEASE_JERK = 0.95
ROUGH_DC_TAU_S = 1.5
ROUGH_EMA_TAU_S = 3.5
ROUGH_SAMPLE_CLAMP = 1.20
# Calibrated above normal paved suburban/highway roads (Route 2a/29 p95 MAD <= 0.56 m/s^2):
# 0% false coasting on normal asphalt; engages smooth softening only on genuinely broken/washboard/gravel roads.
ROUGH_THRESH_LO = 0.58
ROUGH_THRESH_HI = 1.05
ROUGH_CURVE_REDUCTION_MAX = 0.12
ROUGH_COAST_START_FRAC = 0.45
ROUGH_COAST_MAX_DECEL = 0.22
ROUGH_COAST_MIN_SPEED = 11.0


def lat_accel_limit_for_mass(mass_kg: float) -> float:
  """Scale comfortable lateral-accel threshold smoothly for heavier SUVs and trucks."""
  if not np.isfinite(mass_kg) or mass_kg <= MASS_LAT_ACCEL_BP[0]:
    return MAX_LAT_ACCEL
  return float(np.interp(mass_kg, MASS_LAT_ACCEL_BP, MASS_LAT_ACCEL_VALS))


class CurveSpeed:
  def __init__(self, dt, *, max_lat_accel: float = MAX_LAT_ACCEL):
    self.dt = dt
    self.max_lat_accel = float(max_lat_accel) if np.isfinite(max_lat_accel) and max_lat_accel > 0.5 else MAX_LAT_ACCEL
    self.accel_offset = 0.0
    self.cruise_cap: float | None = None
    self._az_dc: float | None = None
    self.roughness_ema = 0.0
    self._shortfall_s = 0.0

  def reset(self):
    self.accel_offset = 0.0
    self.cruise_cap = None
    self._az_dc = None
    self.roughness_ema = 0.0
    self._shortfall_s = 0.0

  def observe_vertical_accel(self, az_mps2: float | None) -> float:
    """Track sustained road roughness via high-pass vertical accel EMA (rejects single joints & grade)."""
    if az_mps2 is None or not np.isfinite(az_mps2):
      self.roughness_ema *= math.exp(-self.dt / max(ROUGH_EMA_TAU_S, 1e-3))
      if self.roughness_ema < 1e-4:
        self.roughness_ema = 0.0
      return self.roughness_ema
    val = float(az_mps2)
    if self._az_dc is None:
      self._az_dc = val
      return self.roughness_ema
    alpha_dc = self.dt / (ROUGH_DC_TAU_S + self.dt)
    self._az_dc += alpha_dc * (val - self._az_dc)
    dev = min(abs(val - self._az_dc), ROUGH_SAMPLE_CLAMP)
    alpha_ema = self.dt / (ROUGH_EMA_TAU_S + self.dt)
    self.roughness_ema += alpha_ema * (dev - self.roughness_ema)
    return self.roughness_ema

  @property
  def roughness_fraction(self) -> float:
    return float(np.clip((self.roughness_ema - ROUGH_THRESH_LO) / (ROUGH_THRESH_HI - ROUGH_THRESH_LO), 0.0, 1.0))

  def update(self, model, roll):
    target = 0.0
    eff_limit = self.max_lat_accel * (1.0 - ROUGH_CURVE_REDUCTION_MAX * self.roughness_fraction)
    for t, v, yaw_rate in zip(model.position.t, model.velocity.x, model.orientationRate.z, strict=False):
      # lat_accel = v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * (roll + predicted_roll)
      lat_accel = v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * roll
      if t < LOOKAHEAD_TIME and abs(lat_accel) >= eff_limit:
        target = -MAX_ACCEL_OFFSET
        break
    max_step = MAX_OFFSET_JERK * self.dt
    self.accel_offset = float(np.clip(target, self.accel_offset - max_step, self.accel_offset + max_step))
    return self.accel_offset

  def cruise_accel_cap(
    self,
    model,
    roll: float,
    v_ego: float,
    a_cruise: float,
    *,
    desired_curvature: float = 0.0,
    measured_curvature: float = 0.0,
    steer_limited: bool = False,
    steering_pressed: bool = False,
  ) -> float | None:
    """Progressive coast-and-brake cap for harsh/extreme curves & steering-limited turns.

    Stays completely inactive (returns None) on straights and gentle highway/suburban sweepers,
    lifts throttle to true coast on tight turns approaching the comfort or steering authority limit
    (Route 2d Seg 9/10/39/44), and smoothly applies progressive braking on sharp/extreme curves
    (including tight <25 mph turns below CurveSpeedController's minimum speed floor). Requires >= 2
    consecutive horizon points to reject single-point vision noise.
    """
    if not (np.isfinite(v_ego) and np.isfinite(roll) and np.isfinite(a_cruise)) or v_ego < CRUISE_MIN_SPEED:
      self.cruise_cap = None
      self._shortfall_s = 0.0
      return None

    limit = self.max_lat_accel
    rough_frac = self.roughness_fraction
    eff_limit = limit * (1.0 - ROUGH_CURVE_REDUCTION_MAX * rough_frac)
    raw_cap: float | None = None
    consec_lift = 0
    consec_coast = 0
    consec_brake = 0
    consec_high_curv = 0
    best_lift_excess = 0.0
    best_coast_need = 0.0
    best_brake_need = 0.0
    best_high_curv = 0.0

    xs = model.position.x
    ts = model.position.t
    vs = model.velocity.x
    yrs = model.orientationRate.z
    for x, t, v, yaw_rate in zip(xs, ts, vs, yrs, strict=False):
      if t >= CRUISE_LOOKAHEAD_TIME:
        break
      if not (np.isfinite(x) and np.isfinite(v) and np.isfinite(yaw_rate)) or x < 0.0 or v < 3.0:
        consec_lift = consec_coast = consec_brake = consec_high_curv = 0
        continue
      curv = min(abs(yaw_rate) / v, CRUISE_MAX_CURVATURE)
      # Use pure kinematic lateral demand (100% left/right symmetric, consistent with v_safe=sqrt(limit/curv),
      # and immune to permanent windshield-mount roll offsets in vehicleParameters.roll; Route 2a Seg 4/5/8/13).
      lat_ego = curv * v_ego * v_ego
      lat_mod = abs(v * yaw_rate)
      lat_demand = max(lat_ego, lat_mod)

      # Twisty suburban/backroad curves (>= 2.8 /km) push EPS authority well before banked highway
      # sweepers (<= 1.6 /km): leaves gentle 0.95-1.15 m/s^2 sweepers untouched while lifting to true
      # coast on real tight turns (1.15-1.35 m/s^2) instead of powering through the apex (Route 2d Seg 9/10/44).
      tight_blend = float(np.clip((curv - 0.0016) / (0.0028 - 0.0016), 0.0, 1.0))
      lift_lat = (0.72 - 0.13 * tight_blend) * eff_limit    # 1.40 hwy -> 1.15 tight on 2300 kg SUV
      coast_lat = (0.84 - 0.15 * tight_blend) * eff_limit   # 1.64 hwy -> 1.35 tight on 2300 kg SUV
      brake_lat = (1.04 - 0.08 * tight_blend) * eff_limit   # 2.03 hwy -> 1.87 tight on 2300 kg SUV

      if lat_demand >= lift_lat:
        consec_lift += 1
        if consec_lift >= 2:
          lift_frac = float(np.clip((lat_demand - lift_lat) / max(coast_lat - lift_lat, 0.05), 0.0, 1.0))
          best_lift_excess = max(best_lift_excess, lift_frac)
      else:
        consec_lift = 0

      if lat_demand >= coast_lat and curv > 1e-4:
        consec_coast += 1
        if consec_coast >= 2:
          v_safe = math.sqrt(coast_lat / curv)
          if v_ego > v_safe:
            need = (v_safe * v_safe - v_ego * v_ego) / (2.0 * max(x, CRUISE_MIN_DIST_M))
            best_coast_need = min(best_coast_need, need)
      else:
        consec_coast = 0

      if lat_demand >= brake_lat and curv > 1e-4:
        consec_brake += 1
        if consec_brake >= 2:
          # Target comfortable cornering speed (0.84 * brake_lat) over >= 14 m horizon so braking
          # shaves excess overspeed smoothly without stabbing mid-corner brakes.
          v_safe = math.sqrt((0.84 * brake_lat) / curv)
          if v_ego > v_safe:
            need = (v_safe * v_safe - v_ego * v_ego) / (2.0 * max(x, CRUISE_MIN_DIST_M))
            best_brake_need = min(best_brake_need, need)
      else:
        consec_brake = 0

      if v_ego >= CRUISE_HIGH_CURV_MIN_SPEED and curv >= CRUISE_HIGH_CURV_LO:
        consec_high_curv += 1
        if consec_high_curv >= 2:
          best_high_curv = max(best_high_curv, curv)
          if curv >= CRUISE_SHARP_CURV_START:
            # Tight 90-deg city corners & hairpins (>= 7.5 /km, < 133 m radius): slow smoothly before
            # turn-in so steering rate & EPS curvature ceilings (~14 /km) keep clean margin without running wide.
            v_sharp = math.sqrt(CRUISE_SHARP_CURV_LAT_A / curv)
            if v_ego > v_sharp:
              need = (v_sharp * v_sharp - v_ego * v_ego) / (2.0 * max(x, CRUISE_MIN_DIST_M))
              best_brake_need = min(best_brake_need, max(-1.10, need))
      else:
        consec_high_curv = 0

    if best_brake_need < -CRUISE_COAST_MAX:
      # Extreme / sharp curve: smooth progressive braking up to -CRUISE_MAX_BRAKE (-1.45 m/s^2)
      raw_cap = float(np.clip(best_brake_need, -CRUISE_MAX_BRAKE, -CRUISE_COAST_MAX))
    elif best_coast_need < -0.05 or best_brake_need < -0.05:
      # Harsher curve: lift throttle to true engine-off coast (-0.15..-0.50 m/s^2)
      raw_cap = float(np.clip(min(best_coast_need, best_brake_need, CRUISE_TRUE_COAST), -CRUISE_COAST_MAX, CRUISE_TRUE_COAST))
    elif best_lift_excess > 0.0:
      # Moderate curve approaching comfort/EPS limit: taper positive accel smoothly down to true coast (-0.15)
      raw_cap = float(0.25 - (0.25 - CRUISE_TRUE_COAST) * best_lift_excess)

    # High-curvature accel ceiling (Route 2d Seg 39: stops +1.60 m/s^2 mid-turn blast on >= 4.2 /km corners)
    if best_high_curv >= CRUISE_HIGH_CURV_LO:
      hc_frac = float(np.clip((best_high_curv - CRUISE_HIGH_CURV_LO) / (CRUISE_HIGH_CURV_HI - CRUISE_HIGH_CURV_LO), 0.0, 1.0))
      hc_cap = float(1.10 - (1.10 - CRUISE_TRUE_COAST) * hc_frac)
      raw_cap = hc_cap if raw_cap is None else min(raw_cap, hc_cap)

    # Closed-loop steering-limit / curvature-shortfall coast guard: if the steering actuator is saturated
    # or falling short of desired curvature during a real turn, coast off throttle (and gently shave speed
    # if sustained) so lateral demand (curv * v^2) drops back inside steering authority.
    des_abs = abs(float(desired_curvature)) if np.isfinite(desired_curvature) else 0.0
    meas_abs = abs(float(measured_curvature)) if np.isfinite(measured_curvature) else 0.0
    des_lat = des_abs * v_ego * v_ego
    shortfall = (
      not steering_pressed
      and v_ego >= STEER_SHORTFALL_MIN_SPEED
      and des_abs >= STEER_SHORTFALL_MIN_CURV
      and (
        bool(steer_limited)
        or (des_lat >= STEER_SHORTFALL_MIN_LAT_A and meas_abs < 0.88 * des_abs and (des_abs - meas_abs) >= 0.00025)
      )
    )
    if shortfall:
      self._shortfall_s += self.dt
    else:
      self._shortfall_s = max(0.0, self._shortfall_s - 2.0 * self.dt)
    if self._shortfall_s >= STEER_SHORTFALL_CONFIRM_S:
      shave_ready = (
        (bool(steer_limited) and self._shortfall_s >= 0.30)
        or (meas_abs < 0.82 * des_abs and self._shortfall_s >= STEER_SHORTFALL_SHAVE_S)
      )
      sf_cap = -0.65 if (bool(steer_limited) and self._shortfall_s >= 0.30) else (-0.45 if shave_ready else -0.18)
      raw_cap = sf_cap if raw_cap is None else min(raw_cap, sf_cap)

    # Smoothly fade negative curve braking right above CRUISE_MIN_SPEED (12.3-15.7 mph) so accelerating
    # through a low-speed intersection turn never triggers an abrupt brake step at 12.4 mph (Route 2a Seg 9/13).
    if raw_cap is not None and raw_cap < 0.0 and v_ego < CRUISE_BRAKE_RAMP_END_SPEED:
      low_v_blend = float(np.clip((v_ego - CRUISE_MIN_SPEED) / (CRUISE_BRAKE_RAMP_END_SPEED - CRUISE_MIN_SPEED), 0.0, 1.0))
      raw_cap *= low_v_blend

    # Sustained severe road roughness (> 0.79 m/s^2 MAD, strictly above normal paved roads):
    # apply gentle coast-only cap (<= -0.22 m/s^2 above 25 mph) so broken/gravel surfaces ease off smoothly
    # across passive, CCD, and air suspensions without ever dragging on normal suburban asphalt.
    if rough_frac > ROUGH_COAST_START_FRAC and v_ego >= ROUGH_COAST_MIN_SPEED:
      rough_coast_f = float(np.clip((rough_frac - ROUGH_COAST_START_FRAC) / (1.0 - ROUGH_COAST_START_FRAC), 0.0, 1.0))
      rough_cap = -ROUGH_COAST_MAX_DECEL * rough_coast_f
      raw_cap = rough_cap if raw_cap is None else min(raw_cap, rough_cap)

    if raw_cap is None:
      if self.cruise_cap is None:
        return None
      # Smoothly release back toward current cruise acceleration once clear of the curve
      released = self.cruise_cap + CRUISE_RELEASE_JERK * self.dt
      if released >= max(a_cruise, 0.35):
        self.cruise_cap = None
        return None
      self.cruise_cap = released
      return self.cruise_cap

    # Seed from actual current a_cruise (never teleport from +1.1/+1.9 down to 0.35/0.0 in one 50 ms frame):
    # ease off positive throttle smoothly at CRUISE_LIFT_JERK, then ramp negative braking at CRUISE_BRAKE_JERK.
    prev = a_cruise if self.cruise_cap is None else self.cruise_cap
    down_jerk = CRUISE_LIFT_JERK if prev > 0.0 else CRUISE_BRAKE_JERK
    self.cruise_cap = float(np.clip(raw_cap, prev - down_jerk * self.dt, prev + CRUISE_RELEASE_JERK * self.dt))
    return self.cruise_cap
