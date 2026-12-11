"""Distance braking under the existing qualified Ioniq stop/hold intent."""

import math

from openpilot.starpilot.longitudinal.ioniq6_start import eligible as ioniq6_eligible
from opendbc.car.hyundai.canfd_stock_aol import KONA_IDLE_AOL_WORD, kona_idle_handoff_profile
from opendbc.car.hyundai.ioniq5pe_long_profile import qualified as ioniq5pe_qualified

MAX_AGE_NS = 150_000_000
STOP_RESERVE_M = .5
MIN_ACCEL = -3.5
MODEL_HANDOFF_S = .6
MODEL_HANDOFF_JERK = 1.5
MODEL_HANDOFF_RESERVE_BRAKING = -2.0


def kona_eligible(cp):
  return (kona_idle_handoff_profile(cp) and cp.alternativeExperience == 32 and
          cp.safetyConfigs[0].safetyParam == KONA_IDLE_AOL_WORD and
          math.isfinite(cp.longitudinalActuatorDelay) and 0.0 < cp.longitudinalActuatorDelay <= 2.0)


def eligible(cp):
  try:
    if cp.passive or cp.dashcamOnly or cp.notCar:
      return False
    fp = str(cp.carFingerprint)
    # Preserve upstream sealed-profile gating for Hyundai CAN-FD models whose stock
    # profiles require explicit safety/AOL qualification before distance braking.
    if fp == 'HYUNDAI_IONIQ_6':
      return ioniq6_eligible(cp)
    if fp == 'HYUNDAI_IONIQ_5_PE':
      return ioniq5pe_qualified(cp)
    if kona_idle_handoff_profile(cp):
      return kona_eligible(cp)
    delay = float(cp.longitudinalActuatorDelay)
    return bool(cp.openpilotLongitudinalControl and math.isfinite(delay) and 0.0 <= delay <= 2.0)
  except (AttributeError, IndexError, TypeError, ValueError, RuntimeError):
    return False


def distance_target(speed, acceleration, distance, delay, *, existing_brake=False, approach_decel=None):
  if (not all(math.isfinite(x) for x in (speed, acceleration, distance, delay)) or
      speed < 0 or distance < 0 or not 0 <= delay <= 2):
    return MIN_ACCEL
  realized_accel = max(acceleration, 0.)
  if (existing_brake or approach_decel is not None) and acceleration < 0. and delay > 0.:
    realized_accel = max(acceleration, -speed / delay)
  remaining = distance - speed * delay - .5 * realized_accel * delay**2 - STOP_RESERVE_M
  future_speed = speed + realized_accel * delay
  if existing_brake and speed > 0.05 and future_speed <= 0.:
    # Existing brake deceleration will already bring speed to zero within the actuator delay;
    # hold gentle kinematic braking instead of returning 0.0 m/s^2 (release -> re-slam oscillation).
    kinematic = -speed**2 / (2 * max(distance - STOP_RESERVE_M, .01))
    target = max(MIN_ACCEL, min(-0.4, kinematic))
  else:
    target = max(MIN_ACCEL, -future_speed**2 / (2 * max(remaining, .01)))
  if 0. < speed < 1.8:
    # Prevent 1 / max(remaining, 0.01) from slamming -3.5 m/s^2 in the final foot at walking pace
    # (Issue #21c): -1.25 m/s^2 stops from 0.6 m/s (1.3 mph) in ~5.5 in smoothly, ramping back to
    # full -3.5 m/s^2 authority by 1.8 m/s (4.0 mph).
    crawl_floor = -1.25 - 2.25 * max(0.0, (speed - 0.6) / 1.2)
    target = max(target, crawl_floor)
  if approach_decel is not None:
    # Keep the braking that made the handoff reachable and ease it out at walking pace.
    target = min(target, max(MIN_ACCEL, approach_decel, -speed / .25))
  return target


def smooth_handoff_target(
  v_ego: float,
  a_ego: float,
  obstacle_m: float,
  delay: float,
  a_prev: float,
  dt: float,
  *,
  should_stop: bool,
  fcw: bool = False,
  approach_decel: float | None = None,
) -> float | None:
  """Continuous physics-based stop target for smooth_handoff vehicles (approach safety envelope + final handoff).

  - During approach (`should_stop=False`): stays completely silent (returns None) while normal
    comfortable braking (`>= -2.35 m/s^2`) suffices, so strong E2E models stop smoothly on their
    own without extra jerk. If a late-braking model approaches too fast (`raw_target < -2.35`),
    ramps braking smoothly early instead of waiting for a 4.5 m panic cliff and overshooting.
  - During final stop (`should_stop=True`): preserves creeping smoothness (< 2.5 m/s) AND replaces
    the > 2.5 m/s slew-limiter bypass with a physics-progressive jerk limiter (1.5..4.5 m/s^3)
    so handoff never injects a single-tick 20 m/s^3 brake slam.
  """
  if not all(math.isfinite(x) for x in (v_ego, a_ego, obstacle_m, delay, a_prev, dt)) or dt <= 0.0:
    return None
  v = max(0.0, float(v_ego))
  obs_m = max(0.0, float(obstacle_m))
  raw_target = distance_target(v, float(a_ego), obs_m, float(delay), existing_brake=True, approach_decel=approach_decel)
  if not should_stop:
    # Early kinematic safety envelope: only intervene before handoff when the model is genuinely
    # coming in too hot (< -2.55 m/s^2 required) to stop cleanly before the stop bar.
    if raw_target >= -2.55 or v < 2.5 or obs_m > 32.0:
      return None
    if fcw:
      return raw_target
    slew = 2.3 if raw_target > -2.95 else 3.4
    return max(raw_target, min(float(a_prev), 0.0) - slew * dt)

  stop_target = raw_target
  if not fcw:
    kinematic_need = -(v * v) / (2.0 * max(obs_m - STOP_RESERVE_M, 0.25))
    if v < 2.5 and obs_m > 1.5 and (kinematic_need - 0.5) > -1.8:
      # Linear interpolation [0.0, 1.0, 2.5] -> [-1.4, -1.7, -2.4]
      if v <= 1.0:
        floor_a = -1.4 - 0.3 * v
      else:
        floor_a = -1.7 - 0.7 * ((v - 1.0) / 1.5)
      stop_target = max(stop_target, floor_a)
    elif v < 2.5:
      stop_target = max(stop_target, min(-1.4, max(-3.2, kinematic_need - 0.5)))

    # Progressive jerk limit across ALL speeds (eliminates the v >= 2.5 m/s slew bypass slam):
    # calm 1.5..2.0 m/s^3 for comfortable stops, opening to 3.5..4.5 m/s^3 only when kinematic
    # demand is genuinely urgent (< -2.6 m/s^2).
    if v < 1.2:
      slew = 1.5
    elif kinematic_need >= -2.2 and stop_target > -2.4:
      slew = 2.0
    elif kinematic_need >= -2.9:
      slew = 2.8
    else:
      slew = 4.5
    stop_target = max(stop_target, min(float(a_prev), 0.0) - slew * dt)
  return stop_target


def model_approach_target(target, previous_target, speed, acceleration, distance, delay, age, dt):
  if (age is None or not 0. <= age < MODEL_HANDOFF_S or not math.isfinite(previous_target) or
      not math.isfinite(dt) or dt <= 0. or
      distance_target(speed, acceleration, distance, delay + MODEL_HANDOFF_S - age) < MODEL_HANDOFF_RESERVE_BRAKING):
    return target
  # Ease into a model-only stop while enough distance remains even if braking is delayed.
  return max(target, min(0., previous_target) - MODEL_HANDOFF_JERK * dt)

def current_braking(sm, now_ns):
  try:
    device, plan, stop = (sm[name] for name in ('deviceState', 'longitudinalPlan', 'starpilotLongitudinalPlan'))
    drive = int(device.startedMonoTime)
    if not device.started or not 0 < drive < now_ns or not plan.shouldStop:
      return False
    for name in ('carState', 'deviceState', 'longitudinalPlan', 'starpilotLongitudinalPlan'):
      stamp, receipt = int(sm.logMonoTime[name]), int(sm.recv_time[name] * 1e9)
      maximum = 1_250_000_000 if name == 'deviceState' else MAX_AGE_NS
      if (not sm.seen[name] or not sm.valid[name] or not sm.alive[name] or
          not drive < stamp <= receipt <= now_ns or now_ns - stamp > maximum):
        return False
    return bool(stop.version == 1 and stop.forceStopBraking and stop.driveStartMonoTime == drive and
                drive < stop.forceStopEpisodeMonoTime <= stop.modelMonoTime <= stop.sourcePlanMonoTime <= now_ns and
                stop.sourcePlanMonoTime == sm.logMonoTime['longitudinalPlan'] and
                stop.sourcePlanMonoTime == sm.logMonoTime['starpilotLongitudinalPlan'] and
                stop.modelMonoTime == plan.modelMonoTime and now_ns - stop.modelMonoTime <= MAX_AGE_NS and
                sm['carState'].canValid and not sm['carState'].canTimeout and
                not sm['carState'].brakePressed and not sm['carState'].gasPressed)
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return False
