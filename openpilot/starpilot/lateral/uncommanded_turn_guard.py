"""Guard against uncommanded turns (e.g. following a turning lead) with no turn signal.

When end-to-end modelV2 sees a lead vehicle turn into a driveway or side street, it can
predict an uncommanded turnLeft/turnRight desire or bend its planned path off a straight
lane even though no turn signal or lane change is active. This guard caps ONLY the
uncommanded turn-direction curvature near the straight-through baseline while:
  - Immediately standing down whenever a blinker is on (plus a post-blinker unwind grace),
  - Immediately yielding if the driver steers manually in the turn direction,
  - Never interfering with real road curves where road/lane geometry already bends,
  - Returning desired_curvature bit-for-bit unchanged whenever curvature stays within the
    straight-through lane-keeping envelope.
"""
from __future__ import annotations

import math
from typing import Any

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL

MIN_SPEED_MPS = 4.5                  # ~10 mph; below this allow parking/driveway maneuvers
POST_BLINKER_GRACE_S = 3.5           # let an auto-cancelled blinkered turn finish unwinding
POST_MANUAL_TURN_GRACE_S = 3.0       # never fight intentional unsignaled manual turns
MANUAL_WHEEL_ANGLE_DEG = 40.0        # large manual wheel input triggers manual-turn grace
DRIVER_ASSIST_TORQUE_NM = 0.8        # torque in the guarded turn direction immediately yields

# Desire prediction indices (4 time horizons x 8 desires, matching signal_turn.py)
_DESIRE_TURN_LEFT = int(log.Desire.turnLeft)
_DESIRE_TURN_RIGHT = int(log.Desire.turnRight)
TURN_PRED_ARM_PROB = 0.45
TURN_PRED_HOLD_PROB = 0.25
TURN_PRED_OPPOSITE_MAX = 0.25
BASELINE_QUIET_PROB = 0.22

# Curvature baseline & straight-through envelope
BASELINE_TAU_S = 1.2
PRE_CURVE_ABORT_K = 0.0028           # already in a genuine sharp curve before p_turn rose
LANE_CURVE_CONFIRM_PROB = 0.55       # both lines confident & curving -> real curve, do not arm
LANE_CURVE_CONFIRM_K = 0.0020
VISIBLE_LANE_MIN_PROB = 0.45
MIN_LANE_WIDTH_M = 2.4
MAX_LANE_WIDTH_M = 5.2
GUARD_MARGIN_K = 0.0008              # +-0.8 /km headroom for normal lane centering
REF_CLAMP_K = 0.0015

# Turning-lead geometry corroboration (catches lead-pull even when desirePrediction stays < 0.45)
LEAD_MIN_PROB = 0.40
LEAD_MAX_DIST_M = 45.0
LEAD_EXIT_Y_M = 0.70
LEAD_OUTWARD_DELTA_M = 0.45
LEAD_SLOW_DELTA_MPS = 2.0
LEAD_MEMORY_S = 2.0
LEAD_PULL_STRAIGHT_LANE_MAX_K = 0.0015
LEAD_PULL_EXCESS_K = 0.0012
LEAD_PULL_DIV_Y_M = 0.35

# Timing & smoothing
LATCH_HOLD_S = 2.5
MAX_CONTINUOUS_HOLD_S = 6.0
ATTACK_TAU_S = 0.08
RELEASE_TAU_S = 0.35


def _interp_xy(xs: Any, ys: Any, xq: float) -> float | None:
  try:
    n = min(len(xs), len(ys))
    if n < 2:
      return None
    x0 = float(xs[0])
    if xq <= x0:
      v = float(ys[0])
      return v if math.isfinite(v) else None
    for i in range(1, n):
      x1 = float(xs[i])
      if xq <= x1:
        y0 = float(ys[i - 1])
        y1 = float(ys[i])
        if not (math.isfinite(x0) and math.isfinite(x1) and math.isfinite(y0) and math.isfinite(y1)):
          return None
        dx = x1 - x0
        if dx <= 1e-9:
          return y1
        return y0 + (y1 - y0) * ((xq - x0) / dx)
      x0 = x1
    v = float(ys[n - 1])
    return v if math.isfinite(v) else None
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return None


def _turn_probabilities(model_v2: Any) -> tuple[float, float]:
  """Return (max_turn_left_prob, max_turn_right_prob) from valid 32-float desirePrediction."""
  try:
    pred = model_v2.meta.desirePrediction
    if len(pred) != 32:
      return 0.0, 0.0
    p_left = 0.0
    p_right = 0.0
    for offset in (0, 8, 16, 24):
      s = 0.0
      for k in range(8):
        v = float(pred[offset + k])
        if not (math.isfinite(v) and 0.0 <= v <= 1.0):
          return 0.0, 0.0
        s += v
      if abs(s - 1.0) > 0.05:
        return 0.0, 0.0
      vl = float(pred[offset + _DESIRE_TURN_LEFT])
      vr = float(pred[offset + _DESIRE_TURN_RIGHT])
      if vl > p_left:
        p_left = vl
      if vr > p_right:
        p_right = vr
    return p_left, p_right
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return 0.0, 0.0


def _lane_geometry(model_v2: Any, v_ego: float) -> tuple[float, float, float | None, float | None]:
  """Return (p_left, p_right, lane_k, div_y) at speed-scaled lookahead, or Nones if unavailable."""
  try:
    lines = model_v2.laneLines
    probs = model_v2.laneLineProbs
    if len(lines) < 3 or len(probs) < 3:
      return 0.0, 0.0, None, None
    p_l = float(probs[1])
    p_r = float(probs[2])
    if not (math.isfinite(p_l) and math.isfinite(p_r)):
      return 0.0, 0.0, None, None
    look_d = max(10.0, min(25.0, v_ego * 1.0))
    l0 = _interp_xy(lines[1].x, lines[1].y, 0.0)
    r0 = _interp_xy(lines[2].x, lines[2].y, 0.0)
    l1 = _interp_xy(lines[1].x, lines[1].y, look_d)
    r1 = _interp_xy(lines[2].x, lines[2].y, look_d)
    if l0 is None or r0 is None or l1 is None or r1 is None:
      return p_l, p_r, None, None
    w0 = r0 - l0
    w1 = r1 - l1
    if not (MIN_LANE_WIDTH_M <= w0 <= MAX_LANE_WIDTH_M and MIN_LANE_WIDTH_M <= w1 <= MAX_LANE_WIDTH_M):
      return p_l, p_r, None, None
    lc0 = 0.5 * (l0 + r0)
    lc1 = 0.5 * (l1 + r1)
    lane_k = 2.0 * (lc1 - lc0) / (look_d * look_d)
    py1 = _interp_xy(model_v2.position.x, model_v2.position.y, look_d)
    div_y = (py1 - lc1) if py1 is not None else None
    return p_l, p_r, lane_k, div_y
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return 0.0, 0.0, None, None


def _lead_observation(model_v2: Any) -> tuple[float, float, float] | None:
  """Return (x_m, y_m_right_pos, v_mps) for primary modelV2.leadsV3[0] if confident and nearby."""
  try:
    leads = model_v2.leadsV3
    if len(leads) == 0:
      return None
    lv = leads[0]
    prob = float(lv.prob)
    if not (math.isfinite(prob) and prob >= LEAD_MIN_PROB):
      return None
    x = float(lv.x[0])
    y = float(lv.y[0])
    v = float(lv.v[0])
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(v)):
      return None
    if not (0.5 <= x <= LEAD_MAX_DIST_M):
      return None
    return x, y, v
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return None


class UncommandedTurnGuard:
  """Prevents unblinkered turning-lead pulls / hallucinated turns while preserving all real curves."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self._t = 0.0
    self._baseline_k = 0.0
    self._blinker_grace_until = -1e9
    self._manual_grace_until = -1e9
    self._guarded_dir = 0            # -1 = block left turn, +1 = block right turn, 0 = inactive
    self._frozen_ref_k = 0.0
    self._armed_at = -1e9
    self._hold_until = -1e9
    self._blend = 0.0
    self._lead_y_ema: float | None = None
    self._lead_y_base: float | None = None
    self._recent_lead_dir = 0
    self._recent_lead_until = -1e9
    self.last_clamped = False

  def _disarm(self) -> None:
    self._guarded_dir = 0
    self._armed_at = -1e9
    self._hold_until = -1e9

  def update(
    self,
    *,
    desired_curvature: float,
    v_ego: float,
    lat_active: bool,
    left_blinker: bool,
    right_blinker: bool,
    steering_pressed: bool,
    steering_torque: float,
    steering_angle_deg: float,
    lane_change_active: bool,
    model_v2: Any,
    model_valid: bool,
    dt: float = DT_CTRL,
  ) -> float:
    self.last_clamped = False
    if not (math.isfinite(desired_curvature) and math.isfinite(v_ego) and math.isfinite(dt) and dt > 0.0):
      return desired_curvature

    self._t += dt
    if not lat_active or not model_valid or model_v2 is None:
      self.reset()
      return desired_curvature

    signaling = bool(left_blinker or right_blinker)
    if signaling:
      self._blinker_grace_until = self._t + POST_BLINKER_GRACE_S
      self._disarm()
      self._blend = 0.0
      return desired_curvature

    if lane_change_active:
      self._blinker_grace_until = max(self._blinker_grace_until, self._t + 1.5)
      self._disarm()
      self._blend = 0.0
      return desired_curvature

    tq = float(steering_torque) if math.isfinite(steering_torque) else 0.0
    ang = float(steering_angle_deg) if math.isfinite(steering_angle_deg) else 0.0

    # Large manual wheel input always wins and opens a post-manual-turn unwind grace.
    if steering_pressed and abs(ang) >= MANUAL_WHEEL_ANGLE_DEG:
      self._manual_grace_until = self._t + POST_MANUAL_TURN_GRACE_S
      self._disarm()
      self._blend = 0.0
      return desired_curvature

    # If currently guarded and the driver actively steers INTO the guarded turn direction
    # (remember +torque = LEFT, -torque = RIGHT, while dir +1 = RIGHT, -1 = LEFT -> tq * dir < 0),
    # yield immediately so we never resist an intentional unsignaled turn.
    if self._guarded_dir != 0 and steering_pressed and (tq * self._guarded_dir < -DRIVER_ASSIST_TORQUE_NM):
      self._manual_grace_until = self._t + POST_MANUAL_TURN_GRACE_S
      self._disarm()
      self._blend = 0.0
      return desired_curvature

    in_grace = (self._t < self._blinker_grace_until) or (self._t < self._manual_grace_until)
    if v_ego < MIN_SPEED_MPS or in_grace:
      self._disarm()
      self._blend *= math.exp(-dt / RELEASE_TAU_S)
      if self._blend < 1e-3:
        self._blend = 0.0
      return desired_curvature

    # Track nearby lead lateral excursion (model frame: +y = right, -y = left)
    lead = _lead_observation(model_v2)
    if lead is not None:
      _, ly, lv = lead
      if self._lead_y_ema is None:
        self._lead_y_ema = ly
        self._lead_y_base = ly
      else:
        self._lead_y_ema += (dt / (0.25 + dt)) * (ly - self._lead_y_ema)
        self._lead_y_base += (dt / (2.5 + dt)) * (ly - self._lead_y_base)
      delta_y = self._lead_y_ema - self._lead_y_base
      for d in (-1, 1):
        outward = (self._lead_y_ema * d >= LEAD_EXIT_Y_M) and (
          (lv < v_ego - LEAD_SLOW_DELTA_MPS) or (delta_y * d >= LEAD_OUTWARD_DELTA_M)
        )
        if outward:
          self._recent_lead_dir = d
          self._recent_lead_until = self._t + LEAD_MEMORY_S
    else:
      self._lead_y_ema = None
      self._lead_y_base = None

    recent_lead_dir = self._recent_lead_dir if self._t <= self._recent_lead_until else 0

    p_left, p_right = _turn_probabilities(model_v2)
    p_l, p_r, lane_k, div_y = _lane_geometry(model_v2, v_ego)

    # Update quiet straight-through baseline curvature ONLY while no turn prediction is active.
    if self._guarded_dir == 0 and max(p_left, p_right) < BASELINE_QUIET_PROB:
      alpha_b = dt / (BASELINE_TAU_S + dt)
      self._baseline_k += alpha_b * (desired_curvature - self._baseline_k)

    # Evaluate arming conditions when not currently guarded
    if self._guarded_dir == 0:
      cand_dir = 0
      # Trigger A: Uncommanded turnLeft / turnRight desire prediction with no blinker
      if p_right >= TURN_PRED_ARM_PROB and p_left < TURN_PRED_OPPOSITE_MAX:
        cand_dir = 1
      elif p_left >= TURN_PRED_ARM_PROB and p_right < TURN_PRED_OPPOSITE_MAX:
        cand_dir = -1
      # Trigger B: Visible straight lane + exiting lead + model pulling off-lane toward lead
      elif (
        recent_lead_dir != 0
        and max(p_l, p_r) >= VISIBLE_LANE_MIN_PROB
        and lane_k is not None
        and div_y is not None
        and abs(lane_k) <= LEAD_PULL_STRAIGHT_LANE_MAX_K
        and (desired_curvature - lane_k) * recent_lead_dir >= LEAD_PULL_EXCESS_K
        and (div_y * recent_lead_dir) >= LEAD_PULL_DIV_Y_M
      ):
        cand_dir = recent_lead_dir

      if cand_dir != 0:
        # Never arm if we were already inside a sharp road curve or both lane lines confirm a curve.
        already_curving = (self._baseline_k * cand_dir) >= PRE_CURVE_ABORT_K
        lanes_confirm_curve = (
          min(p_l, p_r) >= LANE_CURVE_CONFIRM_PROB
          and lane_k is not None
          and (lane_k * cand_dir) >= LANE_CURVE_CONFIRM_K
        )
        # Also never arm if driver is already actively pressing into cand_dir
        driver_steering_in = steering_pressed and (tq * cand_dir < -DRIVER_ASSIST_TORQUE_NM)
        if not already_curving and not lanes_confirm_curve and not driver_steering_in:
          self._guarded_dir = cand_dir
          self._armed_at = self._t
          self._hold_until = self._t + LATCH_HOLD_S
          ref = max(-REF_CLAMP_K, min(REF_CLAMP_K, self._baseline_k))
          if max(p_l, p_r) >= VISIBLE_LANE_MIN_PROB and lane_k is not None and (lane_k * cand_dir) <= REF_CLAMP_K:
            ref = min(ref, lane_k) if cand_dir > 0 else max(ref, lane_k)
          self._frozen_ref_k = max(-REF_CLAMP_K, min(REF_CLAMP_K, ref))

    # Maintain or release active guard
    if self._guarded_dir != 0:
      d = self._guarded_dir
      p_dir = p_right if d > 0 else p_left
      ref = self._frozen_ref_k
      if max(p_l, p_r) >= VISIBLE_LANE_MIN_PROB and lane_k is not None and abs(lane_k) <= REF_CLAMP_K:
        # Gently follow genuine mild road curvature if visible lane lines re-appear straight ahead
        ref = min(ref, lane_k) if d > 0 else max(ref, lane_k)
      cap = (max(ref, 0.0) + GUARD_MARGIN_K) if d > 0 else (min(ref, 0.0) - GUARD_MARGIN_K)

      # Refresh hold while turn prediction or excessive pull persists, bounded by MAX_CONTINUOUS_HOLD_S
      still_pulling = (desired_curvature - cap) * d > 0.0004
      if (p_dir >= TURN_PRED_HOLD_PROB or still_pulling) and (self._t - self._armed_at) < MAX_CONTINUOUS_HOLD_S:
        self._hold_until = max(self._hold_until, min(self._armed_at + MAX_CONTINUOUS_HOLD_S, self._t + 0.6))

      if self._t > self._hold_until or (self._t - self._armed_at) >= MAX_CONTINUOUS_HOLD_S:
        self._disarm()
      else:
        # Clamp ONLY if desired_curvature actually exceeds the straight-through envelope in d
        clamped_target = min(desired_curvature, cap) if d > 0 else max(desired_curvature, cap)
        if clamped_target != desired_curvature:
          self._blend += (dt / (ATTACK_TAU_S + dt)) * (1.0 - self._blend)
          self.last_clamped = True
          return desired_curvature + self._blend * (clamped_target - desired_curvature)
        self._blend *= math.exp(-dt / RELEASE_TAU_S)
        return desired_curvature

    self._blend *= math.exp(-dt / RELEASE_TAU_S)
    if self._blend < 1e-3:
      self._blend = 0.0
    return desired_curvature
