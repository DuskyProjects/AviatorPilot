"""Unit tests for UncommandedTurnGuard (preventing no-blinker turning-lead pulls)."""
from __future__ import annotations

from types import SimpleNamespace
import unittest

from openpilot.starpilot.lateral.uncommanded_turn_guard import (
  GUARD_MARGIN_K,
  UncommandedTurnGuard,
)


def _desire_pred(*, turn_left: float = 0.0, turn_right: float = 0.0) -> list[float]:
  none_p = max(0.0, 1.0 - turn_left - turn_right)
  step = [none_p, turn_left, turn_right, 0.0, 0.0, 0.0, 0.0, 0.0]
  return step * 4


def _make_model(
  *,
  p_tl: float = 0.0,
  p_tr: float = 0.0,
  lane_k: float = 0.0,
  path_k: float = 0.0,
  p_l: float = 0.85,
  p_r: float = 0.85,
  lead: tuple[float, float, float, float] | None = None,  # (x, y, v, prob)
  div_y: float = 0.0,
):
  xs = [float(i) for i in range(0, 40, 2)]
  l_y = [0.5 * lane_k * x * x - 1.7 for x in xs]
  r_y = [0.5 * lane_k * x * x + 1.7 for x in xs]
  # Add linear div_y ramp at 15 m if requested
  p_y = [0.5 * path_k * x * x + div_y * min(1.0, x / 15.0) for x in xs]
  leads = []
  if lead is not None:
    lx, ly, lv, lp = lead
    leads.append(SimpleNamespace(x=[lx], y=[ly], v=[lv], prob=lp))
  return SimpleNamespace(
    meta=SimpleNamespace(desirePrediction=_desire_pred(turn_left=p_tl, turn_right=p_tr)),
    laneLines=[
      SimpleNamespace(x=xs, y=[y - 3.4 for y in l_y]),
      SimpleNamespace(x=xs, y=l_y),
      SimpleNamespace(x=xs, y=r_y),
      SimpleNamespace(x=xs, y=[y + 3.4 for y in r_y]),
    ],
    laneLineProbs=[0.0, p_l, p_r, 0.0],
    position=SimpleNamespace(x=xs, y=p_y),
    leadsV3=leads,
  )


class TestUncommandedTurnGuard(unittest.TestCase):
  def test_blocks_uncommanded_right_turn_following_turning_lead_seg10_and_seg8(self):
    guard = UncommandedTurnGuard()
    # 1.5 s straight approach behind lead (p_tr low)
    m_straight = _make_model(p_tr=0.05, lane_k=-0.0001, lead=(16.0, 0.1, 6.5, 1.0))
    for _ in range(150):
      out = guard.update(
        desired_curvature=-0.0002, v_ego=8.0, lat_active=True,
        left_blinker=False, right_blinker=False, steering_pressed=False,
        steering_torque=0.1, steering_angle_deg=0.0, lane_change_active=False,
        model_v2=m_straight, model_valid=True,
      )
      self.assertEqual(out, -0.0002)

    # Lead turns right; desirePrediction[turnRight] spikes to 0.79 -> 0.90; lane lines drop at opening;
    # modelV2 tries to yank +16.5 /km right (exact seg 10 @ t=47.6..48.6s fingerprint!)
    m_turn = _make_model(p_tr=0.80, lane_k=-0.0005, p_l=0.12, p_r=0.02, lead=(17.2, 1.82, 5.8, 1.0))
    out = 0.0
    for _ in range(80):  # 0.8 s
      out = guard.update(
        desired_curvature=0.0165, v_ego=7.0, lat_active=True,
        left_blinker=False, right_blinker=False, steering_pressed=False,
        steering_torque=0.5, steering_angle_deg=-5.0, lane_change_active=False,
        model_v2=m_turn, model_valid=True,
      )
    self.assertTrue(guard.last_clamped)
    self.assertLessEqual(out, GUARD_MARGIN_K + 0.00015)

    # Even if desirePrediction flickers down briefly (seg 8 @ 53.8s / seg 10 @ 47.8s) while mK stays huge,
    # latch holds and keeps clamping!
    m_flicker = _make_model(p_tr=0.06, lane_k=-0.0006, p_l=0.40, p_r=0.05, lead=None)
    for _ in range(80):
      out = guard.update(
        desired_curvature=0.0120, v_ego=7.0, lat_active=True,
        left_blinker=False, right_blinker=False, steering_pressed=True,
        steering_torque=2.1,  # driver fighting LEFT (+tq opposes RIGHT pull!) -> guard keeps helping!
        steering_angle_deg=-10.0, lane_change_active=False,
        model_v2=m_flicker, model_valid=True,
      )
    self.assertTrue(guard.last_clamped)
    self.assertLessEqual(out, GUARD_MARGIN_K + 0.00015)

  def test_blocks_visible_lane_lead_pull_even_without_high_desire_prediction(self):
    guard = UncommandedTurnGuard()
    # Lead starts centered, then exits left while slowing (trigger B, p_tl stays 0.15 < 0.45)
    for step in range(100):
      m = _make_model(p_tl=0.05, lane_k=0.0, lead=(18.0, -0.05, 10.0, 1.0))
      guard.update(
        desired_curvature=0.0, v_ego=10.0, lat_active=True,
        left_blinker=False, right_blinker=False, steering_pressed=False,
        steering_torque=0.0, steering_angle_deg=0.0, lane_change_active=False,
        model_v2=m, model_valid=True,
      )
    out = 0.0
    for step in range(80):
      m = _make_model(p_tl=0.15, lane_k=0.0001, p_l=0.80, p_r=0.80, div_y=-0.60, lead=(16.0, -1.25, 6.0, 1.0))
      out = guard.update(
        desired_curvature=-0.0040, v_ego=10.0, lat_active=True,
        left_blinker=False, right_blinker=False, steering_pressed=False,
        steering_torque=0.0, steering_angle_deg=2.0, lane_change_active=False,
        model_v2=m, model_valid=True,
      )
    self.assertTrue(guard.last_clamped)
    self.assertGreaterEqual(out, -(GUARD_MARGIN_K + 0.00015))

  def test_blinker_and_post_blinker_unwind_never_clamped(self):
    guard = UncommandedTurnGuard()
    m_turn = _make_model(p_tr=0.85, lane_k=0.002, p_l=0.1, p_r=0.0)
    # Right blinker ON -> zero clamping
    for _ in range(100):
      out = guard.update(
        desired_curvature=0.030, v_ego=7.5, lat_active=True,
        left_blinker=False, right_blinker=True, steering_pressed=False,
        steering_torque=0.0, steering_angle_deg=-80.0, lane_change_active=False,
        model_v2=m_turn, model_valid=True,
      )
      self.assertEqual(out, 0.030)
    # Blinker auto-cancels mid-exit -> 3.5 s post-blinker grace allows smooth unwind!
    for _ in range(250):
      out = guard.update(
        desired_curvature=0.020, v_ego=8.0, lat_active=True,
        left_blinker=False, right_blinker=False, steering_pressed=False,
        steering_torque=0.0, steering_angle_deg=-50.0, lane_change_active=False,
        model_v2=m_turn, model_valid=True,
      )
      self.assertEqual(out, 0.020)

  def test_intentional_unsignaled_driver_turn_yields_immediately(self):
    guard = UncommandedTurnGuard()
    m_turn_l = _make_model(p_tl=0.69, lane_k=0.0002, p_l=0.10, p_r=0.10, lead=(20.0, -2.0, 5.5, 1.0))
    # First 0.5 s hands-free -> guard blocks premature pull left
    for _ in range(50):
      out = guard.update(
        desired_curvature=-0.0040, v_ego=8.5, lat_active=True,
        left_blinker=False, right_blinker=False, steering_pressed=False,
        steering_torque=0.0, steering_angle_deg=0.0, lane_change_active=False,
        model_v2=m_turn_l, model_valid=True,
      )
    self.assertTrue(guard.last_clamped)
    self.assertGreater(out, -0.0012)
    # Driver steers LEFT (+1.9 Nm = LEFT, dir=-1 -> tq*dir = -1.9 < -0.8) -> IMMEDIATELY yields!
    out2 = guard.update(
      desired_curvature=-0.0090, v_ego=8.5, lat_active=True,
      left_blinker=False, right_blinker=False, steering_pressed=True,
      steering_torque=1.9, steering_angle_deg=14.0, lane_change_active=False,
      model_v2=m_turn_l, model_valid=True,
    )
    self.assertFalse(guard.last_clamped)
    self.assertEqual(out2, -0.0090)

  def test_genuine_sharp_road_curves_pass_bit_for_bit_unchanged(self):
    guard = UncommandedTurnGuard()
    # 1. Normal sharp curve (-7 /km, desirePrediction stays none)
    m_curve = _make_model(p_tl=0.01, p_tr=0.01, lane_k=-0.0070, p_l=0.90, p_r=0.85)
    for _ in range(200):
      out = guard.update(
        desired_curvature=-0.0070, v_ego=13.0, lat_active=True,
        left_blinker=False, right_blinker=False, steering_pressed=False,
        steering_torque=0.0, steering_angle_deg=24.0, lane_change_active=False,
        model_v2=m_curve, model_valid=True,
      )
      self.assertEqual(out, -0.0070)
    # 2. Even if desirePrediction flickers mid-curve while both lane lines clearly curve -> untouched!
    m_curve_flicker = _make_model(p_tl=0.60, p_tr=0.0, lane_k=-0.0050, p_l=0.80, p_r=0.80)
    out2 = guard.update(
      desired_curvature=-0.0050, v_ego=13.0, lat_active=True,
      left_blinker=False, right_blinker=False, steering_pressed=False,
      steering_torque=0.0, steering_angle_deg=18.0, lane_change_active=False,
      model_v2=m_curve_flicker, model_valid=True,
    )
    self.assertEqual(out2, -0.0050)
    # 3. Harmless straight-road p_tr flicker while mK is straight (+0.15 /km) -> untouched!
    guard.reset()
    m_harmless = _make_model(p_tr=0.55, lane_k=0.0, p_l=0.20, p_r=0.05)
    out3 = guard.update(
      desired_curvature=0.00015, v_ego=10.0, lat_active=True,
      left_blinker=False, right_blinker=False, steering_pressed=False,
      steering_torque=0.0, steering_angle_deg=0.0, lane_change_active=False,
      model_v2=m_harmless, model_valid=True,
    )
    self.assertEqual(out3, 0.00015)


if __name__ == "__main__":
  unittest.main()
