import math
from openpilot.starpilot.ui.raylib import rl
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH, confidence_colors
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.lib.application import gui_app
from openpilot.common.filter_simple import FirstOrderFilter


def draw_circle_gradient(center_x: float, center_y: float, radius: int,
                         top: rl.Color, bottom: rl.Color) -> None:
  # Draw a square with the gradient
  rl.draw_rectangle_gradient_v(int(center_x - radius), int(center_y - radius),
                               radius * 2, radius * 2,
                               top, bottom)

  # Paint over square with a ring
  outer_radius = math.ceil(radius * math.sqrt(2)) + 1
  rl.draw_ring(rl.Vector2(int(center_x), int(center_y)), radius, outer_radius,
               0.0, 360.0,
               20, rl.BLACK)


class ConfidenceBall(Widget):
  def __init__(self, demo: bool = False):
    super().__init__()
    self._demo = demo
    self._confidence_filter = FirstOrderFilter(-0.5, 0.5, 1 / gui_app.target_fps)
    self._alpha_filter = FirstOrderFilter(1.0, 0.05, 1 / gui_app.target_fps)
    self._hidden = False
    self._render_lateral_active = False

  def set_hidden(self, hidden: bool) -> None:
    self._hidden = hidden

  def update_filter(self, value: float):
    self._confidence_filter.update(value)

  def reset(self) -> None:
    self._confidence_filter.x = -0.5

  def render_with_lateral(self, rect: rl.Rectangle, lateral_active: bool) -> bool | int | None:
    self._render_lateral_active = lateral_active
    try:
      return self.render(rect)
    finally:
      self._render_lateral_active = False

  def _update_state(self):
    if self._demo:
      return

    # animate status dot in from bottom
    if ui_state.status == UIStatus.DISENGAGED and not self._render_lateral_active:
      self._confidence_filter.update(-0.5)
    else:
      self._confidence_filter.update((1 - max(ui_state.sm['modelV2'].meta.disengagePredictions.brakeDisengageProbs or [1])) *
                                                        (1 - max(ui_state.sm['modelV2'].meta.disengagePredictions.steerOverrideProbs or [1])))

  def _render(self, _):
    alpha_filter = getattr(self, "_alpha_filter", None)
    hidden = getattr(self, "_hidden", False)
    alpha = alpha_filter.update(0.0 if hidden else 1.0) if alpha_filter is not None else (0.0 if hidden else 1.0)
    if alpha < 1e-2:
      return

    content_rect = rl.Rectangle(
      self.rect.x + self.rect.width - SIDE_PANEL_WIDTH,
      self.rect.y,
      SIDE_PANEL_WIDTH,
      self.rect.height,
    )

    status_dot_radius = 24
    dot_height = (1 - self._confidence_filter.x) * (content_rect.height - 2 * status_dot_radius) + status_dot_radius
    dot_height = self._rect.y + dot_height

    engaged = ui_state.status == UIStatus.ENGAGED or self._demo or (
      ui_state.status == UIStatus.DISENGAGED and self._render_lateral_active)
    top_dot_color, bottom_dot_color = confidence_colors(
      self._confidence_filter.x, engaged=engaged, overriding=not engaged and ui_state.status == UIStatus.OVERRIDE)
    if alpha < 1.0:
      top_dot_color = rl.Color(top_dot_color.r, top_dot_color.g, top_dot_color.b, round(top_dot_color.a * alpha))
      bottom_dot_color = rl.Color(bottom_dot_color.r, bottom_dot_color.g, bottom_dot_color.b, round(bottom_dot_color.a * alpha))

    draw_circle_gradient(content_rect.x + content_rect.width - status_dot_radius,
                         dot_height, status_dot_radius,
                         top_dot_color, bottom_dot_color)
