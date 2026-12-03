"""AviatorPilot unified Ford controller selection (Stratosphere Controller)."""
from enum import IntEnum

from opendbc.car.ford.values import FORD_ANGLE_CARS
from openpilot.starpilot.saved_source import read_saved

KEY = "FordPrefLateralControl"
CONTROLLER_LABEL = "Stratosphere Controller"
CHOICES = (CONTROLLER_LABEL,)
# Every angle-steering Ford & Lincoln platform uses Stratosphere Controller
# (combining StarPilot angle control with AviatorPilot Next-Gen / EPS / Auto-Tune).
TUNED_CARS = FORD_ANGLE_CARS


class FordController(IntEnum):
  BLUEPILOT_CURVATURE = 0
  BLUEPILOT_ANGLE = 1
  STARPILOT = 2


def default_controller(cp):
  return FordController.STARPILOT


def read_controller(cp, params):
  raw, readable = read_saved(params, KEY, 16)
  if not readable:
    return None, raw, False
  # Seamlessly migrate all legacy valid saved values (0=default, 1=BluePilot Angle,
  # 2=BluePilot Curvature, 3=StarPilot/Stratosphere) onto Stratosphere Controller while
  # continuing to fail closed on corrupt/invalid bytes.
  selected = default_controller(cp) if raw in (None, b"0", b"1", b"2", b"3") else None
  return selected, raw, True


def encoded_choice(label):
  return {CONTROLLER_LABEL: b"3"}.get(label)
