import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY

MAX_LAT_ACCEL = 2.8
HEAVY_VEHICLE_LAT_ACCEL = 1.95
MASS_LAT_ACCEL_BP = (1650.0, 2150.0)
MASS_LAT_ACCEL_VALS = (MAX_LAT_ACCEL, HEAVY_VEHICLE_LAT_ACCEL)
MAX_ACCEL_OFFSET = 0.5
MAX_OFFSET_JERK = 0.5
LOOKAHEAD_TIME = 6.0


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

  def reset(self):
    self.accel_offset = 0.0

  def update(self, model, roll):
    target = 0.0
    for t, v, yaw_rate in zip(model.position.t, model.velocity.x, model.orientationRate.z, strict=False):
      # lat_accel = v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * (roll + predicted_roll)
      lat_accel = v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * roll
      if t < LOOKAHEAD_TIME and abs(lat_accel) >= self.max_lat_accel:
        target = -MAX_ACCEL_OFFSET
        break
    max_step = MAX_OFFSET_JERK * self.dt
    self.accel_offset = float(np.clip(target, self.accel_offset - max_step, self.accel_offset + max_step))
    return self.accel_offset
