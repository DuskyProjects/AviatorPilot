#!/usr/bin/env python3
"""AviatorPilot Next-Gen Lateral Control — Closed-Loop Simulator & Drive 3 Calibration Harness.

Usage:
  # 1. Run local closed-loop simulation & robustness benchmark (Baseline vs Next-Gen):
  python tools/aviator/calibrate_nextgen.py --sim

  # 2. Run Drive 3 real-log FOPDT System-ID + counterfactual replay + gain calibration on comma:
  PYTHONPATH=/data/openpilot /usr/local/venv/bin/python tools/aviator/calibrate_nextgen.py \
      --route /data/media/0/realdata --route-id 00000007--xxxxxxxxxx
"""
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass, replace
import glob
import io
import json
import math
from pathlib import Path
import statistics
import sys
from typing import Any

# Ensure repo root is importable when invoked directly as a script.
_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
  sys.path.insert(0, str(_REPO_ROOT))
_OPENDBC_ROOT = _REPO_ROOT / "opendbc_repo"
if _OPENDBC_ROOT.is_dir() and str(_OPENDBC_ROOT) not in sys.path:
  sys.path.insert(0, str(_OPENDBC_ROOT))

from opendbc.bluepilot_lateral.host_types import MODEL_T_IDXS  # noqa: E402
from openpilot.starpilot.car.ford.aviator_nextgen_control import (  # noqa: E402
  AviatorNextGenLateral,
  AviatorPlantConfig,
  DEFAULT_AVIATOR_PLANT_CONFIG,
  _clip,
  _interp_1d,
)
try:
  from openpilot.starpilot.car.ford.starpilot_controller import (  # noqa: E402
    AviatorCurvatureMicroTrim,
    AviatorLeadConditioner,
  )
except ModuleNotFoundError:
  # Pure-stdlib mirror of stable's AviatorLeadConditioner + AviatorCurvatureMicroTrim so --sim runs without numpy.
  class AviatorLeadConditioner:  # type: ignore[no-redef]
    TAU_LEAD, TAU_POLE, MAX_LEAD, MIN_SPEED = 0.11, 0.03, 0.0005, 8.0
    def __init__(self, dt=0.05):
      self.dt = dt
      self.curvature = None
      self._filt = None
    def reset(self):
      self.curvature = self._filt = None
    def update(self, target, speed, bypass=False):
      if self._filt is None or bypass or speed < self.MIN_SPEED:
        self._filt = self.curvature = float(target)
        return self.curvature
      alpha = self.dt / (self.TAU_POLE + self.dt)
      prev = self._filt
      filt = prev + alpha * (float(target) - prev)
      self._filt = filt
      lead = _clip((self.TAU_LEAD - self.TAU_POLE) * ((filt - prev) / max(self.dt, 1e-4)), -self.MAX_LEAD, self.MAX_LEAD)
      self.curvature = filt + lead
      return self.curvature

  class AviatorCurvatureMicroTrim:  # type: ignore[no-redef]
    MIN_CURV, MIN_SPEED, K_TRIM, TAU_HOLD, TAU_LEAK = 0.0008, 11.0, 0.25, 3.0, 0.6
    MAX_ABS_TRIM, MAX_REL_TRIM, DEFAULT_DELAY, MIN_DELAY, MAX_DELAY = 0.00035, 0.08, 0.44, 0.20, 0.55
    def __init__(self, dt=0.05):
      self.dt = max(float(dt), 1e-3)
      self._buf_len = int(round(0.70 / self.dt)) + 2
      self._ring = [0.0] * self._buf_len
      self._head = self._count = 0
      self.trim = 0.0
    def reset(self):
      self._head = self._count = 0
      self.trim = 0.0
    def update(self, kappa_cmd, measured, v_ego, delay_s, *, clean):
      self._ring[self._head] = float(kappa_cmd)
      self._head = (self._head + 1) % self._buf_len
      self._count = min(self._count + 1, self._buf_len)
      if not clean or v_ego < self.MIN_SPEED or abs(kappa_cmd) < self.MIN_CURV:
        self.trim *= math.exp(-self.dt / self.TAU_LEAK)
        return self.trim
      d = delay_s if (math.isfinite(delay_s) and self.MIN_DELAY <= delay_s <= self.MAX_DELAY) else self.DEFAULT_DELAY
      lag = int(round(d / self.dt))
      if self._count <= lag:
        return self.trim
      cmd_d = self._ring[(self._head - 1 - lag) % self._buf_len]
      if cmd_d * kappa_cmd <= 0.0:
        self.trim *= math.exp(-self.dt / self.TAU_LEAK)
        return self.trim
      self.trim += (self.K_TRIM * (cmd_d - float(measured)) - self.trim / self.TAU_HOLD) * self.dt
      bound = min(self.MAX_ABS_TRIM, self.MAX_REL_TRIM * abs(kappa_cmd))
      self.trim = _clip(self.trim, -bound, bound)
      return self.trim

# Exact mirrors of bluepilot_lateral/safety/ford.h 100 Hz Lincoln Aviator limits
PANDA_PATH_ANGLE_CAN_SCALE = 2000.0
PANDA_PATH_ANGLE_ROC_X = (10.0, 15.0, 25.0)
PANDA_PATH_ANGLE_ROC_Y_100HZ = (0.01122, 0.00867, 0.001836)
SOFT_PATH_ANGLE_ROC_X = (9.0, 10.0, 15.0, 25.0)
SOFT_PATH_ANGLE_ROC_Y_100HZ = (0.0110, 0.0110, 0.0085, 0.0018)
PANDA_C3_CAN_SCALE = 4000000.0
PANDA_C3_MAX_CAN = 1600
PANDA_C3_ROC_100HZ = 40


class PandaSafetyMirror:
  """Bit-exact Python mirror of ford.h 100 Hz (CD6) or 20 Hz (CAN-FD) path_angle + c3 checks."""

  def __init__(self, *, dt: float = 0.01, allow_c3: bool = True) -> None:
    self.dt = float(dt)
    self.cadence_scale = self.dt / 0.01
    self.allow_c3 = bool(allow_c3)
    self.path_angle_last_can = 0
    self.c3_last_can = 0
    self.violations = 0
    self.violation_reasons: list[str] = []

  def check(self, path_angle: float, c3_rate: float, v_ego: float, enabled: bool) -> bool:
    pa_can = int(round(path_angle * PANDA_PATH_ANGLE_CAN_SCALE))
    c3_can = int(round(c3_rate * PANDA_C3_CAN_SCALE))
    bad = False
    if enabled:
      if not (-1000 <= pa_can <= 1047):
        bad = True
        self.violation_reasons.append(f"path_angle_range({pa_can})")
      speed_chk = max(0.0, v_ego - 1.0)
      roc_y = tuple(y * self.cadence_scale for y in PANDA_PATH_ANGLE_ROC_Y_100HZ)
      max_pa_delta = int(_interp_1d(speed_chk, PANDA_PATH_ANGLE_ROC_X, roc_y) * PANDA_PATH_ANGLE_CAN_SCALE) + 1
      if abs(pa_can - self.path_angle_last_can) > max_pa_delta:
        bad = True
        self.violation_reasons.append(f"path_angle_roc({pa_can - self.path_angle_last_can} > {max_pa_delta})")
      if not self.allow_c3:
        if c3_can != 0:
          bad = True
          self.violation_reasons.append(f"c3_disallowed({c3_can})")
      else:
        if abs(c3_can) > PANDA_C3_MAX_CAN:
          bad = True
          self.violation_reasons.append(f"c3_range({c3_can})")
        if abs(c3_can - self.c3_last_can) > PANDA_C3_ROC_100HZ:
          bad = True
          self.violation_reasons.append(f"c3_roc({c3_can - self.c3_last_can} > {PANDA_C3_ROC_100HZ})")
    else:
      if pa_can != 0:
        bad = True
        self.violation_reasons.append(f"inactive_pa({pa_can})")
      if c3_can != 0:
        bad = True
        self.violation_reasons.append(f"inactive_c3({c3_can})")
    self.path_angle_last_can = pa_can
    self.c3_last_can = c3_can
    if bad:
      self.violations += 1
    return not bad


class AviatorFOPDTPlantSim:
  """Realistic 100 Hz CD6 Nexteer EPS plant with dead-time, lag, gain roll-off, and optional c3 FF."""

  def __init__(
    self,
    *,
    dt: float = 0.01,
    dead_time_s: float = 0.35,
    tau_s: float = 0.09,
    dc_gain: float = 0.85,
    c3_hw_gain: float = 0.0,
    crown_bias: float = 0.0,
  ) -> None:
    self.dt = dt
    self.dead_time_s = dead_time_s
    self.tau_s = tau_s
    self.dc_gain = dc_gain
    self.c3_hw_gain = c3_hw_gain
    self.crown_bias = crown_bias
    delay_steps = max(1, int(round(dead_time_s / dt)))
    self._pipe: deque[float] = deque([0.0] * delay_steps, maxlen=delay_steps)
    self.kappa = 0.0

  def step(self, u_kappa_cmd: float, c3_rate: float = 0.0, v_ego: float = 18.0) -> float:
    # c3 acts as an internal PSCM derivative/preview assist inside the rack (when supported)
    c3_assist = self.c3_hw_gain * c3_rate * v_ego * 0.20
    delayed = self._pipe[0]
    self._pipe.append(u_kappa_cmd)
    a = math.exp(-self.dt / max(self.tau_s, 1e-3))
    target = self.dc_gain * (delayed + c3_assist) + self.crown_bias
    self.kappa = a * self.kappa + (1.0 - a) * target
    return self.kappa


@dataclass
class SimResult:
  name: str
  mode: str
  tracking_pct: float
  rmse_mrad: float
  entry_lag_ms: float
  overshoot_pct: float
  panda_violations: int
  extra: str = ""


def _model_yaw_rates_for_profile(kappa_fn, t_now: float, v_ego: float) -> tuple[list[float], list[float]]:
  yaw_rates = [kappa_fn(t_now + dt_i) * v_ego for dt_i in MODEL_T_IDXS]
  path_x = [v_ego * dt_i for dt_i in MODEL_T_IDXS]
  return yaw_rates, path_x


def run_curve_scenario(
  name: str,
  kappa_fn,
  *,
  duration_s: float,
  v_ego: float,
  plant_L: float,
  plant_tau: float,
  plant_gain: float,
  crown_bias: float = 0.0,
  c3_hw_gain: float = 0.0,
  press_window: tuple[float, float] | None = None,
  nextgen: bool,
  config: AviatorPlantConfig = DEFAULT_AVIATOR_PLANT_CONFIG,
  dt: float = 0.01,
) -> SimResult:
  n = int(round(duration_s / dt))
  cadence_scale = dt / 0.01
  plant = AviatorFOPDTPlantSim(
    dt=dt, dead_time_s=plant_L, tau_s=plant_tau, dc_gain=plant_gain,
    c3_hw_gain=c3_hw_gain, crown_bias=crown_bias,
  )
  safety = PandaSafetyMirror(dt=dt, allow_c3=config.enable_c3_clothoid_ff)
  ng = AviatorNextGenLateral(dt=dt, config=config)
  lead = AviatorLeadConditioner(dt=dt)
  trim_old = AviatorCurvatureMicroTrim(dt=dt)
  soft_roc_y = tuple(y * cadence_scale for y in SOFT_PATH_ANGLE_ROC_Y_100HZ)

  # 3-point nominal gain (matching starpilot_controller.py)
  pa_last = 0.0
  curv_factor_nom = 1.0  # plant_gain directly models residual gain mismatch after gain table
  sum_cmd_meas = 0.0
  sum_cmd_sq = 0.0
  sum_err_sq = 0.0
  eval_n = 0
  peak_ref = 0.0
  peak_meas = 0.0
  t_ref_half = None
  t_meas_half = None
  meas = 0.0

  for step in range(n):
    t = step * dt
    ref = kappa_fn(t)
    yaw_rates, path_x = _model_yaw_rates_for_profile(kappa_fn, t, v_ego)
    pressed = bool(press_window and press_window[0] <= t <= press_window[1])

    c3 = 0.0
    if nextgen:
      k_cond = ng.condition_command(ref, v_ego, yaw_rates, plant_L + plant_tau, bypass=pressed, lane_centering_enabled=True)
      if pressed:
        ng.reset_on_driver_press(measured=meas)
      k_clip = _clip(k_cond, meas - 0.003, meas + 0.003) if v_ego > 9.0 else k_cond
      cl_trim = ng.compute_smith_trim(k_clip, meas, v_ego, plant_L + plant_tau, clean=(not pressed))
      c3 = ng.compute_c3_rate(v_ego, yaw_rates, path_x, bypass=pressed)
      pa_des = (k_clip + cl_trim) * v_ego * curv_factor_nom
    else:
      k_cond = lead.update(ref, v_ego, bypass=pressed)
      k_clip = _clip(k_cond, meas - 0.003, meas + 0.003) if v_ego > 9.0 else k_cond
      if pressed:
        lead.reset()
        trim_old.reset()
      cl_trim = trim_old.update(k_clip, meas, v_ego, plant_L + plant_tau, clean=(not pressed))
      pa_des = (k_clip + cl_trim) * v_ego * curv_factor_nom

    pa_des = _clip(pa_des, -0.5235, 0.5)
    soft_roc = _interp_1d(v_ego, SOFT_PATH_ANGLE_ROC_X, soft_roc_y)
    pa = _clip(pa_des, pa_last - soft_roc, pa_last + soft_roc)
    pa_last = pa

    # Quantize to 0x3D3 CAN resolution & verify Panda safety
    pa_q = round(pa * PANDA_PATH_ANGLE_CAN_SCALE) / PANDA_PATH_ANGLE_CAN_SCALE
    c3_q = round(c3 * PANDA_C3_CAN_SCALE) / PANDA_C3_CAN_SCALE
    safety.check(pa_q, c3_q, v_ego, enabled=True)

    realized_k = pa_q / max(v_ego * curv_factor_nom, 0.1)
    if nextgen:
      ng.record_applied(realized_k)

    meas = plant.step(realized_k, c3_rate=c3_q, v_ego=v_ego)

    if not pressed and abs(ref) >= 0.0005:
      eval_n += 1
      sum_cmd_meas += ref * meas
      sum_cmd_sq += ref * ref
      sum_err_sq += (meas - ref) ** 2
    if abs(ref) > peak_ref:
      peak_ref = abs(ref)
    if abs(meas) > peak_meas:
      peak_meas = abs(meas)
    if t_ref_half is None and abs(ref) >= 0.0015:
      t_ref_half = t
    if t_ref_half is not None and t_meas_half is None and abs(meas) >= 0.0015:
      t_meas_half = t

  ratio = (sum_cmd_meas / sum_cmd_sq * 100.0) if (eval_n > 0 and sum_cmd_sq > 1e-12) else 100.0
  rmse = math.sqrt(sum_err_sq / max(eval_n, 1)) * 1000.0
  lag_ms = ((t_meas_half - t_ref_half) * 1000.0) if (t_ref_half is not None and t_meas_half is not None) else 0.0
  overshoot = max(0.0, (peak_meas - peak_ref) / max(peak_ref, 1e-6) * 100.0) if peak_ref > 1e-4 else 0.0
  return SimResult(
    name=name,
    mode="nextgen" if nextgen else "baseline",
    tracking_pct=round(ratio, 1),
    rmse_mrad=round(rmse, 3),
    entry_lag_ms=round(lag_ms, 0),
    overshoot_pct=round(overshoot, 1),
    panda_violations=safety.violations,
    extra=";".join(safety.violation_reasons[:2]),
  )


def run_pingpong_scenario(
  *,
  nextgen: bool,
  config: AviatorPlantConfig = DEFAULT_AVIATOR_PLANT_CONFIG,
  dt: float = 0.01,
) -> dict[str, float]:
  """Simulate Drive 2 Seg #4 closed-loop 45 mph straightaway with aggressive LaneCentering."""
  v_ego = 20.0  # 45 mph
  cadence_scale = dt / 0.01
  soft_roc_y = tuple(y * cadence_scale for y in SOFT_PATH_ANGLE_ROC_Y_100HZ)
  plant = AviatorFOPDTPlantSim(dt=dt, dead_time_s=0.35, tau_s=0.09, dc_gain=1.0, crown_bias=0.00004)
  ng = AviatorNextGenLateral(dt=dt, config=config)
  lead = AviatorLeadConditioner(dt=dt)
  safety = PandaSafetyMirror(dt=dt, allow_c3=config.enable_c3_clothoid_ff)

  # Lateral kinematics: dy/dt = v * psi, dpsi/dt = v * kappa
  y_m = 0.18   # 18 cm initial lane offset disturbance (matches Drive 2 Seg #4 amplitude)
  psi = 0.0
  meas = 0.0
  pa_last = 0.0
  zeros = [0.0] * len(MODEL_T_IDXS)
  path_x = [v_ego * t for t in MODEL_T_IDXS]

  offsets_cm: list[float] = []
  late_offsets_cm: list[float] = []

  for step in range(int(round(40.0 / dt))):  # 40 s
    t = step * dt
    # Marginally damped 0.20 Hz LaneCentering loop calibrated to Drive 2 Seg #4 (+-20 cm wave)
    k_lc = _clip(-0.0030 * y_m - 0.0175 * psi, -0.0012, 0.0012)
    if nextgen:
      k_cond = ng.condition_command(k_lc, v_ego, zeros, 0.44, bypass=False, lane_centering_enabled=True)
      k_trim = ng.compute_smith_trim(k_cond, meas, v_ego, 0.44, clean=True)
      c3 = ng.compute_c3_rate(v_ego, zeros, path_x, bypass=False)
      pa_des = (k_cond + k_trim) * v_ego
    else:
      k_cond = lead.update(k_lc, v_ego, bypass=False)
      c3 = 0.0
      pa_des = k_cond * v_ego

    soft_roc = _interp_1d(v_ego, SOFT_PATH_ANGLE_ROC_X, soft_roc_y)
    pa = _clip(pa_des, pa_last - soft_roc, pa_last + soft_roc)
    pa_last = pa
    safety.check(pa, c3, v_ego, enabled=True)

    realized_k = pa / v_ego
    if nextgen:
      ng.record_applied(realized_k)

    meas = plant.step(realized_k, c3_rate=c3, v_ego=v_ego)
    psi += v_ego * meas * dt
    y_m += v_ego * psi * dt
    cm = y_m * 100.0
    offsets_cm.append(cm)
    if t >= 15.0:
      late_offsets_cm.append(cm)

  rms_all = math.sqrt(sum(x * x for x in offsets_cm) / len(offsets_cm))
  rms_late = math.sqrt(sum(x * x for x in late_offsets_cm) / len(late_offsets_cm))
  peak_late = max(abs(x) for x in late_offsets_cm)
  return {
    "rms_all_cm": round(rms_all, 2),
    "rms_late_cm": round(rms_late, 2),
    "peak_late_cm": round(peak_late, 2),
    "panda_violations": safety.violations,
    "final_hunt_intensity": round(ng.last_hunt_intensity, 2) if nextgen else 0.0,
  }


def run_simulation_suite(
  config: AviatorPlantConfig = DEFAULT_AVIATOR_PLANT_CONFIG,
  *,
  dt: float = 0.01,
) -> dict[str, Any]:
  """Run all 6 scenarios + 9-corner robustness torture matrix comparing Baseline vs Next-Gen."""
  def city_turn(t: float) -> float:
    if t < 2.0:
      return 0.0
    if t < 3.2:
      return 0.0040 * ((t - 2.0) / 1.2)
    if t < 9.0:
      return 0.0040
    if t < 10.2:
      return 0.0040 * (1.0 - (t - 9.0) / 1.2)
    return 0.0

  def hwy_sweeper(t: float) -> float:
    if t < 2.0:
      return 0.0
    if t < 3.5:
      return 0.0022 * ((t - 2.0) / 1.5)
    if t < 10.0:
      return 0.0022
    if t < 11.5:
      return 0.0022 * (1.0 - (t - 10.0) / 1.5)
    return 0.0

  def chicane(t: float) -> float:
    if t < 1.5 or t > 11.5:
      return 0.0
    return 0.0032 * math.sin(2.0 * math.pi * 0.10 * (t - 1.5))

  scenarios = [
    ("City 35 mph Turn (Drive 3 plant)", city_turn, dict(duration_s=13.0, v_ego=15.6, plant_L=0.12, plant_tau=0.28, plant_gain=0.80, c3_hw_gain=0.0)),
    ("City 35 mph Turn (+c3 HW assist)", city_turn, dict(duration_s=13.0, v_ego=15.6, plant_L=0.12, plant_tau=0.28, plant_gain=0.80, c3_hw_gain=0.35)),
    ("City 35 mph Turn (High-L plant)", city_turn, dict(duration_s=13.0, v_ego=15.6, plant_L=0.34, plant_tau=0.10, plant_gain=0.80, c3_hw_gain=0.0)),
    ("Highway 70 mph Sweeper (8% understeer)", hwy_sweeper, dict(duration_s=14.0, v_ego=31.3, plant_L=0.16, plant_tau=0.24, plant_gain=0.92, c3_hw_gain=0.0)),
    ("S-Curve Chicane 45 mph", chicane, dict(duration_s=13.5, v_ego=20.0, plant_L=0.14, plant_tau=0.26, plant_gain=0.86, c3_hw_gain=0.0)),
    ("Mid-Turn Driver Press Recovery", city_turn, dict(duration_s=13.0, v_ego=16.0, plant_L=0.14, plant_tau=0.26, plant_gain=0.84, press_window=(5.0, 6.2))),
  ]

  pairs = []
  for label, fn, kwargs in scenarios:
    base = run_curve_scenario(label, fn, nextgen=False, config=config, dt=dt, **kwargs)
    ng = run_curve_scenario(label, fn, nextgen=True, config=config, dt=dt, **kwargs)
    pairs.append((base, ng))

  pp_base = run_pingpong_scenario(nextgen=False, config=config, dt=dt)
  pp_ng = run_pingpong_scenario(nextgen=True, config=config, dt=dt)

  # 9-corner robustness torture matrix: +-120 ms delay error x +-25% plant gain error around calibrated model
  robustness = []
  for dL in (-0.12, 0.0, +0.12):
    for g in (0.75, 1.00, 1.25):
      res = run_curve_scenario(
        f"Robust(dL={dL:+.2f}s, gain={g:.2f})",
        city_turn,
        duration_s=13.0,
        v_ego=18.0,
        plant_L=max(0.08, 0.20 + dL),
        plant_tau=0.20,
        plant_gain=g,
        nextgen=True,
        config=config,
        dt=dt,
      )
      robustness.append(res)

  return {
    "scenarios": pairs,
    "pingpong": {"baseline": pp_base, "nextgen": pp_ng},
    "robustness": robustness,
  }


def fit_fopdt_for_samples(samples: list[tuple[float, float, float]]) -> dict[str, Any]:
  """Identify (dead_time_s, tau_s, dc_gain, R^2) from (t_s, cmd_kappa, meas_kappa) sequences."""
  if len(samples) < 80:
    return {"samples": len(samples), "valid": False}

  # Estimate sample spacing
  dts = [samples[i][0] - samples[i - 1][0] for i in range(1, min(len(samples), 300)) if 0.005 <= (samples[i][0] - samples[i - 1][0]) <= 0.1]
  dt = statistics.median(dts) if dts else 0.01

  meas_vals = [s[2] for s in samples]
  mean_y = sum(meas_vals) / len(meas_vals)
  ss_tot = sum((y - mean_y) ** 2 for y in meas_vals)
  if ss_tot < 1e-10:
    return {"samples": len(samples), "valid": False}

  best = None
  for L in (0.20, 0.24, 0.28, 0.32, 0.36, 0.40, 0.44):
    lag_steps = int(round(L / dt))
    if lag_steps >= len(samples) - 20:
      continue
    for tau in (0.06, 0.08, 0.10, 0.12, 0.15):
      a = math.exp(-dt / tau)
      y_mod = 0.0
      preds = []
      ys = []
      for i in range(lag_steps, len(samples)):
        if samples[i][0] - samples[i - 1][0] > 0.25:
          y_mod = samples[i][2]
          continue
        u = samples[i - lag_steps][1]
        y_mod = a * y_mod + (1.0 - a) * u
        preds.append(y_mod)
        ys.append(samples[i][2])
      if len(preds) < 50:
        continue
      denom = sum(p * p for p in preds)
      if denom < 1e-12:
        continue
      k_gain = sum(p * y for p, y in zip(preds, ys)) / denom
      ss_res = sum((y - k_gain * p) ** 2 for p, y in zip(preds, ys))
      r2 = 1.0 - ss_res / max(ss_tot, 1e-12)
      if best is None or r2 > best["r2"]:
        best = {
          "valid": True,
          "samples": len(preds),
          "deadTimeS": L,
          "tauS": tau,
          "dcGain": round(k_gain, 4),
          "r2": round(r2, 4),
          "rmseMrad": round(math.sqrt(ss_res / len(preds)) * 1000.0, 3),
        }
  return best or {"samples": len(samples), "valid": False}


def calibrate_from_route(log_root: Path, route_id: str | None = None) -> dict[str, Any]:
  """Run real-log FOPDT System-ID + Drive 3 scorecard + recommended AviatorPlantConfig."""
  import zstandard as zstd
  from openpilot.cereal import log
  from openpilot.starpilot.galaxy.aviator_review import _discover_latest_route, analyze_route_segments

  if route_id is None:
    route_id, segments = _discover_latest_route(log_root)
  else:
    matches = sorted(glob.glob(str(log_root / f"{route_id}--*")))
    segments = []
    for seg_dir in matches:
      p = Path(seg_dir)
      rlog = p / "rlog.zst"
      if rlog.is_file() and not any(p.glob("*.lock")):
        num = int(p.name.rsplit("--", 1)[-1])
        segments.append((num, rlog))
    segments.sort(key=lambda x: x[0])

  if not route_id or not segments:
    raise SystemExit(f"No closed rlog.zst segments found under {log_root} (route_id={route_id})")

  review = analyze_route_segments(route_id, segments, deadline_s=180.0)

  # Extract clean speed-binned (t_s, desired_curv, actual_curv) streams for FOPDT System-ID
  bins: dict[str, list[tuple[float, float, float]]] = {"city": [], "mid": [], "highway": []}
  for _, seg_path in segments[-24:]:
    raw = seg_path.read_bytes()
    data = zstd.ZstdDecompressor().stream_reader(io.BytesIO(raw)).read()
    v_ego = 0.0
    lat_active = False
    pressed = False
    for ev in log.Event.read_multiple_bytes(data, traversal_limit_in_words=1_000_000):
      w = ev.which()
      if w == "carState":
        v_ego = float(ev.carState.vEgo)
        pressed = bool(ev.carState.steeringPressed)
      elif w == "carControl":
        lat_active = bool(ev.carControl.latActive)
      elif w == "controlsState" and lat_active and not pressed and v_ego >= 9.5:
        t_s = float(ev.logMonoTime) * 1e-9
        des = float(ev.controlsState.desiredCurvature)
        act = float(ev.controlsState.curvature)
        if math.isfinite(des) and math.isfinite(act):
          key = "city" if v_ego < 19.0 else ("mid" if v_ego < 25.0 else "highway")
          bins[key].append((t_s, des, act))

  fopdt = {k: fit_fopdt_for_samples(v) for k, v in bins.items()}

  # Build updated speed-scheduled plant config from Drive 3 fits when valid (R^2 >= 0.80)
  cfg = DEFAULT_AVIATOR_PLANT_CONFIG
  l_city = fopdt["city"]["deadTimeS"] if (fopdt["city"].get("valid") and fopdt["city"].get("r2", 0) >= 0.80) else cfg.dead_time_s[0]
  l_mid = fopdt["mid"]["deadTimeS"] if (fopdt["mid"].get("valid") and fopdt["mid"].get("r2", 0) >= 0.80) else cfg.dead_time_s[1]
  l_hwy = fopdt["highway"]["deadTimeS"] if (fopdt["highway"].get("valid") and fopdt["highway"].get("r2", 0) >= 0.80) else cfg.dead_time_s[3]
  t_city = fopdt["city"]["tauS"] if (fopdt["city"].get("valid") and fopdt["city"].get("r2", 0) >= 0.80) else cfg.tau_s[0]
  t_mid = fopdt["mid"]["tauS"] if (fopdt["mid"].get("valid") and fopdt["mid"].get("r2", 0) >= 0.80) else cfg.tau_s[1]
  t_hwy = fopdt["highway"]["tauS"] if (fopdt["highway"].get("valid") and fopdt["highway"].get("r2", 0) >= 0.80) else cfg.tau_s[3]

  recommended = replace(
    cfg,
    dead_time_s=(l_city, l_mid, round(0.5 * (l_mid + l_hwy), 3), l_hwy),
    tau_s=(t_city, t_mid, round(0.5 * (t_mid + t_hwy), 3), t_hwy),
  )

  return {
    "routeId": route_id,
    "reviewSummary": {
      "durationS": review["durationS"],
      "latActiveS": review["latActiveS"],
      "maxSpeedMph": review["maxSpeedMph"],
      "health": review["health"],
      "curves": review["curves"],
      "laneCentering": review["laneCentering"],
      "adaptationsCount": len(review.get("routeAdaptations") or []),
    },
    "fopdt": fopdt,
    "recommendedConfig": {
      "speed_bp_mps": recommended.speed_bp_mps,
      "dead_time_s": recommended.dead_time_s,
      "tau_s": recommended.tau_s,
    },
  }


def _print_sim_report(report: dict[str, Any]) -> None:
  print("\n=== AVIATORPILOT NEXT-GEN LATERAL CONTROL SIMULATION BENCHMARK ===")
  print(f"{'Scenario':40s} | {'Mode':8s} | {'Track%':7s} | {'RMSE':8s} | {'Lag':7s} | {'Ovr%':6s} | {'Panda':5s}")
  print("-" * 97)
  for base, ng in report["scenarios"]:
    for r in (base, ng):
      print(f"{r.name:40s} | {r.mode:8s} | {r.tracking_pct:6.1f}% | {r.rmse_mrad:5.3f}/km | {r.entry_lag_ms:5.0f}ms | {r.overshoot_pct:5.1f}% | {r.panda_violations:5d}")
    print("-" * 97)

  pp = report["pingpong"]
  print("\n=== 45 MPH STRAIGHTAWAY 0.20 Hz PING-PONG STRESS TEST (Drive 2 Seg #4 Model) ===")
  print(f"  Baseline : RMS(all)={pp['baseline']['rms_all_cm']:5.2f} cm | RMS(late)={pp['baseline']['rms_late_cm']:5.2f} cm | Peak(late)={pp['baseline']['peak_late_cm']:5.2f} cm | PandaViol={pp['baseline']['panda_violations']}")
  print(f"  Next-Gen : RMS(all)={pp['nextgen']['rms_all_cm']:5.2f} cm | RMS(late)={pp['nextgen']['rms_late_cm']:5.2f} cm | Peak(late)={pp['nextgen']['peak_late_cm']:5.2f} cm | PandaViol={pp['nextgen']['panda_violations']} | HuntDamp={pp['nextgen']['final_hunt_intensity']:.2f}")

  print("\n=== 9-CORNER ROBUSTNESS MATRIX (+-120 ms Delay Error x +-25% Plant Gain Error) ===")
  max_overshoot = max(r.overshoot_pct for r in report["robustness"])
  total_viol = sum(r.panda_violations for r in report["robustness"])
  for r in report["robustness"]:
    print(f"  {r.name:36s} -> Track={r.tracking_pct:5.1f}%  RMSE={r.rmse_mrad:.3f}/km  Overshoot={r.overshoot_pct:4.1f}%  PandaViol={r.panda_violations}")
  print(f"  SUMMARY: max_overshoot={max_overshoot:.1f}%, total_panda_violations={total_viol}")


def main() -> int:
  parser = argparse.ArgumentParser(description="AviatorPilot Next-Gen Control Simulator & Drive 3 Calibrator")
  parser.add_argument("--sim", action="store_true", help="Run local closed-loop simulation & robustness benchmark")
  parser.add_argument("--route", type=Path, default=None, help="Path to realdata log root for Drive 3+ System-ID")
  parser.add_argument("--route-id", type=str, default=None, help="Specific route ID (default: newest route)")
  parser.add_argument("--json", action="store_true", help="Print JSON output")
  args = parser.parse_args()

  if args.route is not None:
    out = calibrate_from_route(args.route, args.route_id)
    print(json.dumps(out, indent=2))
    return 0

  report = run_simulation_suite()
  if args.json:
    serializable = {
      "scenarios": [[vars(b), vars(n)] for b, n in report["scenarios"]],
      "pingpong": report["pingpong"],
      "robustness": [vars(r) for r in report["robustness"]],
    }
    print(json.dumps(serializable, indent=2))
  else:
    _print_sim_report(report)
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
