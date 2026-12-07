"""Compact on-device Vehicle Plant System-ID extractor for Stratosphere Give Feedback.

Extracts PII-free, GPS-free open-loop and closed-loop steering & longitudinal plant
identification metrics in a single O(1)-memory pass over rlog/qlog route segments so
drivers on ANY Ford/Lincoln (or other make) can contribute exact plant calibration data
(M_plant(v, |kappa|), FOPDT (L, tau), steer-ratio/understeer gradient, CAN cadence & EPS
limits, standstill yaw bias, and standstill launch lag) directly via Give Feedback.
"""
from __future__ import annotations

from collections import deque
import math
import statistics
from typing import Any

# Speed bands (m/s) and curvature magnitude bands (rad/m) for M_plant(v, |kappa|) grid
SPEED_BINS: tuple[tuple[str, float, float], ...] = (
  ("6_11", 6.0, 11.0),
  ("11_16", 11.0, 16.0),
  ("16_22", 16.0, 22.0),
  ("22_27", 22.0, 27.0),
  ("27_35", 27.0, 35.0),
)
CURV_BINS: tuple[tuple[str, float, float], ...] = (
  ("low", 0.00015, 0.00060),
  ("mid", 0.00060, 0.00180),
  ("high", 0.00180, 0.02500),
)

# Compact causal FOPDT (dead-time L, first-order rack lag tau) identification grid
FOPDT_L_MS: tuple[int, ...] = (40, 80, 120, 160, 200, 240, 280, 320)
FOPDT_TAU_MS: tuple[int, ...] = (60, 120, 180, 240, 300)

FORD_LMC_ADDR = 0x3D3
FORD_LMC2_ADDR = 0x3D6
FORD_TRAILER_AID_ADDR = 0x417
FORD_LKA3_ADDR = 0x3CC
FORD_EPAS_INFO_ADDR = 0x082


def decode_ford_steer_cmd(addr: int, data: bytes) -> tuple[int, float, float, float] | None:
  """Bit-exact decoder matching opendbc/safety/modes/ford.h & carcontroller_ext.py for 0x3D3 & 0x3D6.

  Returns (mode, c1_path_angle_rad, c2_curv, c3_curv_rate) in openpilot curvature sign convention
  (carcontroller_ext packs negated -path_angle, -apply_curvature, -curvature_rate onto CAN).
  """
  if len(data) < 8:
    return None
  if addr == FORD_LMC_ADDR:
    mode = (data[4] >> 2) & 0x7
    raw_curv = (data[0] << 3) | (data[1] >> 5)
    raw_rate = ((data[1] & 0x1F) << 8) | data[2]
    raw_angle = (data[3] << 3) | (data[4] >> 5)
    c1 = -(raw_angle - 1000) * 0.0005
    c2 = -(raw_curv - 1000) * 0.00002
    c3 = -(raw_rate - 4096) * 0.00000025
    return mode, c1, c2, c3
  if addr == FORD_LMC2_ADDR:
    mode = (data[0] >> 4) & 0x7
    raw_curv = (data[2] << 3) | (data[3] >> 5)
    raw_rate = (data[6] << 3) | (data[7] >> 5)
    raw_angle = ((data[3] & 0x1F) << 6) | (data[4] >> 2)
    c1 = -(raw_angle - 1000) * 0.0005
    c2 = -(raw_curv - 1000) * 0.00002
    c3 = -(raw_rate - 1024) * 0.000001
    return mode, c1, c2, c3
  return None


def _speed_bin_name(v_ego: float) -> str | None:
  for name, lo, hi in SPEED_BINS:
    if lo <= v_ego < hi:
      return name
  return None


def _curv_bin_name(abs_k: float) -> str | None:
  for name, lo, hi in CURV_BINS:
    if lo <= abs_k < hi:
      return name
  return None


class PlantSysIdAccumulator:
  """Single-pass streaming plant system-ID collector for rlog/qlog routes."""

  def __init__(self) -> None:
    # Ford CAN command & telemetry counters
    self._steer_addr: int | None = None
    self._is_canfd: bool = False
    self._last_tx_t: float | None = None
    self._tx_dts: list[float] = []
    self._c1_active_frames: int = 0
    self._c2_active_frames: int = 0
    self._c3_active_frames: int = 0
    self._max_abs_c1: float = 0.0
    self._max_abs_curv: float = 0.0
    self._max_abs_lat_accel: float = 0.0
    self._eps_lim_counts: list[int] = [0, 0, 0, 0]  # 0=none, 1=close, 2=reached, 3=driver
    self._eps_ste_counts: list[int] = [0, 0, 0, 0, 0]  # 0=unavail, 1=avail, 2=active, 3=rampout, 4=denied
    self._eps_unavail_while_active: int = 0
    self._eps_rampout_count: int = 0
    self._eps_denied_count: int = 0
    self._eps_derated_frames: int = 0
    self._peak_eps_amps: float = 0.0

    # Rolling command buffers (reset per segment)
    self._c1_buf: deque[tuple[float, float, float, bool]] = deque(maxlen=200)  # (t, c1, v, clean)
    self._cmd_k_buf: deque[tuple[float, float, float, bool]] = deque(maxlen=200)  # (t, des_k, v, clean)
    self._last_c1_cmd: float = 0.0
    self._last_c1_active: bool = False

    # Open-loop Ford M_plant(v, |kappa|) table:
    # key -> [n, sum_v, sum_absk, sum_c1_k, sum_k2, sum_c1_2, sum_c1_yk, sum_yk2]
    self._m_cells: dict[tuple[str, str], list[float]] = {}

    # Causal FOPDT (L, tau) streaming filter bank (updated at 20 Hz on clean curved frames)
    self._last_fopdt_t: float = -1e9
    self._fopdt_c1_states: list[float] = [0.0] * (len(FOPDT_L_MS) * len(FOPDT_TAU_MS))
    # [n, sum_f2, sum_fk, sum_k2]
    self._fopdt_c1_acc: list[list[float]] = [[0.0, 0.0, 0.0, 0.0] for _ in self._fopdt_c1_states]
    self._fopdt_des_states: list[float] = [0.0] * (len(FOPDT_L_MS) * len(FOPDT_TAU_MS))
    self._fopdt_des_acc: list[list[float]] = [[0.0, 0.0, 0.0, 0.0] for _ in self._fopdt_des_states]

    # Universal steer-angle vs curvature (effective steerRatio * wheelbase & understeer gradient)
    # low speed (6-15 m/s) vs highway (22-34 m/s): [n, sum_ang_k, sum_k2, sum_ang2, sum_v]
    self._steer_ratio_low: list[float] = [0.0, 0.0, 0.0, 0.0, 0.0]
    self._steer_ratio_hwy: list[float] = [0.0, 0.0, 0.0, 0.0, 0.0]

    # Standstill RCM yaw bias samples
    self._standstill_yaws: list[float] = []

    # Longitudinal standstill breakaway lag & accel envelope
    self._launch_cmd_t: float | None = None
    self._launch_lags_ms: list[float] = []
    self._max_pos_a_ego: float = 0.0
    self._min_neg_a_ego: float = 0.0

    # Per-segment latest carState kinematics
    self._v_ego: float = 0.0
    self._yaw_rate: float = 0.0
    self._steer_angle_deg: float = 0.0
    self._standstill: bool = False
    self._a_ego: float = 0.0
    self._gas_pressed: bool = False
    self._brake_pressed: bool = False

  def start_segment(self) -> None:
    self._last_tx_t = None
    self._c1_buf.clear()
    self._cmd_k_buf.clear()
    self._last_c1_cmd = 0.0
    self._last_c1_active = False
    self._last_fopdt_t = -1e9
    self._fopdt_c1_states = [0.0] * len(self._fopdt_c1_states)
    self._fopdt_des_states = [0.0] * len(self._fopdt_des_states)
    self._launch_cmd_t = None

  def observe_car_state(
    self,
    t_s: float,
    *,
    v_ego: float,
    yaw_rate: float,
    steering_angle_deg: float,
    standstill: bool,
    a_ego: float,
    gas_pressed: bool,
    brake_pressed: bool,
  ) -> None:
    if math.isfinite(v_ego) and 0.0 <= v_ego < 90.0:
      self._v_ego = v_ego
    if math.isfinite(yaw_rate) and abs(yaw_rate) < 3.0:
      self._yaw_rate = yaw_rate
    if math.isfinite(steering_angle_deg) and abs(steering_angle_deg) < 900.0:
      self._steer_angle_deg = steering_angle_deg
    self._standstill = bool(standstill)
    self._gas_pressed = bool(gas_pressed)
    self._brake_pressed = bool(brake_pressed)
    if math.isfinite(a_ego) and abs(a_ego) < 12.0:
      self._a_ego = a_ego
      if a_ego > self._max_pos_a_ego:
        self._max_pos_a_ego = a_ego
      if a_ego < self._min_neg_a_ego:
        self._min_neg_a_ego = a_ego

    # Collect standstill yaw-rate bias samples (detects permanent RCM zero-offsets like -0.010 rad/s)
    if self._standstill and self._v_ego < 0.05 and abs(self._yaw_rate) < 0.05 and len(self._standstill_yaws) < 400:
      self._standstill_yaws.append(self._yaw_rate)

    # Measure standstill-to-rollout breakaway delay once vehicle begins rolling (> 0.25 m/s)
    if self._launch_cmd_t is not None:
      if self._gas_pressed or self._brake_pressed:
        self._launch_cmd_t = None
      elif not self._standstill and self._v_ego >= 0.25:
        lag_ms = (t_s - self._launch_cmd_t) * 1000.0
        if 20.0 <= lag_ms <= 4000.0 and len(self._launch_lags_ms) < 40:
          self._launch_lags_ms.append(lag_ms)
        self._launch_cmd_t = None
      elif (t_s - self._launch_cmd_t) > 4.5:
        self._launch_cmd_t = None

  def observe_long_plan(self, t_s: float, *, long_active: bool, a_target: float, should_stop: bool) -> None:
    if (long_active and self._standstill and not should_stop and
        not self._gas_pressed and not self._brake_pressed and
        math.isfinite(a_target) and a_target >= 0.40):
      if self._launch_cmd_t is None:
        self._launch_cmd_t = t_s
    elif not long_active or should_stop or (math.isfinite(a_target) and a_target < 0.15):
      self._launch_cmd_t = None

  def observe_sendcan(self, t_s: float, can_msgs: Any) -> None:
    for msg in can_msgs:
      addr = int(getattr(msg, "address", 0))
      if addr not in (FORD_LMC_ADDR, FORD_LMC2_ADDR):
        continue
      src = int(getattr(msg, "src", 0))
      if src != 0:
        continue
      dat = bytes(getattr(msg, "dat", b""))
      decoded = decode_ford_steer_cmd(addr, dat)
      if decoded is None:
        continue
      mode, c1, c2, c3 = decoded
      if self._steer_addr is None:
        self._steer_addr = addr
        self._is_canfd = (addr == FORD_LMC2_ADDR)
      if self._last_tx_t is not None:
        dt = t_s - self._last_tx_t
        if 0.004 <= dt <= 0.20 and len(self._tx_dts) < 600:
          self._tx_dts.append(dt)
      self._last_tx_t = t_s
      active = mode in (1, 2)
      self._last_c1_active = active
      self._last_c1_cmd = c1 if active else 0.0
      if active:
        if abs(c1) > 1e-4:
          self._c1_active_frames += 1
        if abs(c2) > 1e-5:
          self._c2_active_frames += 1
        if abs(c3) > 1e-6:
          self._c3_active_frames += 1
        if abs(c1) > self._max_abs_c1:
          self._max_abs_c1 = abs(c1)

  def observe_can(self, can_msgs: Any, *, lat_active: bool = False) -> None:
    if self._steer_addr is None:
      return
    active_now = bool(lat_active or self._last_c1_active)
    for msg in can_msgs:
      addr = int(getattr(msg, "address", 0))
      if addr not in (FORD_TRAILER_AID_ADDR, FORD_LKA3_ADDR, FORD_EPAS_INFO_ADDR):
        continue
      if int(getattr(msg, "src", 0)) != 0:
        continue
      dat = bytes(getattr(msg, "dat", b""))
      if len(dat) < 8:
        continue
      if addr == FORD_TRAILER_AID_ADDR and not self._is_canfd:
        lim = (dat[2] >> 5) & 0x3
        ste = (dat[2] >> 2) & 0x7
        self._eps_lim_counts[lim] += 1
        if 0 <= ste < len(self._eps_ste_counts):
          self._eps_ste_counts[ste] += 1
        if ste == 0 and active_now:
          self._eps_unavail_while_active += 1
        elif ste == 3:
          self._eps_rampout_count += 1
        elif ste == 4:
          self._eps_denied_count += 1
      elif addr == FORD_LKA3_ADDR:
        if self._is_canfd:
          ste = dat[2] & 0x7
          lim = dat[4] & 0x3
          self._eps_lim_counts[lim] += 1
          if 0 <= ste < len(self._eps_ste_counts):
            self._eps_ste_counts[ste] += 1
          if ste == 0 and active_now:
            self._eps_unavail_while_active += 1
          elif ste == 3:
            self._eps_rampout_count += 1
          elif ste == 4:
            self._eps_denied_count += 1
        elif (dat[0] >> 6) & 0x1:
          self._eps_denied_count += 1
      elif addr == FORD_EPAS_INFO_ADDR:
        mod_stat = (dat[6] >> 5) & 0x7
        if mod_stat == 1:
          self._eps_derated_frames += 1
        raw_i = ((dat[2] & 0x3F) << 6) | (dat[3] >> 2)
        if raw_i != 4095:
          amps = abs(raw_i * 0.05 - 64.0)
          if amps < 135.0 and amps > self._peak_eps_amps:
            self._peak_eps_amps = amps

  def observe_controls(
    self,
    t_s: float,
    *,
    desired_curv: float,
    actual_curv: float,
    v_ego: float,
    clean_settled: bool,
    live_delay_s: float,
  ) -> None:
    if not (math.isfinite(desired_curv) and math.isfinite(actual_curv) and math.isfinite(v_ego)):
      return
    abs_k = abs(actual_curv)
    if abs_k < 0.05:
      if abs_k > self._max_abs_curv:
        self._max_abs_curv = abs_k
      lat_a = abs_k * v_ego * v_ego
      if lat_a < 10.0 and lat_a > self._max_abs_lat_accel:
        self._max_abs_lat_accel = lat_a

    # Record command history for delay-aligned plant ID
    self._cmd_k_buf.append((t_s, desired_curv, v_ego, clean_settled))
    if self._steer_addr is not None:
      c1_now = self._last_c1_cmd if self._last_c1_active else 0.0
      self._c1_buf.append((t_s, c1_now, v_ego, clean_settled and self._last_c1_active))

    # 1. Universal effective steerAngleRad / curvature ratio (identifies steerRatio & understeer gradient)
    if clean_settled and abs_k >= 0.0008 and abs(self._steer_angle_deg) > 1.0:
      ang_rad = -math.radians(self._steer_angle_deg)  # +right matching openpilot curvature
      target_acc = None
      if 6.0 <= v_ego < 15.0:
        target_acc = self._steer_ratio_low
      elif 22.0 <= v_ego < 34.0:
        target_acc = self._steer_ratio_hwy
      if target_acc is not None:
        target_acc[0] += 1.0
        target_acc[1] += ang_rad * actual_curv
        target_acc[2] += actual_curv * actual_curv
        target_acc[3] += ang_rad * ang_rad
        target_acc[4] += v_ego

    # 2. Subsampled 20 Hz updates for Ford M_plant(v, |kappa|) table & FOPDT (L, tau) grid
    dt_f = t_s - self._last_fopdt_t
    if dt_f < 0.048:
      return
    if dt_f > 0.25:
      dt_f = 0.05
    self._last_fopdt_t = t_s

    yaw_k = (-self._yaw_rate / v_ego) if v_ego >= 6.0 else 0.0
    align_delay = max(0.10, min(0.50, float(live_delay_s) if math.isfinite(live_delay_s) else 0.28))

    # 2a. Ford open-loop c1 -> measured curvature M_plant(v, |kappa|) cells
    if self._steer_addr is not None and len(self._c1_buf) >= 3 and clean_settled and v_ego >= 6.0:
      want_t = t_s - align_delay
      # Find closest entry in _c1_buf
      best = None
      best_err = 0.08
      for entry in self._c1_buf:
        err = abs(entry[0] - want_t)
        if err < best_err:
          best_err = err
          best = entry
      if best is not None and best[3] and abs(best[1]) >= 0.002:
        c1_al = best[1]
        v_al = best[2]
        sb = _speed_bin_name(v_al)
        cb = _curv_bin_name(abs_k)
        if sb is not None and cb is not None and (abs_k * v_al * v_al) <= 2.4:
          key = (sb, cb)
          cell = self._m_cells.get(key)
          if cell is None:
            cell = [0.0] * 8
            self._m_cells[key] = cell
          cell[0] += 1.0
          cell[1] += v_al
          cell[2] += abs_k
          cell[3] += c1_al * actual_curv
          cell[4] += actual_curv * actual_curv
          cell[5] += c1_al * c1_al
          cell[6] += c1_al * yaw_k
          cell[7] += yaw_k * yaw_k

    # 2b. Causal FOPDT (L, tau) grid update (open-loop Ford c1/v -> kappa AND universal desired_k -> kappa)
    self._update_fopdt_bank(
      t_s, dt_f, self._c1_buf, self._fopdt_c1_states, self._fopdt_c1_acc,
      actual_curv, clean_settled, v_ego, normalize_by_v=True,
    )
    self._update_fopdt_bank(
      t_s, dt_f, self._cmd_k_buf, self._fopdt_des_states, self._fopdt_des_acc,
      actual_curv, clean_settled, v_ego, normalize_by_v=False,
    )

  def _update_fopdt_bank(
    self,
    t_s: float,
    dt_f: float,
    buf: deque[tuple[float, float, float, bool]],
    states: list[float],
    accs: list[list[float]],
    actual_curv: float,
    clean_settled: bool,
    v_ego: float,
    *,
    normalize_by_v: bool,
  ) -> None:
    if len(buf) < 4:
      return
    # Pre-fetch delayed inputs for each L_ms in O(len(buf))
    n_tau = len(FOPDT_TAU_MS)
    delayed_u: list[tuple[float, bool] | None] = [None] * len(FOPDT_L_MS)
    for li, l_ms in enumerate(FOPDT_L_MS):
      want_t = t_s - (l_ms * 1e-3)
      best = None
      best_err = 0.07
      for entry in buf:
        err = abs(entry[0] - want_t)
        if err < best_err:
          best_err = err
          best = entry
      if best is not None:
        u = (best[1] / max(best[2], 6.0)) if normalize_by_v else best[1]
        delayed_u[li] = (u, best[3])

    accumulate = clean_settled and v_ego >= 8.0 and 0.0005 <= abs(actual_curv) <= 0.012 and (abs(actual_curv) * v_ego * v_ego) <= 2.2
    k2 = actual_curv * actual_curv
    for li, item in enumerate(delayed_u):
      if item is None:
        continue
      u_val, u_clean = item
      base_idx = li * n_tau
      for ti, tau_ms in enumerate(FOPDT_TAU_MS):
        idx = base_idx + ti
        alpha = 1.0 - math.exp(-dt_f / (tau_ms * 1e-3))
        st = states[idx] + alpha * (u_val - states[idx])
        states[idx] = st
        if accumulate and u_clean and abs(st) >= 0.0002:
          acc = accs[idx]
          acc[0] += 1.0
          acc[1] += st * st
          acc[2] += st * actual_curv
          acc[3] += k2

  @staticmethod
  def _best_fopdt(accs: list[list[float]], signal_name: str) -> dict[str, Any] | None:
    n_tau = len(FOPDT_TAU_MS)
    scored: list[tuple[float, int, int, float, int]] = []
    for li, l_ms in enumerate(FOPDT_L_MS):
      for ti, tau_ms in enumerate(FOPDT_TAU_MS):
        acc = accs[li * n_tau + ti]
        n = int(acc[0])
        if n < 30 or acc[1] <= 1e-12 or acc[3] <= 1e-12:
          continue
        r = acc[2] / math.sqrt(acc[1] * acc[3])
        if r <= 0.0:
          continue
        r2 = min(1.0, r * r)
        gain = acc[2] / acc[1]
        scored.append((r2, l_ms, tau_ms, gain, n))
    if not scored:
      return None
    scored.sort(key=lambda row: row[0], reverse=True)
    best_r2, best_l, best_tau, best_gain, best_n = scored[0]
    return {
      "signal": signal_name,
      "samples": best_n,
      "bestLMs": best_l,
      "bestTauMs": best_tau,
      "bestR2": round(best_r2, 4),
      "gainAtBest": round(best_gain, 4),
      "topGrid": [
        {"lMs": r[1], "tauMs": r[2], "r2": round(r[0], 4), "gain": round(r[3], 4)}
        for r in scored[:5]
      ],
    }

  def finalize(self) -> dict[str, Any]:
    out: dict[str, Any] = {"version": 1}

    # 1. Ford CAN control & EPS telemetry summary
    if self._steer_addr is not None:
      cadence_hz = None
      if len(self._tx_dts) >= 5:
        med_dt = statistics.median(self._tx_dts)
        if med_dt > 1e-4:
          cadence_hz = round(1.0 / med_dt, 1)
      out["canControl"] = {
        "steerAddr": f"0x{self._steer_addr:03X}",
        "canfd": self._is_canfd,
        "cadenceHz": cadence_hz,
        "c1ActiveFrames": self._c1_active_frames,
        "c2ActiveFrames": self._c2_active_frames,
        "c3ActiveFrames": self._c3_active_frames,
        "maxAbsC1Rad": round(self._max_abs_c1, 4),
        "epsLimCounts": {
          "none": self._eps_lim_counts[0],
          "close": self._eps_lim_counts[1],
          "reached": self._eps_lim_counts[2],
          "driver": self._eps_lim_counts[3],
        },
        "epsSteCounts": {
          "unavail": self._eps_ste_counts[0],
          "avail": self._eps_ste_counts[1],
          "active": self._eps_ste_counts[2],
          "rampout": self._eps_ste_counts[3],
          "denied": self._eps_ste_counts[4],
        },
        "epsUnavailWhileActive": self._eps_unavail_while_active,
        "epsRampOutCount": self._eps_rampout_count,
        "epsDeniedCount": self._eps_denied_count,
        "epsDeratedFrames": self._eps_derated_frames,
        "peakEpsAmps": round(self._peak_eps_amps, 1) if self._peak_eps_amps > 0.0 else None,
      }

    # 2. Empirical Ford open-loop lookahead matrix M_plant(v, |kappa|)
    m_table: dict[str, dict[str, Any]] = {}
    for (sb, cb), cell in sorted(self._m_cells.items()):
      n = int(cell[0])
      if n < 15 or cell[4] <= 1e-12 or cell[5] <= 1e-12:
        continue
      v_mean = cell[1] / n
      k_mean = cell[2] / n
      m_plant = cell[3] / cell[4]  # meters: c1 / kappa_meas
      r = cell[3] / math.sqrt(cell[4] * cell[5])
      row: dict[str, Any] = {
        "n": n,
        "vMean": round(v_mean, 2),
        "kMeanMrad": round(k_mean * 1000.0, 2),
        "mPlantM": round(m_plant, 3),
        "mOverV": round(m_plant / max(v_mean, 0.5), 4),
        "r2": round(min(1.0, max(0.0, r * r)), 4),
      }
      if cell[7] > 1e-12:
        row["yawMPlantM"] = round(cell[6] / cell[7], 3)
      m_table.setdefault(sb, {})[cb] = row
    if m_table:
      out["fordPlantLookaheadM"] = m_table

    # 3. FOPDT (L, tau) fit: prefer open-loop Ford c1 if enough samples, always include closed-loop desired_curv too
    fopdt_c1 = self._best_fopdt(self._fopdt_c1_acc, "ford_c1_over_v")
    fopdt_des = self._best_fopdt(self._fopdt_des_acc, "desired_curv")
    if fopdt_c1 is not None:
      out["fopdtOpenLoop"] = fopdt_c1
    if fopdt_des is not None:
      out["fopdtClosedLoop"] = fopdt_des

    # 4. Universal effective steering kinematics & understeer gradient (steerAngleRad / curvature)
    kin: dict[str, Any] = {
      "maxAbsCurvMrad": round(self._max_abs_curv * 1000.0, 2),
      "maxAbsLatAccelMps2": round(self._max_abs_lat_accel, 2),
    }
    for label, acc in (("steerRadPerCurvLowV", self._steer_ratio_low), ("steerRadPerCurvHwyV", self._steer_ratio_hwy)):
      n = int(acc[0])
      if n >= 20 and acc[2] > 1e-12:
        kin[label] = round(acc[1] / acc[2], 2)
        kin[f"{label}MeanV"] = round(acc[4] / n, 1)
    if len(self._standstill_yaws) >= 20:
      kin["standstillYawBiasRadS"] = round(float(statistics.median(self._standstill_yaws)), 5)
    out["kinematics"] = kin

    # 5. Longitudinal plant summary (standstill launch lag + accel envelope)
    long_info: dict[str, Any] = {
      "maxPosAEgo": round(self._max_pos_a_ego, 2),
      "minNegAEgo": round(self._min_neg_a_ego, 2),
    }
    if self._launch_lags_ms:
      long_info["standstillLaunchLagMs"] = {
        "count": len(self._launch_lags_ms),
        "median": round(float(statistics.median(self._launch_lags_ms)), 0),
        "p90": round(float(sorted(self._launch_lags_ms)[int(0.9 * (len(self._launch_lags_ms) - 1))]), 0),
      }
    out["longitudinalPlant"] = long_info
    return out
