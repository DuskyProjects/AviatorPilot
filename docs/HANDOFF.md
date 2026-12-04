# AviatorPilot Handoff & Drive Ledger

Ultra-terse engineering handoff. Read [`AGENTS.md`](../AGENTS.md) first for sign laws, decoded Ford CD6 physics, multi-vehicle rules, and deploy gates.

---

## 1. System Snapshot

- **Repo / Branch:** `DuskyProjects/AviatorPilot` (`stable`)
- **Primary Testbed:** 2020 Lincoln Aviator Reserve AWD (CD6, 100 Hz `0x3D3`, Nexteer T3T6/CD6 EPS, `FordPrefSteerAngleCurvature=1`, comma four `mici` @ `10.0.0.154`)
- **Best Driving Model (3-Model Benchmark):** **`Polaris Vega 2`** (#1 — lowest straight drift, cleanest curves, lowest jitter vs Firehose/other models tested)
- **Active Architecture Map:**
  - Lateral Plant / Smith / Preview / Damper: [`aviator_nextgen_control.py`](../openpilot/starpilot/car/ford/aviator_nextgen_control.py)
  - Ford Angle Strategy & Decoded CD6 Lookahead Inverse: [`starpilot_controller.py`](../openpilot/starpilot/car/ford/starpilot_controller.py)
  - Online Angle Auto-Tuner (FOPDT-LPF): [`aviator_autotune.py`](../openpilot/starpilot/car/ford/aviator_autotune.py)
  - BluePilot Integration & Params Sync: [`bluepilot.py`](../openpilot/starpilot/car/ford/bluepilot.py)
  - Closed-Loop Simulator & Panda Safety Mirror: [`calibrate_nextgen.py`](../tools/aviator/calibrate_nextgen.py)
  - Core Unit Tests (79 Linux tests): [`test_aviator_nextgen.py`](../openpilot/starpilot/tests/test_aviator_nextgen.py), [`test_aviator_control.py`](../openpilot/starpilot/tests/test_aviator_control.py), [`test_aviator_defaults_and_eps.py`](../openpilot/starpilot/tests/test_aviator_defaults_and_eps.py), [`test_aviator_autotune.py`](../openpilot/starpilot/tests/test_aviator_autotune.py), [`test_aviator_review.py`](../openpilot/starpilot/tests/test_aviator_review.py), [`test_bluepilot_upstream_ports.py`](../openpilot/starpilot/tests/test_bluepilot_upstream_ports.py)

---

## 2. Chronological Drive Ledger (Drives 1–18)

| Drives | Milestone / Commit | User Feedback | Root Cause Found & Fix Applied |
|---|---|---|---|
| **1–3** | Initial AviatorPilot fork, 100 Hz CD6, Next-Gen Smith/Preview/Damper | City understeer; 45 mph 0.20 Hz carsickness ping-pong (Drive 2 Seg #4) | Built `AviatorNextGenLateral` (FOPDT Smith + differential preview + 0.20 Hz ping-pong damper) + `AviatorAngleAutoTuner` + Give Feedback Cloudflare relay |
| **4–8** | `8e538c4d22`..`3e2008a1c0` | BluePilot PR ports (#171, #229, #71, #170); Galaxy/Stratosphere unification; CSC comfort presets | Unified Ford Stratosphere controller across Aviator/Explorer/F-150/Lightning/Mach-E; fixed hotspot ENOSPC & feedback logs |
| **9–11** | `86fe50f266`..`8b829d5a61` | Highway right-drift & freeway corner cutting; stalled lane changes; steering dropout blips | Removed blind Mode-0 press-release dropouts; removed stacked BluePilot #171 wire smoother on Next-Gen; fixed lane-change precision/scaling |
| **12–14** | `8ec30e2629`..`56091d50b5` | Better highway feel, still subtle sweeper softness; Mach-E & autotune polish | Tuned highway lead pole & CD6 sweeper knee; added `OSC_UP_BLOCK_S` & 120 s persist throttle |
| **15–16** | `864c2ccf44` | Ford ICE 1st-gear hang on takeoff; red-light early braking; highway right-drift; mount calibration | Raised Ford ICE takeoff `ACCEL_MAX=2.0 m/s²` (10R60 hang solved — confirmed 0 hangs in Drive 18); fixed Force-Stop & MountCalibration |
| **17** | `475c53ab4a`..`e9a97ccc8d` | Much better overall, slow speeds best; user demanded multi-vehicle audit + triple-checking all math | Caught 4 real math bugs (`tau_pole > net_lead`, `opposing_tq` sign, Smith ZOH 1-tick shift, pinion-vs-yaw `0.13 s` Smith alignment); rolled Next-Gen out to all 15 angle Fords + multi-brand defaults |
| **18** (`00000018--af7e9be8d5`, 59 min) | Running `e9a97ccc8d` | *"much better, but lags on turns and still focuses to right side of lane; slow speed doing best; took control 2nd half to offset left"* | **Full forensic decode of Ford CD6 `FIH_LA_function` ($R^2=0.973$, 264k frames)** exposed the final 3 root causes below — fixed cleanly in this release |

---

## 3. Drive 18 Root Causes & Fixes (This Release)

All 3 root causes were proven quantitatively on Drive 18 (`d18.npz`, 351,874 100 Hz frames) before touching code:

1. **City Turn Lag (`+180 ms` centroid lag, `-0.116` entry understeer $\to$ `+0.165` exit oversteer):**
   - **Cause:** Old `v_eff` capped at `14.8 m` + arbitrary `1.0 -> 1.20 -> 1.34` city curvature cliff fought Ford's true linear pure-pursuit floor (`M_eff = 20.0–20.5 m` flat across all curvatures below 40 mph), starving entry by 25–34% and causing late Smith/autotune oversteer on exit.
   - **Fix (`starpilot_controller.py` + `aviator_nextgen_control.py`):** Implemented exact **Decoded Ford CD6 Pure-Pursuit Lookahead Inverse** `M_eff(v, |kappa|)` (`20.0–20.5 m` flat <40 mph $\to$ `22.8–26.2 m` 40–55 mph $\to$ `0.98*v` straight / `1.085*v` curve $\ge 65\text{ mph}$ with continuous linear speed tail above `32 m/s`), calibrated CD6 FOPDT to Drive 18 ground truth (`L_pin=160 ms, tau=180 ms, pin->yaw=120 ms`), sharpened turn-entry preview across CD6 and all 3 20 Hz Ford configs, and disabled no-op wire `c3` (`ΔR² = 0.00003`).
2. **Highway Straightaway & Gentle-Curve Starvation (`0.805–0.855x` gain $\to$ right-of-lane focus):**
   - **Cause:** `AviatorPingPongDamper` (`peak_thresh=0.00008, max_road_kappa=0.00045, n_rev>=2`) **false-fired on 62.1% of highway straights and 45.3% of gentle highway curves**, cutting LaneCentering authority by ~15–20%.
   - **Fix (`aviator_nextgen_control.py`):** Raised thresholds for all 15 Ford angle cars to `peak_thresh=0.00018, max_road_kappa=0.00030, max_atten=0.32, n_rev>=3(0.55)/4(1.0)`. False-firing drops **62.1% $\to$ 5.3%** (straights) and **45.3% $\to$ 1.6%** (gentle curves) while still crushing genuine 0.20 Hz hunting (`47.4 -> 14.8 cm` CD6, `37.6 -> 12.1 cm` 20 Hz Fords).
3. **AutoTune Thrashing (`17` writes/drive, `10x` dampening bounces, bogus `FordLowSpeedFactor_ang=1.09`):**
   - **Cause:** Comparing unfiltered `cmd_d` (carrying derivative lead spikes) against rack-LPF-filtered `measured` biased `gain_ratio` downward by 8–15%, AND comparing unfiltered `cmd_d` in `_observe_straight_oscillation` created 180 ms fake lag residuals that fired 4 bogus `oscillation` cuts on a `1.00x` car.
   - **Fix (`aviator_autotune.py`, `starpilot_controller.py`, `bluepilot.py`):** Added physical 1st-order EPS rack LPF (`RACK_LPF_TAU_S = 0.18 s`, `cmd_f`) for **both** gain-ratio and oscillation detection across all 15 angle Fords; passed transport dead-time `L` (`lagd - 0.27` pinion / `lagd - 0.15` yaw); widened bucket stability (`2.5/5.0 s`, `20/30 s` cooldown, `±5%/±8%` deadband).
4. **Bonus Fix (`test_aviator_defaults_and_eps.py:280`):** Corrected stale opposing-torque test sign (`-3.0 -> +3.0 Nm`).
5. **Non-Bug Confirmed (Ponytail Restraint):** `appliedCorrection = 0.053 mrad/m` was confirmed a logging artifact of `controlsd.py:745`; actual `des - mod` applied 100% of `LC req`. Upstream `controlsd.py` and `lane_centering.py` left untouched.

---

## 4. Quantitative Verification (Before Deploy)

- **Linux + Capnp Unit Tests (`10.0.0.154`):** **79/79 PASS** (`test_aviator_nextgen`, `test_aviator_control`, `test_aviator_defaults_and_eps`, `test_aviator_review`, `test_aviator_autotune`, `test_bluepilot_upstream_ports`, `test_ford_ci_registration`).
- **All 4 Ford Platform Closed-Loop Simulation Suites (`calibrate_nextgen.py`, 0 Panda violations):**
  - **CD6 100 Hz (Aviator/Explorer):** City `83.7 -> 93.7%` (RMSE `0.741 -> 0.549`), Hwy `93.5 -> 98.3%` (`400 -> 230 ms` lag), 0.20 Hz PP `47.4 -> 14.8 cm`.
  - **BOF 20 Hz (F-150/Lightning/Exp/Nav/Ranger):** City `83.9 -> 93.7%`, Hwy `93.7 -> 98.7%` (`350 -> 200 ms`), PP `37.6 -> 12.1 cm`.
  - **SUV 20 Hz (Mach-E/Escape 4.5):** City `83.9 -> 93.8%`, Hwy `93.7 -> 98.8%` (`350 -> 200 ms`), PP `37.6 -> 12.1 cm`.
  - **C2/CD4 20 Hz (Escape/Bronco Sport/Mav/Focus/Edge/Mondeo):** City `83.9 -> 93.8%`, Hwy `93.7 -> 98.8%` (`350 -> 200 ms`), PP `37.6 -> 12.1 cm`.
- **Full 1.05M-Frame Drive 18 Replay (`verify_d18_live.py` across `0.80x / 1.00x / 1.20x`):**
  - **Panda Violations:** **`0`** across all 1,055,622 frames.
  - **Nominal `1.00x` AutoTune:** **`3` tiny writes** (`lo=0.98, hi=1.00, dmp=0.99, lc=1.00`, zero false oscillation cuts) vs `17` thrashing writes before.
  - **Mismatched Adaptation:** `0.80x` adapts up (`lo=1.03, hi=1.05, dmp=1.15, lc=1.35`); `1.20x` adapts down (`lo=0.90, hi=0.93, dmp=0.82, lc=1.00`).
  - **Clean Contiguous Block Replay (`analyze_d18.py`):** Overall RMSE `-12.3%` (`0.106 -> 0.093`, 2.0x better than Stock StarPilot `0.183`), City Curve RMSE `-17.5%`, Low-Speed RMSE `-26.5%`, Highway Straight Gain `0.855 -> 0.947`, Highway Curve Gain `0.995`.
- **Stale Auto-Tuned Params Reset on Deploy:** Cleared legacy `"source":"auto"` hangover from buggy unfiltered tuner (`FordLowSpeedFactor_ang: 1.09 -> 1.0`, `FordHighSpeedDampening_ang: 0.99 -> 1.0`, `lane_change_factor_high_ang: 1.1 -> 1.0`) while preserving all user settings (`LaneCenteringStrength=1.5`, `FordPrefSteerAngleCurvature=1`, `disable_BP_lat_UI=0`).

---

## 5. Wave 2 Multi-Vehicle Upgrades (Shipped Right After `e239174b1d`)

- **All 7 Nexteer T3T6/CD6 Fords (`Aviator`, `Explorer`, `F-150`, `Lightning`, `Expedition`, `Navigator`, `Ranger`):**
  - `F1`: Wired `0x082 SteMdule_D_Stat == 1` (`SF009A`/`SF019B` thermal/power Limited Assist), `0x082 SteMdule_U_Meas < 11.2 V` (brownout), and `0x3CC LaActDeny_B_Actl` (`CF065A` denial) into `starpilot_controller.py` & `bluepilot.py` (`0.75x` ROC taper, Smith freeze, AutoTune anti-windup).
  - `F5`: Active `0x07E` pinion checksum fallback (`MM531A`) to yaw curvature + trim/autotune freeze after `>= 3` consecutive bad frames.
- **All 16 Fords:**
  - `F6`: Standstill RCM `0x091` yaw-rate auto-zeroing in `opendbc/car/ford/carstate.py` (`>= 1.5 s` standstill, `0.002..0.025 rad/s` bias band) removes permanent sensor bias (`-0.010 rad/s`) on non-pinion Fords.
  - `F8`: Added speed-regime plant-ID breakdown (`hwyStraight`, `hwyCurve`, `cityCurve`) to `aviator_review.py` for all 15 angle Fords.
- **All Unrelated / Non-Ford Brands (GM, Toyota/Lexus, HKG, Honda, VW, Tesla, Subaru, Mazda, Chrysler/Ram, Rivian, Volvo, Nissan, etc.):**
  - `U2`: Added brand-agnostic [`lane_strength_autotune.py`](../openpilot/starpilot/lateral/lane_strength_autotune.py) wired into `LaneCenteringHost` (auto-backs off `0.20 Hz` straightaway ping-pong `-5%`, boosts persistent drift `+3%`, `1.20–1.95` Galaxy grid, async CAS writes, excluded on `FORD_ANGLE_CARS`).
  - `U3`: Added reversal-gated straightaway 0.20 Hz ping-pong damper in [`lane_centering.py`](../openpilot/starpilot/lateral/lane_centering.py) (`>= 3/4` `±10 cm` reversals; `0.0` on curves & one-sided drift, preserving static `highway_center_damping`).
  - `U4`: Added FOPDT delay-aligned saturation check in [`latcontrol_angle.py`](../openpilot/selfdrive/controls/lib/latcontrol_angle.py) across all 12 non-Ford angle brands (zero false turn-entry saturation alerts on `0.15–0.50 s` lagging EPS loops).
  - `U5`: Added delay-scaled jerk lookahead (`clip(0.19, 0.55 * lat_delay, 0.35)`) in [`latcontrol_torque.py`](../openpilot/selfdrive/controls/lib/latcontrol_torque.py) for high-delay torque SUVs/trucks (`lat_delay > 0.345 s`), keeping fast/normal EPS cars bit-for-bit identical.
- **Verified:** **217 / 217 Linux unit tests PASS** (`87` Aviator/Ford/Wave 2 + `130` upstream StarPilot lane centering/runtime tests).

---

## 6. Drive 19 Verification Checklist

After Drive 19, pull a compact `.npz` locally and verify:
1. **City turn centroid lag (`des -> pin_k`):** drops from `+180 ms` toward `< 100 ms` with zero exit oversteer.
2. **Highway straightaway centering & right-focus:** `car_pos` mean within `±5 cm` (hands-free without manual left tug); straightaway gain `>= 0.94x`; damper active `< 5%` on straights / `< 2%` on gentle curves.
3. **AutoTune calm:** `/data/starpilot/aviator-autotune-history.jsonl` has `<= 3` writes for a clean drive, zero `oscillation` false-fires, zero `FordLowSpeedFactor_ang` upward creep.
4. **Longitudinal:** Remains 0 1st-gear hangs, clean braking.
