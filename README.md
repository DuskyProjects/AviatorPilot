# AviatorPilot

[![Branch](https://img.shields.io/badge/branch-stable-blue)](https://github.com/DuskyProjects/AviatorPilot/tree/stable)
[![Last Commit](https://img.shields.io/github/last-commit/DuskyProjects/AviatorPilot)](https://github.com/DuskyProjects/AviatorPilot)
[![Platform](https://img.shields.io/badge/platform-Ford_Explorer_&_Lincoln_Aviator_(CD6)-1f4b99)](https://github.com/DuskyProjects/AviatorPilot)
[![Hardware](https://img.shields.io/badge/hardware-comma_four_(mici)-black)](https://comma.ai)

**AviatorPilot** is a dedicated **Ford CD6 platform — Lincoln Aviator (MK2 / U611, 2020–24) & Ford Explorer (MK6 / U625, 2020–24)** openpilot fork combining **StarPilot** (Galaxy companion app, Lane Centering 2.0, StarPilot angle controller, Polaris Vega 2 / Cheddar models) and **BluePilot 7.1** (CD6 Delphi MRR radar hold, highway following smoother, per-line cluster HUD) with custom system-identified lateral, longitudinal, Panda safety, and `comma four` reliability engineering road-tested across **5 real drives (`170` segments, `91.3` miles, `0` steer/Panda faults)** and benchmarked head-to-head against a recorded `40.2`-mile stock StarPilot + BluePilot baseline on the exact same car.

> **Install URL (comma four):** `installer.comma.ai/DuskyProjects/AviatorPilot/stable`

---

## Supported CD6 Vehicles — Shared Hardware vs. Preserved Differences

The **2020–24 Lincoln Aviator (U611)** and **2020–24 Ford Explorer (U625)** are built on the exact same Ford **CD6** RWD/AWD architecture with identical steering, radar, braking, and transmission control modules. AviatorPilot shares the full 100 Hz CD6 control stack across both models while preserving each vehicle's true physical parameters and VIN identity:

| Subsystem | Lincoln Aviator MK2 (`LINCOLN_AVIATOR_MK2`, U611) | Ford Explorer MK6 (`FORD_EXPLORER_MK6`, U625) |
| --- | --- | --- |
| **EPS / PSCM (`0x730`)** | Identical Nexteer T3T6 (`L1MC/M1MC/P1MC/R1MC-14D003-*`) | Identical Nexteer T3T6 (`L1MC/M1MC/P1MC/R1MC-14D003-*`) |
| **ABS (`0x760`) & Radar (`0x764`)** | Identical `L1MC-2D053-*` + Delphi MRR `LB5T-14D049-AB` | Identical `L1MC-2D053-*` + Delphi MRR `LB5T-14D049-AB` |
| **Steering Geometry** | `3.025 m` wheelbase · `16.8` steer ratio · `slip = -0.0005545` | `3.025 m` wheelbase · `16.8` steer ratio · `slip = -0.0005545` |
| **Transmission & Harness** | `10R60` 10-speed auto · Classic CAN · Ford Q3 harness | `10R60` 10-speed auto · Classic CAN · Ford Q3 harness |
| **Curb Weight (`CarSpecs.mass`)** | **`2220 kg`** *(Reserve AWD / 3.0L TT V6)* | **`2050 kg`** *(Explorer MK6)* |
| **Weight Balance (`centerToFrontRatio`)** | **`0.48`** *(~52/48 CD6 Aviator balance)* | **`0.44`** *(Explorer default)* |
| **VIN Disambiguation & Panda Index** | `5LM*` VIN · Panda pinion geometry index **`13`** | Non-`5LM` (`1FM*`) VIN · Panda pinion geometry index **`5`** |
| **Galaxy Dashboard & Auto-Learn** | Displays **Lincoln Aviator MK2** (`CD6`) | Displays **Ford Explorer MK6** (`CD6`) |

*All non-CD6 Ford models remain untouched at upstream StarPilot / BluePilot behavior.*

---

## Safety Philosophy

AviatorPilot operates strictly over Ford's standard **`0x3D3` Lane Centering Assist (LCA)** interface and standard **`0x186` ACC** longitudinal interface. It **never** flashes car EPS firmware, never uses ParkAid/APA steering, never touches Emergency Steering Assist (ESA), and never bypasses Panda safety checks — instead it *tightens* Panda safety with native `0x07E` pinion checksum validation and cadence-scaled 100 Hz rate limits enforced specifically for CD6 (`FORD_EXPLORER_MK6` & `LINCOLN_AVIATOR_MK2`).

---

## Measured Improvements vs. Stock StarPilot 0.11.3 + BluePilot Curvature

Measured directly from recorded `rlog.zst` telemetry on the **same 2020 Lincoln Aviator Reserve AWD + comma four (`mici`)** — Stock StarPilot `0.11.3` (`10463d6ec8`, BluePilot Curvature `latCtrlMode=0`, route `00000002--8fc811ff08`, 52 segs, 40.17 mi) vs. AviatorPilot Next-Gen Drives 4–5 (`0000000a--6cceebcf41` 48 segs / 27.17 mi & `0000000b--549bcc3c21` 38 segs / 26.44 mi):

| Metric | Stock StarPilot + BluePilot (`00000002`) | AviatorPilot Next-Gen (Drives 4–5) | Real Measured Improvement |
| --- | --- | --- | --- |
| **`0x3D3` Lateral CAN Cadence** | `20 Hz` (50 ms) | **`100 Hz` (10 ms)** | **`+400%` (`5x` faster updates)** |
| **Measured Steering Delay (`lateralDelay`)** | `0.420 s` | **`0.386 s`** *(Drive 5)* | **`-8.1%` (`-34 ms`)** |
| **Driver Steering Overrides** | `8.3%` of active lat | **`6.7%`** *(Drive 5)* | **`-19.3%` fewer overrides** |
| **Sharp-Curve Tracking (`>= 4.0/km`)** | `60.7%` | **`71.7%–73.9%`** *(Drives 4–5)* | **`+18.2% to +21.8%` relative** |
| **Medium-Curve Error (`1.5–4.0/km` RMSE)** | `0.501 /km` | **`0.446 /km`** *(Drive 5)* | **`-11.0%` lower error** |
| **Gentle-Curve Error (`0.5–1.5/km` MAE / RMSE)** | `0.176 / 0.245 /km` | **`0.156 / 0.233 /km`** *(Drive 5)* | **`-11.5%` MAE / `-5.3%` RMSE** |
| **Straightaway Lane Error (`>= 30 mph`, mean `|offset|`)** | `11.60 cm` | **`9.41 cm`** *(D4)* / **`10.31 cm`** *(D5)* | **`-18.9%`** *(D4)* / **`-11.1%`** *(D5)* |
| **Straightaway Ping-Pong (`>= 8 cm` reversals/hr)** | `13.2 /hr` | **`8.4 /hr`** *(Drive 4)* | **`-36.4%` fewer episodes** |
| **Stopped-Lead Distance (med / mean / max)** | `5.47 m / 7.17 m / 15.58 m` | **`3.71 m` med** *(D4)* / **`4.76 m` mean, `5.02 m` max** *(D5)* | **`-32.2%` med / `-38.6%` mean / `-67.8%` max** |
| **Hardest Braking Spikes (`< -2.5 m/s²`)** | `7.2 /hr` (`-3.86` peak) | **`4.1 /hr` (`-3.41` peak)** *(Drive 5)* | **`-43.1%` frequency / `-11.7%` peak** |
| **Steer / Panda Safety Faults** | `0 / 0` | **`0 / 0`** *(all 5 drives, 91.3 mi)* | **Zero faults** |

---

## What's Inside AviatorPilot

### 1. Dedicated CD6 Platform (`LINCOLN_AVIATOR_MK2` & `FORD_EXPLORER_MK6`) & Classic CAN Telemetry
- **True CD6 vehicle separation:** Clean `5LM` vs `1FM` VIN disambiguation preserving Aviator (`2220 kg`, `0.48` CoG) and Explorer (`2050 kg`, `0.44` CoG) physics while sharing the full CD6 control stack (`FORD_CD6_CARS`).
- **Classic CAN EPS & chassis telemetry:** Added DBC & `CarState` parsing for `0x417 TrailerAid_Data2` (`LatCtlSte_D_Stat`, `LatCtlLim_D_Stat`), `0x41E BrakeSysFeatures_3` (`SelDrvMdeChassis2_D_Rq`), and `0x082 EPAS_INFO` (`SteMdule_I_Est` with `0xFFF` startup sentinel filtering).
- **Upstream Classic CAN bugfixes:** Fixed Classic CAN `0x3D3` curvature handoff byte offsets (`payload[0]/[1]` instead of CAN-FD `[2]/[3]`) in `bluepilot.py`, declared `IPMA_Data` at `1 Hz` on the camera parser, and kept neutral `0x3CA` clean.

### 2. True 100 Hz `0x3D3` Steering & Native Panda Safety Hardening
- **100 Hz `0x3D3` (`STEER_STEP = 1`, 10 ms):** Matches Nexteer T3T6 `MM074A` cadence with matched `1/5` rate limits in `ford.h` (`FORD_LIMITS_100HZ` / `FORD_PATH_ANGLE_LIMITS_100HZ`) for both CD6 indices (`5` & `13`) — road-measured **`0.386 s` `lateralDelay`** (`-34 ms` vs stock `0.420 s`) with zero faults across 5 full drives.
- **Native Panda `0x07E` pinion checksum enforcement:** Solved Nexteer T3T6 `StePinAn_No_Cs` (`~(byte0 + byte1 + cnt) & 0xFF`, 100% verified on live rlogs) and enforced it in `ford.h` for CD6 (`ford_bp_100hz`).
- **CD6-only 100 Hz `c3` (`LatCtlCurv_NoRate_Actl`) safety envelope:** Strictly gated in `ford.h` to `ford_bp_100hz && ford_bp_angle_mode_engaged && (desired_curvature == 0)` (`±1600 CAN` = `±0.00040 1/m²`, `40 CAN/10ms` ROC, mandatory `0` when inactive); all other Fords remain locked to `desired_curvature_rate == 0`.
- **Stock IPMA-matched `0x3D3` shaping:** Dynamic `LatCtlRng_L_Max` (`12–60 m`) and dynamic `LatCtlRampType_D_Rq` (`1 = Medium` on steady straights `>= 34 mph` and Slippery mode, `2 = Fast` in curves/Sport/Excite mode, `3 = Immediate` for 0.5 s after recovery).
- **Nexteer EPS protection & handoff:** Proactive **post-press PSCM handoff blip** (`>= 0.5 s` sustained press resets Nexteer post-override attenuation cleanly on release while straight), closed-loop `0x417 RampOut` recovery, `SteerReactnLimr` opposing-torque ROC cap, `0x41E` drive-mode adaptation, and `0x082` motor-current guard.

### 3. Next-Gen Lateral Control Stack (`aviator_nextgen_control.py`, Drive 1–5 System-ID)
Calibrated from 170+ segments of real CD6 telemetry (including direct 100 Hz `0x3D3 → 0x07E` FOPDT identification and Drive 5's `1,734`-frame steady-curve `path_angle / (act_curv * v_ego)` regression):
- **Drive 5 Plant-Calibrated CD6 3-Point Curve Gain & Low-Speed `v_eff` Floor:** Exact Drive 5 plant-ID measured `pa/(act·v) = 1.22x` (`30–40 mph` low/med), `1.37x` (`30–40 mph` sharp), `1.11–1.18x` (`40–50 mph`), and `1.046x` (`50+ mph`), with a nearly constant `15–20 m` `path_angle / curvature` floor below `32 mph`. Calibrated `mid = (1.20, 1.05)`, `high = (1.34, 1.08)`, and smooth `_CD6_LOW_SPEED_VEFF_VAL` up to `14.5 m/s` (`32.4 mph`) to eliminate both `< 22 mph` corner understeer and `30–45 mph` inside-corner oversteer/clipping.
- **Filtered Smith Predictor (`AviatorSmithPredictor`):** Wraps a speed-scheduled FOPDT internal EPS model (with bounded live `lagd` fusion) around 100 Hz `0x07E` pinion feedback and a robustness filter `F_r(s) = 1 / (0.36 s + 1)`, active down to `5.5 m/s` (`12.3 mph`). Eliminates steady-state curve error (`±28%` / `±0.0014 rad/m` cap) with exact post-ROC anti-windup, crisp S-curve integral release, and **strictly `0%` authority on straightaways**.
- **Differential `modelV2` Curve Preview (`AviatorPreviewFeedforward`):** Extracts only the upcoming curvature delta `kappa_model(t0 + t_look) - kappa_model(t0)` over residual lag beyond `steerActuatorDelay = 0.24 s` (`>= 6.0 m/s` / `13.4 mph`) with apex-safe asymmetric entry (`0.58`) / exit (`0.38`) shaping (`±0.00055 rad/m` clamp) — **strictly `0.0` on straightaways** so StarPilot's lane-centering offsets are never attenuated.
- **Road-Curvature-Aware `0.20 Hz` Ping-Pong Damper (`AviatorPingPongDamper`):** Detects alternating zero-mean limit-cycle swings on dead-straight roads where `modelV2` confirms negligible curvature, applying `-45%` AC attenuation plus `+0.16 s` extra phase lead (`+18°` phase margin @ `0.20 Hz`) while passing steady road-crown trim and genuine curves untouched.
- **Multi-Channel `0x3D3` `c3` Clothoid Hardware Feedforward (`AviatorClothoidRateFF`):** Computes spatial curvature rate `c3 = d(kappa)/dx` (`1/m²`) from `modelV2` into `LatCtlCurv_NoRate_Actl` alongside `c1` `LatCtlPath_An_Actl` (`entry_gain = 0.60`, `exit_gain = 0.45`), gated above measured `p95` straightaway noise (`4.5e-5 1/m²` + straight-road gate) and slew-safe through mid-turn driver presses (`±0.00035 1/m²`, `8e-6/tick`).

### 4. `comma four` (`cuatro`) Cruise-Drop & 100 Hz Real-Time Reliability Engineering
- **Non-blocking `hardwared` `ThermalTelemetry` & `PowerTelemetry` (`thermal_telemetry.py`):** Moved blocking QCOM SPMI/I2C kernel thermal/power sysfs reads (`4.58–4.65 s` stalls observed in Drive 4) onto dedicated daemon worker threads. Drive 5 confirmed **`deviceState` max dt dropped `4.6 s → 0.804 s` (`-82.5%`)** and **`commIssue` shutoffs dropped `11 → 2` (`-81.8%`)**.
- **Zero-Allocation 100 Hz `card` Hot Path:** Replaced per-frame `numpy.interp`/`numpy.clip` allocations and redundant 244-float `LateralInputs`/26-param `ParamStore` reparses with identity caching and pure-Python scalar math — Drive 5 verified `carControl` **`p99 = 16.4 ms`, `max = 24.6 ms`** across 38 minutes.

### 5. Live Auto-Tuner & Native Galaxy Drive Review UI (`aviator_autotune.py` + `aviator_review.py`)
- **Live Online Auto-Tuner (`AviatorAngleAutoTuner`):** Wired into Galaxy's **`Use StarPilot Auto Learn`** toggle with atomic `commit_exact` CAS persistence on `card`'s background thread (`120 s` throttle, 1 key/cycle, exact Galaxy UI grids, 60 s manual-edit grace period). Tunes all 4 Ford angle feel sliders (`FordLowSpeedFactor_ang` gated to `>= 28 mph` so slow intersection turns never wind up `30–45 mph` gain) plus `LaneCenteringStrength` (straight-only `<= 0.0008 /m`, `>= 10 cm` ping-pong trigger, `70%` / `1.05` safe floor).
- **Native Galaxy `Your Steering` Dashboard (`Overview | Your tune | Activity | Live plots`):** Automatically activates for both **Lincoln Aviator MK2** and **Ford Explorer MK6** (100% pass-through for all other vehicles). Features an O(1) parked-only cached `rlog.zst` scanner (`/data/starpilot/aviator-review-cache.json`), **drive-to-drive before/after comparison**, Next-Gen control status badges, live grid-snapped 5-slider controls, **gap-free contiguous-run** (`<= 1200 ms` spacing, `0` polyline breaks) curvature & straightaway lane-offset plots, and an append-only auto-tune activity timeline.

### 6. OP-Longitudinal & BluePilot 7.1 Cherry-Picks (Drive 3–5 Road-Verified)
- **CD6 Kinematic `ForceStops` Distance Braking (`force_stop.py` + `force_stop_braking.py`):** Replaced the default `6.0 m` (`20 ft`) early `shouldStop` handoff (which slammed `-2.61 m/s²` at `6–8.5 mph` with `7–16 m` remaining in Drive 5) with StarPilot's kinematic `distance_control = True` (`0.5 m` stop reserve, smooth `-v² / (2·d)` deceleration all the way down to `0.7 mph`) — works across **all** stop lights and vision-only stopped cars that Ford's Delphi MRR radar does not track.
- **CD6 Radar-Confirmed Stopped-Lead Queue Pull-Up (`longitudinal_planner.py`):** When closing slowly (`< 11 mph`) behind a radar-confirmed centered stopped car (`3.8 < dRel < 12.0 m`, `lead.radar == True`), lets radar `lead0` MPC execute the final pull-up cleanly to `~3.4 m` instead of vision-only E2E locking standstill `5–9 m` back — while preserving hard E2E emergency braking (`<= -1.8 m/s²`) and full E2E authority on vision-only leads (`lead.radar == False`).
- **CD6 `10R60` Smooth City & Stopping Tune (`carcontroller.py` + `interface.py`):**
  - Smooth **`kiV = 0.35`** across `0–49 mph` (`kiBP = [22., 32.]`, `kiV = [0.35, 0.48]`) with gentle highway hill-climb boost above `50 mph`.
  - **Physics-matched `10R60` rolling creep & standstill gate:** Gentle `-0.20 m/s²` rolling creep below `4.5 mph` even while rolling under distance-controlled `stopping`; latches full `-0.60 m/s²` standstill hold + `AccStopStat_B_Rq = 1` strictly once actually at rest (`standstill` or `< 0.3 m/s` / `0.7 mph`).
  - **Natural coasting brake thresholds:** Split pre-charge (`-0.18 m/s²`), brake decel (`-0.22 m/s²`), and release (`-0.08 m/s²`) with `-2.0 m/s³` mild-braking jerk limit — preserves PCM engine-braking modulation down to `MIN_GAS = -0.50`.
  - **Excluded from Mach-E `RollingStoppedLead`:** Eliminated the `8.5 m` EV one-pedal stop trap.
- **BluePilot 7.1 CD6 Delphi MRR radar hold:** Holds `radarUnavailableTemporary` for 33 frames (~1 s) after `Reverse -> Drive` scan-index un-freeze to prevent false radar glitches.
- **BluePilot 7.1 highway following smoother:** Above 50 mph (releases below 45 mph), classifies highway leads as gaining/pacing/trailing to prevent gas-brake rubber-banding and gently ramps initial braking (`0.10 m/s³`) unless `TTC <= 8 s`, headway `<= 0.5 s`, or FCW/AEB is active (preserving downhill braking).
- **BluePilot 7.1 CD6 cluster HUD:** Clears bus-2 stock IPMA `TjaWarn_D_Rq` and `TjaMsgTxt_D_Dsply` nags on `ACCDATA_3`, adds audible FCW alerts (`FcwAudioWarn_B_Rq = 1`), and renders left/right lane lines independently (`Suppress` when a single line drops) on `IPMA_Data`.

---

## Real-World Road-Test Progression (2020 Lincoln Aviator Reserve AWD, comma four)

*Apples-to-apples multi-drive rlog scan (`benchmark_fast_4core.py` + `forensic_d5_deep.py`):*

| Route | Miles / Lat Min | Delay | Overrides | Sharp Curves (`>=4/km`) | Med Curve RMSE | Lane Error (`>=30mph`) | Stopped Lead (Med / Mean) | `<-2.5 m/s²` /hr | Faults | Milestone |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **Stock SP+BP** (`00000002`) | `40.2 mi` / `47.4 m` | `0.420 s` | `8.3%` | `60.7%` | `0.501 /km` | `11.60 cm` | `5.47 m` / `7.17 m` | `7.2 /hr` | `0` | Stock StarPilot `0.11.3` + BluePilot Curvature |
| **Drive 1** (`00000005`) | `22.8 mi` / `25.7 m` | `0.420 s` | `17.3%` | `89.9%` | `0.523 /km` | `11.41 cm` | — | `27.2 /hr` | `0` | Initial AviatorPilot angle mode bring-up |
| **Drive 2** (`00000006`) | `7.9 mi` / `21.1 m` | `0.420 s` | `12.0%` | `84.4%` | `0.716 /km` | `8.42 cm` | — | — | `0` | 100 Hz `0x3D3` + `0x07E` checksum baseline |
| **Drive 3** (`00000009`) | `7.0 mi` / `17.2 m` | `0.440 s` | `8.1%` | `78.3%` | `0.419 /km` | `8.22 cm` | `8.58 m` / `8.47 m` | `33.7 /hr` | `0` | 3-pt gain; diagnosed `RollingStoppedLead` + creep |
| **Drive 4** (`0000000a`) | `27.2 mi` / `44.7 m` | `0.440 s` | `7.9%` | `73.9%` | `0.500 /km` | **`9.41 cm`** | **`3.71 m` / `4.40 m`** | `32.6 /hr` | `0` | First live Next-Gen + `c3` + CD6 longitudinal |
| **Drive 5** (`0000000b`) | `26.4 mi` / `35.4 m` | **`0.386 s`** | **`6.7%`** | `71.7%` | **`0.446 /km`** | `10.31 cm` | `4.98 m` / `4.76 m` | **`4.1 /hr`** | **`0`** | `ThermalTelemetry` (`-82%` drops) + `v_eff` floor; yielded kinematic `ForceStops` + plant-ID corner gain |

---

## Recommended Settings (Galaxy)

| Setting | Recommended Value | Notes |
| --- | --- | --- |
| **Driving Model** | **Polaris Vega 2 (v15)** | #1 in on-device 7-model Drive 5 GPU benchmark (see below) |
| **Ford Lateral Controller** | **StarPilot Controller (`3`)** | Runs `StarPilotFordController` + Next-Gen CD6 stack |
| **Use Pinion Angle Curvature** | **ON (`True`)** | Eliminates factory RCM yaw sensor zero bias (`+0.45°/s`) |
| **Use StarPilot Auto Learn** | **ON (`ForceAutoTuneOff = False`)** | Enables live `AviatorAngleAutoTuner` + Galaxy Activity feed |
| **Lane Centering** | **ON (`True`)** | Baseline **Strength `80%` (`1.20`)** (Auto-tunes `>= 70%`), E2E Authority `35%`, Offset `0.0` |
| **Angle Feel Sliders** | **`1.0 / 1.0 / 1.0 / 1.0`** | Drive 5 plant-calibrated baseline; Auto Learn adapts live (`Your tune`) |
| **Openpilot Longitudinal + LongPitch** | **ON** | Uses `kiV [0.35, 0.48]`, `10R60` creep tune & BP highway following |
| **Force Stops (`ForceStops`)** | **ON (`Offset = 0 ft`)** | Uses CD6 kinematic distance braking (`0.5 m` reserve); tweak offset `±2–6 ft` if desired |
| **Always On Lateral** | **ON** | Optional; works cleanly with neutral cluster handoff |
| **Curve Speed Controller** | **ON** *(optional)* | Slows smoothly ahead of tight ramps/curves |

---

## Closed-Loop Simulation Benchmark (`tools/aviator/calibrate_nextgen.py --sim`)

Verified at 100 Hz against Drive 3's calibrated EPS plant (`L = 0.12 s, tau = 0.28 s`), legacy high-dead-time plant (`L = 0.34 s, tau = 0.10 s`), a `0.20 Hz` straightaway ping-pong model (Drive 2 Seg #4), and a 9-corner robustness matrix (`±120 ms` delay × `±25%` gain) with a bit-exact `ford.h` Panda safety mirror:

| Scenario | Baseline (`stable`) | Next-Gen (`AviatorNextGenLateral`) | Panda Violations |
| --- | --- | --- | --- |
| **City 35 mph Turn (20% understeer)** | `83.5%` track · `450 ms` lag | **`94.3%` track · `350 ms` lag (`330 ms` w/ `c3`)** · `0.0%` ovr | **`0`** |
| **Highway 70 mph Sweeper (8% understeer)** | `93.3%` track · `430 ms` lag | **`98.6%` track · `300 ms` lag** · `0.2%` ovr | **`0`** |
| **S-Curve Chicane 45 mph** | `85.7%` track · `490 ms` lag | **`94.3%` track · `350 ms` lag** · `0.0%` ovr | **`0`** |
| **45 mph `0.20 Hz` Ping-Pong Stress** | `69.97 cm` RMS / `131.5 cm` peak | **`33.71 cm` RMS (`-51.8%`) / `60.8 cm` peak (`-53.8%`)** | **`0`** |
| **9-Corner Robustness (`±120 ms` × `±25%`)** | — | **`99.9–101.0%` nominal**, zero divergence across all 9 corners | **`0`** |

---

## On-Device 7-Model GPU Benchmark (Real Drive 5 Footage)

Benchmarked 7 top small models directly on `comma four` (Adreno GPU) across 4 real Drive 5 HEVC clips (`935` frames: **Seg 34 stop light**, **Seg 23 stopped car**, **Seg 6 39 mph corner**, **Seg 16 69 mph highway straight**):

| Rank | Model (Ver) | GPU Med / P95 | Stop-Light `mX` / `aMean` | Stopped-Car Gap / `aMean` | 39 mph Corner `kJit` / `ActCorr` / `RMS15` | 69 mph Hwy `kJit` / `Bias5` / `aJit` | Takeaway |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **#1** | **Polaris Vega 2** (`v15`) | **46.8 / 50.8 ms** | **13.6 m** / **-0.57** | **5.16 m** / -0.90 | **0.00119** / **+0.984** / **17.3 cm** | **0.00036** / **+2.1 cm** / 0.04 | **Best overall** — smoothest curves, gentlest Vega stopping, `+6 ft` closer to lights & `-18%` closer behind stopped cars than Cheddar |
| **#2** | **Polaris Vega** (`v15`) | 47.2 / 51.5 ms | 13.6 m / -0.77 | 5.16 m / -1.06 | 0.00121 / +0.980 / 17.3 cm | 0.00036 / +2.1 cm / 0.05 | Great lateral, 15–26% harsher stop-approach braking than Vega 2 |
| **#3** | **TSF Do Over** (`v15`) | **45.7 / 49.8 ms** | 13.6 m / -0.64 | 5.16 m / **-0.75** | 0.00162 / +0.968 / 17.3 cm | 0.00043 / +2.1 cm / **0.03** | Fastest GPU & smoothest longitudinal, `+36%` more corner `kJit` |
| **#4** | **Smoked Cheddar** (`v16`) | 49.3 / 54.3 ms | 11.8 m / -0.77 | 6.01 m / -0.95 | 0.00133 / +0.973 / 18.5 cm | 0.00039 / +4.1 cm / 0.05 | Best Cheddar; stops ~3–6 ft further back & +4.1 cm right bias |
| **#5** | **Crumbly Cheddar** (`v16`) | 49.7 / 54.5 ms | 11.8 m / -0.80 | 6.01 m / -0.96 | 0.00142 / +0.970 / 18.5 cm | 0.00041 / +4.1 cm / 0.06 | Slightly noisier than Smoked Cheddar on corners & highway |
| **#6** | **Cheddar** *(shipped `v16`)* | 49.7 / 54.4 ms | 11.8 m / -0.83 | 6.30 m / -0.87 | 0.00190 / +0.956 / 19.1 cm | 0.00048 / +4.6 cm / 0.09 | Noisiest corner steering (`+60%` `kJit` vs Vega 2), furthest stops |
| **#7** | **CH Driving** (`v16`) | 52.4 / 57.2 ms | 11.8 m / -0.81 | 6.30 m / -0.84 | 0.00185 / +0.963 / 19.1 cm | 0.00047 / +4.6 cm / 0.12 | Slowest GPU (exceeds 50 ms budget) & highest highway `aJit` |

---

## Development & Verification

Dependencies are included as ordinary source folders (no recursive submodule checkout needed):

```bash
# Run AviatorPilot, ForceStop & hardware telemetry unit tests (116 tests on comma four)
PYTHONPATH=.:opendbc_repo python3 -m unittest \
  openpilot.starpilot.tests.test_aviator_autotune \
  openpilot.starpilot.tests.test_aviator_control \
  openpilot.starpilot.tests.test_aviator_review \
  openpilot.starpilot.tests.test_aviator_nextgen \
  openpilot.starpilot.longitudinal.tests.test_force_stop \
  openpilot.starpilot.longitudinal.tests.test_force_stop_braking \
  openpilot.system.hardware.tests.test_thermal_telemetry \
  openpilot.system.hardware.tests.test_power_telemetry -v

# Run 100 Hz closed-loop simulator & 9-corner robustness benchmark
python3 tools/aviator/calibrate_nextgen.py --sim

# Build Panda firmware only on-device (safe alongside live UI)
scons -u -j2 panda/board/obj/panda_h7.bin.signed panda/board/obj/version
```

---

## Lineage, Credits & Third-Party Notices

AviatorPilot builds on an extraordinary open-source lineage:

* **[openpilot](https://comma.ai/openpilot)** by comma.ai — core driving, perception, safety, and Panda foundation.
* **[StarPilot](https://github.com/StarPilotHQ/StarPilot)** by firestar5683 and contributors — fork base, Galaxy companion app, Lane Centering 2.0, StarPilot Ford angle controller, and model runner.
* **[BluePilot](https://github.com/BluePilotDev/bluepilot)** (`bp-7.0` / `bp-7.1` / `bp-dev`) principally developed by [Alan Polk](https://github.com/alan-polk) and BluePilot contributors — Ford lateral control library (`bluepilot_lateral`), Delphi MRR radar freeze hold, highway following smoother, and Ford cluster HUD.
* **[sunnypilot](https://github.com/sunnypilot/sunnypilot)** — HKG angle steering and shared openpilot adaptations.

Upstream contributors do not maintain or endorse AviatorPilot; please direct questions and issues for this fork to [DuskyProjects/AviatorPilot](https://github.com/DuskyProjects/AviatorPilot). See [CREDITS.md](CREDITS.md) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for full provenance and third-party license notices (including Apache 2.0 Material Design Icons in `LICENSE-MDI`, MIT, and applicable upstream notices).

> This project retains upstream components from Haibin Wen and SUNNYPILOT LLC subject to the notices preserved in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
