# AviatorPilot

[![Branch](https://img.shields.io/badge/branch-stable-blue)](https://github.com/DuskyProjects/AviatorPilot/tree/stable)
[![Last Commit](https://img.shields.io/github/last-commit/DuskyProjects/AviatorPilot)](https://github.com/DuskyProjects/AviatorPilot)
[![Platform](https://img.shields.io/badge/platform-Ford_Explorer_&_Lincoln_Aviator_(CD6)-1f4b99)](https://github.com/DuskyProjects/AviatorPilot)
[![Hardware](https://img.shields.io/badge/hardware-comma_four_(mici)-black)](https://comma.ai)

**AviatorPilot** is a dedicated **Ford CD6 platform — Lincoln Aviator (MK2 / U611, 2020–24) & Ford Explorer (MK6 / U625, 2020–24)** openpilot fork combining the best of **StarPilot** (Galaxy companion app, Lane Centering 2.0, StarPilot angle controller, Polaris Vega / Cheddar models) and **BluePilot 7.1** (CD6 Delphi MRR radar hold, highway following smoother, per-line cluster HUD) with custom system-identified lateral, longitudinal, Panda safety, and `comma four` reliability engineering road-tested across 130+ minutes of real city and 72 mph highway driving.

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

## What's Inside AviatorPilot

### 1. Dedicated CD6 Platform (`LINCOLN_AVIATOR_MK2` & `FORD_EXPLORER_MK6`) & Classic CAN Telemetry
- **True CD6 vehicle separation:** Clean `5LM` vs `1FM` VIN disambiguation preserving Aviator (`2220 kg`, `0.48` CoG) and Explorer (`2050 kg`, `0.44` CoG) physics while sharing the full CD6 control stack (`FORD_CD6_CARS`).
- **Classic CAN EPS & chassis telemetry:** Added DBC & `CarState` parsing for `0x417 TrailerAid_Data2` (`LatCtlSte_D_Stat`, `LatCtlLim_D_Stat`), `0x41E BrakeSysFeatures_3` (`SelDrvMdeChassis2_D_Rq`), and `0x082 EPAS_INFO` (`SteMdule_I_Est` with `0xFFF` startup sentinel filtering).
- **Upstream Classic CAN bugfixes:** Fixed Classic CAN `0x3D3` curvature handoff byte offsets (`payload[0]/[1]` instead of CAN-FD `[2]/[3]`) in `bluepilot.py`, declared `IPMA_Data` at `1 Hz` on the camera parser, and kept neutral `0x3CA` clean.

### 2. True 100 Hz `0x3D3` Steering & Native Panda Safety Hardening
- **100 Hz `0x3D3` (`STEER_STEP = 1`, 10 ms):** Matches Nexteer T3T6 `MM074A` cadence with matched `1/5` rate limits in `ford.h` (`FORD_LIMITS_100HZ` / `FORD_PATH_ANGLE_LIMITS_100HZ`) for both CD6 indices (`5` & `13`) — road-measured **~22 ms lower `LiveDelay`** across 750,000+ frames with zero faults.
- **Native Panda `0x07E` pinion checksum enforcement:** Solved Nexteer T3T6 `StePinAn_No_Cs` (`~(byte0 + byte1 + cnt) & 0xFF`, 100% verified on live rlogs) and enforced it in `ford.h` for CD6 (`ford_bp_100hz`).
- **CD6-only 100 Hz `c3` (`LatCtlCurv_NoRate_Actl`) safety envelope:** Strictly gated in `ford.h` to `ford_bp_100hz && ford_bp_angle_mode_engaged && (desired_curvature == 0)` (`±1600 CAN` = `±0.00040 1/m²`, `40 CAN/10ms` ROC, mandatory `0` when inactive); all other Fords remain locked to `desired_curvature_rate == 0`.
- **Stock IPMA-matched `0x3D3` shaping:** Dynamic `LatCtlRng_L_Max` (`12–60 m`) and dynamic `LatCtlRampType_D_Rq` (`1 = Medium` on steady straights `>= 34 mph` and Slippery mode, `2 = Fast` in curves/Sport/Excite mode, `3 = Immediate` for 0.5 s after recovery).
- **Nexteer EPS protection & handoff:** Proactive **post-press PSCM handoff blip** (`>= 0.5 s` sustained press resets Nexteer post-override attenuation cleanly on release while straight), closed-loop `0x417 RampOut` recovery, `SteerReactnLimr` opposing-torque ROC cap, `0x41E` drive-mode adaptation, and `0x082` motor-current guard.

### 3. Next-Gen Lateral Control Stack (`aviator_nextgen_control.py`, Drive 1–4 System-ID)
Calibrated from 130+ minutes of real CD6 telemetry (Drive 1–4, including direct 100 Hz `0x3D3 → 0x07E` wire FOPDT identification and 10,433-frame CD6 PSCM gain-vs-speed mapping):
- **Physics-Calibrated CD6 Low-Speed PSCM Floor (`v_eff`):** Drive 4 transfer-function identification across `4–60 mph` proved the CD6 Nexteer PSCM maintains a nearly constant `path_angle / curvature ≈ 22–24 m` ratio down to `9 mph`, whereas multiplying by raw `v_ego` collapsed low-speed corner authority to `37%–65%` between `11–22 mph`. A smooth speed-scheduled effective floor below `14 m/s` (`31 mph`) eliminates skipped low-speed city corners while remaining `100%` identical to raw `v_ego` above `31 mph`.
- **Filtered Smith Predictor (`AviatorSmithPredictor`):** Wraps a speed-scheduled FOPDT internal EPS model (with bounded live `lagd` fusion) around 100 Hz `0x07E` pinion feedback and a robustness filter `F_r(s) = 1 / (0.36 s + 1)`, active down to `5.5 m/s` (`12.3 mph`). Eliminates curve understeer (`±28%` / `±0.0014 rad/m` cap) with exact post-ROC anti-windup, crisp S-curve integral release, and **strictly `0%` authority on straightaways**.
- **Differential `modelV2` Curve Preview (`AviatorPreviewFeedforward`):** Extracts only the upcoming curvature delta `kappa_model(t0 + t_look) - kappa_model(t0)` over residual lag beyond `steerActuatorDelay = 0.24 s` (`>= 6.0 m/s` / `13.4 mph`) with asymmetric entry (`0.72`) / exit (`0.38`) shaping — **strictly `0.0` on straightaways** so StarPilot's lane-centering offsets are never attenuated.
- **Road-Curvature-Aware `0.20 Hz` Ping-Pong Damper (`AviatorPingPongDamper`):** Detects alternating zero-mean limit-cycle swings on dead-straight roads where `modelV2` confirms negligible curvature, applying `-45%` AC attenuation plus `+0.16 s` extra phase lead (`+18°` phase margin @ `0.20 Hz`) while passing steady road-crown trim and genuine curves untouched.
- **Multi-Channel `0x3D3` `c3` Clothoid Hardware Feedforward (`AviatorClothoidRateFF`):** Computes spatial curvature rate `c3 = d(kappa)/dx` (`1/m²`) from `modelV2` into `LatCtlCurv_NoRate_Actl` alongside `c1` `LatCtlPath_An_Actl` (`11,880` live frames verified on Drive 4 with `0` faults), gated above measured `p95` straightaway noise (`4.5e-5 1/m²` + straight-road gate) and slew-safe through mid-turn driver presses (`±0.00035 1/m²`, `8e-6/tick`).

### 4. `comma four` (`cuatro`) Cruise-Drop & 100 Hz Real-Time Reliability Engineering
- **Non-blocking `hardwared` `ThermalTelemetry` & `PowerTelemetry` (`thermal_telemetry.py`):** Drive 4 forensics caught the exact cause of random 69 mph cruise disengagements (`commIssue` / `commIssueAvgFreq`): synchronous QCOM SPMI/I2C kernel thermal sysfs reads stalling `hardware_thread` for `4.58–4.65 s` (`~3 ms` CPU). Moving `thermal_read` and `power_draw` onto dedicated daemon worker threads (matching `som_power`) guarantees uninterrupted 2 Hz `deviceState` health publication while preserving continuous thermal/fan control.
- **Zero-Allocation 100 Hz `card` Hot Path:** Replaced per-frame `numpy.interp`/`numpy.clip` array allocations and redundant 244-float `LateralInputs`/26-param `ParamStore` reparses with identity caching and pure-Python scalar math — cutting `card` lateral CPU overhead dramatically on Core 4 (shared with `controlsd`) to prevent `selfdrivedLagging` mid-corner dropouts.

### 5. Live Auto-Tuner & Native Galaxy Drive Review UI (`aviator_autotune.py` + `aviator_review.py`)
- **Live Online Auto-Tuner (`AviatorAngleAutoTuner`):** Wired into Galaxy's **`Use StarPilot Auto Learn`** toggle with atomic `commit_exact` CAS persistence on `card`'s background thread (`120 s` throttle, 1 key/cycle, exact Galaxy UI grids, 60 s manual-edit grace period). Tunes all 4 Ford angle feel sliders plus `LaneCenteringStrength` (automatically stepping down `-5%` on `0.20 Hz` ping-pong with `1.5 s` dashed-line grace, and nudging `+3%` on sustained drift).
- **Native Galaxy `Your Steering` Dashboard (`Overview | Your tune | Activity | Live plots`):** Automatically activates for both **Lincoln Aviator MK2** and **Ford Explorer MK6** (100% pass-through for all other vehicles). Features an O(1) parked-only cached `rlog.zst` scanner (`/data/starpilot/aviator-review-cache.json`), **drive-to-drive before/after comparison**, Next-Gen control status badges, live grid-snapped 5-slider controls, delay-aligned curvature & straightaway lane-offset plots, and an append-only auto-tune activity timeline.

### 6. OP-Longitudinal & BluePilot 7.1 Cherry-Picks (Drive 3–4 Road-Verified)
- **CD6 `10R60` smooth city & stopping tune:**
  - Keeps smooth **`kiV = 0.35`** across `0–49 mph` (`kiBP = [22., 32.]`, `kiV = [0.35, 0.48]`), only gently adding highway hill-climb authority above `50 mph`.
  - **Physics-matched `10R60` rolling creep compensation:** Gentle `-0.20 m/s²` below `4.5 mph` (fading out by `+0.10 m/s²`), while preserving full `-0.60 m/s²` whenever `stopping` is active for firm uphill standstill hold.
  - **Natural coasting brake thresholds:** Split pre-charge (`-0.18 m/s²`), brake decel (`-0.22 m/s²`), and release (`-0.08 m/s²`) with `-2.0 m/s³` mild-braking jerk limit — preserves PCM engine-braking modulation down to `MIN_GAS = -0.50` instead of cutting `AccPrpl_A_Rq` abruptly during light slowdowns.
  - **Excluded from Mach-E `RollingStoppedLead`:** Eliminated the `8.5 m` EV one-pedal stop trap — Drive 4 verified median lead stop distance improved from `7.74–8.95 m` down to **`5.10 m`** (`3.1–5.9 m` normal city stops).
- **BluePilot 7.1 CD6 Delphi MRR radar hold:** Holds `radarUnavailableTemporary` for 33 frames (~1 s) after `Reverse -> Drive` scan-index un-freeze to prevent false radar glitches.
- **BluePilot 7.1 highway following smoother:** Above 50 mph (releases below 45 mph), classifies highway leads as gaining/pacing/trailing to prevent gas-brake rubber-banding and gently ramps initial braking (`0.10 m/s³`) unless `TTC <= 8 s`, headway `<= 0.5 s`, or FCW/AEB is active (while preserving downhill braking).
- **BluePilot 7.1 CD6 cluster HUD:** Clears bus-2 stock IPMA `TjaWarn_D_Rq` and `TjaMsgTxt_D_Dsply` nags on `ACCDATA_3`, adds audible FCW alerts (`FcwAudioWarn_B_Rq = 1`), and renders left/right lane lines independently (`Suppress` when a single line drops) on `IPMA_Data`.

---

## Real-World Road-Test Progression (2020 Lincoln Aviator Reserve AWD, comma four)

| Drive | Duration | Overall Curve Match | Medium Curves (`2–4/km`) | Straightaway Lane Error | Lead Stop Distance | Steer / ACC / Panda Faults | Key Milestone |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **Drive 2** | 32 min | `73.9%` | `78.4%` | `13.2 cm` | `4.1–5.5 m` | `0 / 0 / 0` | Initial 100 Hz `0x3D3` + `0x07E` checksum baseline |
| **Drive 3** | 17 min | `82.7%` | `91.6%` | `10.1 cm` | `7.74–8.95 m` | `0 / 0 / 0` | 3-point gain curve; identified `RollingStoppedLead` + `10R60` creep |
| **Drive 4** | **48 min** | **`87.9%`** *(n=47,001)* | **`98.0%`** *(n=10,822)* | **`9.4 cm`** *(1 backoff)* | **`5.10 m` med** | **`0 / 0 / 0`** | First live `AviatorNextGenLateral` + `11,880` live `c3` frames + longitudinal fix |

*Drive 4 telemetry also directly yielded the CD6 low-speed PSCM `v_eff` floor (`11–22 mph` corners), proactive post-press handoff blip, non-blocking `ThermalTelemetry` (`hardwared`), and 100 Hz `card` scalar optimization included in this release.*

---

## Recommended Settings (Galaxy)

| Setting | Recommended Value | Notes |
| --- | --- | --- |
| **Driving Model** | **Polaris Vega (v15)** | #1 in on-device 5-model GPU benchmark (see below) |
| **Ford Lateral Controller** | **StarPilot Controller (`3`)** | Runs `StarPilotFordController` + Next-Gen CD6 stack |
| **Use Pinion Angle Curvature** | **ON (`True`)** | Eliminates factory RCM yaw sensor zero bias (`+0.45°/s`) |
| **Use StarPilot Auto Learn** | **ON (`ForceAutoTuneOff = False`)** | Enables live `AviatorAngleAutoTuner` + Galaxy Activity feed |
| **Lane Centering** | **ON (`True`)** | Baseline **Strength `70%` (`1.05`)** (Auto-tunes to `65%–70%`), E2E Authority `35%`, Offset `0.0` |
| **Angle Feel Sliders** | **`1.0 / 1.0 / 0.95 / 1.0`** | Clean baseline; Auto Learn adapts live (`Your tune` tab) |
| **Openpilot Longitudinal + LongPitch** | **ON** | Uses `kiV [0.35, 0.48]`, `10R60` creep tune & BP highway following |
| **Always On Lateral** | **ON** | Optional; works cleanly with neutral cluster handoff |
| **Curve Speed Controller** | **ON** *(optional)* | Slows smoothly ahead of tight ramps/curves |

---

## Closed-Loop Simulation Benchmark (`tools/aviator/calibrate_nextgen.py --sim`)

Verified at 100 Hz against Drive 3's calibrated EPS plant (`L = 0.12 s, tau = 0.28 s`), legacy high-dead-time plant (`L = 0.34 s, tau = 0.10 s`), a `0.20 Hz` straightaway ping-pong model (Drive 2 Seg #4), and a 9-corner robustness matrix (`±120 ms` delay × `±25%` gain) with a bit-exact `ford.h` Panda safety mirror:

| Scenario | Baseline (`stable`) | Next-Gen (`AviatorNextGenLateral`) | Panda Violations |
| --- | --- | --- | --- |
| **City 35 mph Turn (20% understeer)** | `83.5%` track · `450 ms` lag | **`94.4%` track · `350 ms` lag (`320 ms` w/ `c3`)** · `0.0%` ovr | **`0`** |
| **Highway 70 mph Sweeper (8% understeer)** | `93.3%` track · `430 ms` lag | **`98.6%` track · `290 ms` lag** · `0.2%` ovr | **`0`** |
| **S-Curve Chicane 45 mph** | `85.7%` track · `490 ms` lag | **`94.3%` track · `350 ms` lag** · `0.0%` ovr | **`0`** |
| **45 mph `0.20 Hz` Ping-Pong Stress** | `69.97 cm` RMS / `131.5 cm` peak | **`33.71 cm` RMS (`-52%`) / `60.8 cm` peak (`-54%`)** | **`0`** |
| **9-Corner Robustness (`±120 ms` × `±25%`)** | — | **`99.9–101.2%` nominal**, zero divergence across all 9 corners | **`0`** |

---

## On-Device 5-Model GPU Benchmark (Real CD6 Footage)

Benchmarked all 5 small Cheddar & Vega models directly on `cuatro` (QCOM GPU) across 4 real Aviator clips (`1,280` frames: city straight, city curves, 60 mph highway curves, 70 mph highway straight; `+0.998 / +0.999` validation correlation against live `rlog.zst`):

| Rank | Model | Ver | GPU Med / P95 | City Str `kJit` | Hwy Str `kJit` / `PP 0.2Hz` / `Bias` | Long `aJit` | Takeaway |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **#1** | **Polaris Vega** | v15 | **46.8 / 50.6 ms** | **0.00073** | **0.00035** / **0.000047** / **-0.4 cm** | 0.108 | **Best overall** — fastest, smoothest steering, centered |
| **#2** | **Smoked Cheddar** | v16 | 48.8 / 53.9 ms | 0.00088 | 0.00055 / 0.000065 / +5.1 cm | **0.085** | **Best Cheddar** — smoothest OP-longitudinal |
| **#3** | **Polaris Vega 2** | v15 | **46.8** / 51.2 ms | 0.00082 | 0.00038 / **0.000047** / **-0.4 cm** | 0.110 | `+36%` more `0.20 Hz` ping-pong on highway curves |
| **#4** | **Crumbly Cheddar** | v16 | 49.4 / 54.5 ms | 0.00095 | 0.00058 / 0.000066 / +5.1 cm | 0.095 | Highest city `0.20 Hz` ping-pong energy |
| **#5** | **Cheddar** *(shipped)* | v16 | 51.0 / 55.3 ms | 0.00102 | 0.00049 / 0.000059 / +5.1 cm | 0.128 | Slowest GPU & noisiest steering/longitudinal |

---

## Development & Verification

Dependencies are included as ordinary source folders (no recursive submodule checkout needed):

```bash
# Run AviatorPilot & hardware telemetry unit tests
PYTHONPATH=.:opendbc_repo python3 -m unittest \
  openpilot.starpilot.tests.test_aviator_autotune \
  openpilot.starpilot.tests.test_aviator_control \
  openpilot.starpilot.tests.test_aviator_review \
  openpilot.starpilot.tests.test_aviator_nextgen \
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
