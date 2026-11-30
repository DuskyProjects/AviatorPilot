# AviatorPilot

[![Branch](https://img.shields.io/badge/branch-stable-blue)](https://github.com/DuskyProjects/AviatorPilot/tree/stable)
[![Last Commit](https://img.shields.io/github/last-commit/DuskyProjects/AviatorPilot)](https://github.com/DuskyProjects/AviatorPilot)
[![Platform](https://img.shields.io/badge/platform-Lincoln_Aviator_CD6_(U611)-1f4b99)](https://github.com/DuskyProjects/AviatorPilot)
[![Hardware](https://img.shields.io/badge/hardware-comma_four_(mici)-black)](https://comma.ai)

**AviatorPilot** is a dedicated **Lincoln Aviator (CD6 / U611)** openpilot fork combining the best of **StarPilot** (Galaxy companion app, Lane Centering 2.0, StarPilot angle controller, Polaris Vega / Cheddar models) and **BluePilot 7.1** (CD6 Delphi MRR radar hold, highway following smoother, per-line cluster HUD) with custom system-identified lateral, longitudinal, and Panda safety engineering built and road-tested specifically on a **2020 Lincoln Aviator Reserve AWD** (3.0L TT V6, 10R60, Classic CAN, Q3 harness, comma four).

> **Install URL (comma four):** `installer.comma.ai/DuskyProjects/AviatorPilot/stable`

---

## Safety Philosophy

AviatorPilot operates strictly over Ford's standard **`0x3D3` Lane Centering Assist (LCA)** interface and standard **`0x186` ACC** longitudinal interface. It **never** flashes car EPS firmware, never uses ParkAid/APA steering, never touches Emergency Steering Assist (ESA), and never bypasses Panda safety checks — instead it *tightens* Panda safety with native `0x07E` pinion checksum validation and cadence-scaled 100 Hz rate limits.

---

## What's Inside AviatorPilot

### 1. Dedicated `LINCOLN_AVIATOR_MK2` Platform & Classic CAN Telemetry
- **True CD6/U611 vehicle geometry:** Separated from `FORD_EXPLORER_MK6` with real Aviator specs (`2220 kg` base / `2356 kg` loaded, `3.025 m` wheelbase, `16.8` steer ratio, `0.48` CoG) and `LB5T-14F397` + `5LM` VIN disambiguation.
- **Classic CAN EPS & chassis telemetry:** Added DBC & `CarState` parsing for `0x417 TrailerAid_Data2` (`LatCtlSte_D_Stat`, `LatCtlLim_D_Stat`), `0x41E BrakeSysFeatures_3` (`SelDrvMdeChassis2_D_Rq`), and `0x082 EPAS_INFO` (`SteMdule_I_Est` with `0xFFF` startup sentinel filtering).
- **Upstream Classic CAN bugfixes:** Fixed Classic CAN `0x3D3` curvature handoff byte offsets (`payload[0]/[1]` instead of CAN-FD `[2]/[3]`) in `bluepilot.py`, declared `IPMA_Data` at `1 Hz` on the camera parser, and kept neutral `0x3CA` clean.

### 2. True 100 Hz `0x3D3` Steering & Native Panda Safety Hardening
- **100 Hz `0x3D3` (`STEER_STEP = 1`, 10 ms):** Matches Nexteer T3T6 `MM074A` cadence with matched `1/5` rate limits in `ford.h` (`FORD_LIMITS_100HZ` / `FORD_PATH_ANGLE_LIMITS_100HZ`) — road-measured **~22 ms lower `LiveDelay`** across 362,000+ frames with zero faults.
- **Native Panda `0x07E` pinion checksum enforcement:** Solved Nexteer T3T6 `StePinAn_No_Cs` (`~(byte0 + byte1 + cnt) & 0xFF`, 100% verified on live rlogs) and enforced it in `ford.h` for `LINCOLN_AVIATOR_MK2`.
- **Stock IPMA-matched `0x3D3` shaping:** Dynamic `LatCtlRng_L_Max` (`12–60 m`) and dynamic `LatCtlRampType_D_Rq` (`1 = Medium` on steady straights `>= 34 mph` and Slippery mode, `2 = Fast` in curves/Excite mode, `3 = Immediate` for 0.5 s after recovery).
- **Nexteer EPS protection:** Closed-loop `0x417 RampOut` recovery, `SteerReactnLimr` opposing-torque ROC cap, `0x41E` Lincoln drive-mode adaptation (Conserve / Normal / Excite / Slippery), and `0x082` motor-current guard.

### 3. System-ID Lateral Control Stack (`R² = 0.960` on 64 Min of Real Aviator Logs)
Fitted FOPDT dynamics on real 2020 Aviator drives: **`0.400 s`** effective delay on highway (`L = 280 ms`, `tau = 120 ms`) and **`0.460 s`** in city (`L = 380 ms`, `tau = 80 ms`).
- **Calibrated `steerActuatorDelay = 0.24 s`:** Initializes `lagd` right at `0.44 s` from frame 1.
- **`AviatorLeadConditioner`:** Bounded discrete phase-lead filter (`tau_lead = 0.11 s`, `tau_pole = 0.03 s`, strictly clamped to `±0.0005 rad/m`) replacing the 50 ms lag conditioner — adds **`+9.3°` phase margin at `0.20 Hz`** (`+22.6°` at `0.50 Hz`) and trims **`~80 ms`** of curve-entry lag with `0%` overshoot.
- **`AviatorCurvatureMicroTrim`:** O(1) ring-buffered, delay-aligned closed-loop curve trim (`|kappa| >= 0.0008`, `v >= 11 m/s`) strictly capped at `min(0.00035 rad/m, 8% of |kappa|)`, leaking smoothly to zero on straights so it never excites straight-line ping-pong.
- **64-min slip-corrected 3-point curvature gain curve** (`[0.0007, 0.0025, 0.006]` -> `mid = 1.28 / 1.08`, `high = 1.48 / 1.12`): Calm on straights, accurate through gentle/highway sweepers, and strong enough to finish sharp turns without EPS roll-off.
- **Zero-waste 100 Hz `card` loop:** `BluePilotInputs` caches `FrameInputs` across idle 100 Hz ticks between 20 Hz `modelV2` updates (~5× less deserialization/allocation work in `card`) while still checking staleness every 10 ms.

### 4. Live Online Auto-Tuner (`AviatorAngleAutoTuner`)
- Wired directly into Galaxy's **`Use StarPilot Auto Learn`** toggle with atomic `commit_exact` CAS persistence on `card`'s background `params_thread` (`120 s` persist throttle, max 1 key/cycle, exact Galaxy UI slider grids — manual edits in Galaxy always win with a 60 s grace period).
- Decimated to 20 Hz with sub-frame dirty-flag anti-windup latching and O(1) delay lookup.
- Continuously tunes the 4 Ford angle feel sliders (`FordLowSpeedFactor_ang`, `FordHighSpeedFactor_ang`, `FordHighSpeedDampening_ang`, `lane_change_factor_high_ang`) **plus** `LaneCenteringStrength` — automatically backing off `-5%` on `0.20 Hz` lane ping-pong (`±8 cm`, `14 s` window, `1.5 s` dashed-line dropout grace) and nudging `+3%` on sustained one-side drift.

### 5. OP-Longitudinal & BluePilot 7.1 Cherry-Picks
- **3.0L TT V6 / 10R60 tuning:** Speed-scheduled `kiV = [0.35, 0.55]` (`10..25 m/s` — soft stop-and-go, crisp highway hills/passes), `-2.0 m/s³` mild-braking jerk limit, and split `-0.12 / -0.14 / -0.06 m/s²` brake pre-charge/decel with an uphill `stopping` standstill-hold guard (`99%` braking accuracy on Drive 1).
- **BluePilot 7.1 CD6 Delphi MRR radar hold:** Holds `radarUnavailableTemporary` for 33 frames (~1 s) after `Reverse -> Drive` scan-index un-freeze to prevent false radar/comm glitches.
- **BluePilot 7.1 highway following smoother:** Above 50 mph (releases below 45 mph), classifies highway leads as gaining/pacing/trailing to prevent gas-brake rubber-banding and gently ramps initial braking (`0.10 m/s³`) unless `TTC <= 8 s`, headway `<= 0.5 s`, or FCW/AEB is active (while preserving downhill braking).
- **BluePilot 7.1 Lincoln cluster HUD:** Clears bus-2 stock IPMA `TjaWarn_D_Rq` and `TjaMsgTxt_D_Dsply` nags on `ACCDATA_3`, adds audible FCW alerts (`FcwAudioWarn_B_Rq = 1`), and renders left/right lane lines independently (`Suppress` when a single line drops) on `IPMA_Data`.

---

## Recommended Settings (Galaxy)

| Setting | Recommended Value | Notes |
| --- | --- | --- |
| **Driving Model** | **Polaris Vega (v15)** | #1 in on-device 5-model GPU benchmark (see below) |
| **Ford Lateral Controller** | **StarPilot Controller (`3`)** | Runs `StarPilotFordController` + Aviator stack |
| **Use Pinion Angle Curvature** | **ON (`True`)** | Eliminates factory RCM yaw sensor zero bias (`+0.45°/s`) |
| **Use StarPilot Auto Learn** | **ON (`ForceAutoTuneOff = False`)** | Enables live `AviatorAngleAutoTuner` |
| **Lane Centering** | **ON (`True`)** | Keep **Strength at `80%` (`1.20`)**, E2E Authority `35%`, Offset `0.0` |
| **Angle Feel Sliders** | **`1.0 / 1.0 / 0.95 / 1.0`** | Clean baseline; Auto Learn adapts live |
| **Openpilot Longitudinal + LongPitch** | **ON** | Uses Aviator `kiV [0.35, 0.55]` + BP highway following |
| **Always On Lateral** | **ON** | Optional; works cleanly with neutral cluster handoff |
| **Curve Speed Controller** | **ON** *(optional)* | Slows smoothly ahead of tight ramps/curves |

---

## On-Device 5-Model GPU Benchmark (Real 2020 Aviator Footage)

Benchmarked all 5 small Cheddar & Vega models directly on `cuatro` (QCOM GPU) across 4 real Aviator clips (`1,280` frames: city straight, city curves, 60 mph highway curves, 70 mph highway straight; `+0.998 / +0.999` validation correlation against live `rlog.zst`):

| Rank | Model | Ver | GPU Med / P95 | City Str `kJit` | Hwy Str `kJit` / `PP 0.2Hz` / `Bias` | Long `aJit` | Takeaway |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **#1** | **Polaris Vega** | v15 | **46.8 / 50.6 ms** | **0.00073** | **0.00035** / **0.000047** / **-0.4 cm** | 0.108 | **Best overall** — fastest, smoothest steering, centered |
| **#2** | **Smoked Cheddar** | v16 | 48.8 / 53.9 ms | 0.00088 | 0.00055 / 0.000065 / +5.1 cm | **0.085** | **Best Cheddar** — smoothest OP-longitudinal |
| **#3** | **Polaris Vega 2** | v15 | **46.8** / 51.2 ms | 0.00082 | 0.00038 / **0.000047** / **-0.4 cm** | 0.110 | `+36%` more `0.20 Hz` ping-pong on highway curves |
| **#4** | **Crumbly Cheddar** | v16 | 49.4 / 54.5 ms | 0.00095 | 0.00058 / 0.000066 / +5.1 cm | 0.095 | Highest city `0.20 Hz` ping-pong energy |
| **#5** | **Cheddar** *(shipped)* | v16 | 51.0 / 55.3 ms | 0.00102 | 0.00049 / 0.000059 / +5.1 cm | 0.128 | Slowest GPU & noisiest steering/longitudinal |

---

## Verification & Testing

- **Road-tested on a 2020 Lincoln Aviator Reserve AWD (comma four):** `362,000+` 100 Hz `0x3D3` frames across 64 minutes of city and 72 mph highway driving with **`0` steering faults** and **`0` Panda faults**.
- **On-device unit tests:** `29/29` passing in `openpilot/starpilot/tests/test_aviator_autotune.py` and `openpilot/starpilot/tests/test_aviator_control.py` (auto-tuner, `0.20 Hz` ping-pong with dashed-line dropouts, phase-lead, micro-trim, 20 Hz `FrameInputs` cache, 33-frame Delphi MRR hold, and Lincoln cluster HUD).
- **Panda & safety builds:** Compiled clean ARM Cortex-M7 (`panda_h7.bin.signed`) and Cortex-M4 (`panda.bin.signed`) binaries with `-Wall -Wextra -Wstrict-prototypes -Werror` and verified C `libsafety` with `-fsanitize=undefined` plus live 2020 Aviator `rlog` replay.

---

## Development

Dependencies are included as ordinary source folders (no recursive submodule checkout needed):

```bash
# Run AviatorPilot unit tests
PYTHONPATH=. python3 -m unittest \
  openpilot.starpilot.tests.test_aviator_autotune \
  openpilot.starpilot.tests.test_aviator_control -v

# Build Panda firmware only on-device (safe alongside live UI)
scons -j2 panda/board/obj/panda_h7.bin.signed panda/board/obj/version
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
