# AviatorPilot

[![Branch](https://img.shields.io/badge/branch-stable-blue)](https://github.com/DuskyProjects/AviatorPilot/tree/stable)
[![Last Commit](https://img.shields.io/github/last-commit/DuskyProjects/AviatorPilot)](https://github.com/DuskyProjects/AviatorPilot)
[![Platform](https://img.shields.io/badge/platform-Ford_Explorer_&_Lincoln_Aviator_(CD6)-1f4b99)](https://github.com/DuskyProjects/AviatorPilot)
[![Hardware](https://img.shields.io/badge/hardware-comma_four_(mici)-black)](https://comma.ai)

**AviatorPilot** is a purpose-built openpilot fork for the **Ford CD6 platform — 2020–24 Lincoln Aviator (MK2 / U611) and 2020–24 Ford Explorer (MK6 / U625)**. Built on **StarPilot `7.0.3`** (`openpilot 0.11.3`) and **BluePilot `7.1`**, it adds true 100 Hz lateral steering, closed-loop Next-Gen EPS control, CD6-calibrated longitudinal and stopping behavior, native `comma four` reliability fixes, and a live auto-tuner with Galaxy drive analytics.

> **Install URL (comma four):** `installer.comma.ai/DuskyProjects/AviatorPilot/stable`

---

## Supported Vehicles

The **2020–24 Lincoln Aviator** and **2020–24 Ford Explorer** share the Ford CD6 architecture, Nexteer T3T6 EPS, Delphi MRR radar, ABS, and `10R60` 10-speed transmission. AviatorPilot runs the full CD6 control stack on both while preserving each vehicle's physical specs and VIN identity:

| Subsystem | Lincoln Aviator MK2 (`LINCOLN_AVIATOR_MK2`) | Ford Explorer MK6 (`FORD_EXPLORER_MK6`) |
| --- | --- | --- |
| **EPS / ABS / Radar / Trans** | Nexteer T3T6 · `L1MC` ABS · Delphi MRR · `10R60` | Identical CD6 hardware |
| **Steering Geometry** | `3.025 m` wheelbase · `16.8` ratio · `slip = -0.0005545` | Identical CD6 geometry |
| **Curb Weight (`mass`)** | **`2220 kg`** | **`2050 kg`** |
| **Weight Balance (`centerToFront`)** | **`0.48`** | **`0.44`** |
| **VIN & Panda Pinion Index** | `5LM*` VIN · index **`13`** | Non-`5LM` (`1FM*`) VIN · index **`5`** |

*Non-CD6 Ford models remain unchanged at upstream StarPilot / BluePilot behavior.*

---

## Measured Improvements vs. Stock StarPilot + BluePilot

Measured from real on-road `rlog.zst` telemetry on the same 2020 Lincoln Aviator Reserve AWD + comma four (`mici`) — **Stock StarPilot `0.11.3` + BluePilot Curvature** vs. **AviatorPilot**:

| Metric | Stock StarPilot + BluePilot | AviatorPilot | Change |
| --- | --- | --- | --- |
| **`0x3D3` Lateral Command Rate** | `20 Hz` (50 ms) | **`100 Hz` (10 ms)** | **`+400%` (`5x` faster)** |
| **Measured Steering Delay (`lateralDelay`)** | `0.420 s` | **`0.386 s`** | **`-8.1%` (`-34 ms`)** |
| **Driver Steering Overrides** | `8.3%` | **`6.7%`** | **`-19.3%`** |
| **Sharp-Curve Authority (`>= 4.0/km`)** | `60.7%` | **`71.7%–73.9%`** | **`+18.2% to +21.8%`** |
| **Medium-Curve Error (`1.5–4.0/km` RMSE)** | `0.501 /km` | **`0.446 /km`** | **`-11.0%`** |
| **Gentle-Curve Error (`0.5–1.5/km` MAE / RMSE)** | `0.176 / 0.245 /km` | **`0.156 / 0.233 /km`** | **`-11.5%` / `-5.3%`** |
| **Straightaway Lane Error (`>= 30 mph`, mean `|offset|`)** | `11.60 cm` | **`9.41–10.31 cm`** | **`-11.1% to -18.9%`** |
| **Straightaway Ping-Pong (`>= 8 cm` reversals/hr)** | `13.2 /hr` | **`8.4 /hr`** | **`-36.4%`** |
| **Stopped-Lead Distance (median / mean / max)** | `5.47 m / 7.17 m / 15.58 m` | **`3.71 m` med / `4.40–4.76 m` mean** | **`-32.2%` med / `-38.6%` mean** |
| **Hard Braking Spikes (`< -2.5 m/s²`)** | `7.2 /hr` (`-3.86` peak) | **`4.1 /hr` (`-3.41` peak)** | **`-43.1%` / `-11.7%` peak** |
| **Steer / Panda Safety Faults** | `0 / 0` | **`0 / 0`** | **Zero faults** |

---

## Core Features

### Lateral Control & Panda Safety (100 Hz CD6 Stack)
- **True 100 Hz `0x3D3` Steering (`STEER_STEP = 1`):** Matches Ford's native 100 Hz IPMA cadence with cadence-scaled `ford.h` rate limits and native Panda `0x07E` pinion checksum validation (`StePinAn_No_Cs`).
- **Calibrated CD6 Gain Curve & Low-Speed `v_eff` Floor:** Plant-calibrated 3-point curve gain (`mid: 1.20/1.05`, `high: 1.34/1.08`) paired with a low-speed effective speed floor below `32 mph` (`14.5 m/s`) — sharp city turns without `30–45 mph` inside-corner oversteer.
- **Next-Gen Lateral Control (`aviator_nextgen_control.py`):**
  - **Filtered Smith Predictor:** Closed-loop 100 Hz `0x07E` pinion feedback wrapped around a speed-scheduled FOPDT EPS model (`tau_r = 0.36 s`) with post-ROC anti-windup and `0%` authority on straights.
  - **Differential `modelV2` Curve Preview:** Feeds only upcoming curvature delta (`entry = 0.58`, `exit = 0.38`, `±0.00055 rad/m`) without attenuating lane centering.
  - **Multi-Channel `0x3D3` `c3` Clothoid Feedforward:** Spatial curvature rate (`dκ/dx`) bounded inside a CD6-only 100 Hz Panda envelope (`±0.00040 1/m²`, `40 CAN/10ms` ROC).
  - **Road-Curvature-Aware `0.20 Hz` Ping-Pong Damper:** Attenuates straightaway lane hunting (`-45%` AC + `+0.16 s` phase lead) while leaving road crown and genuine curves untouched.
- **Nexteer EPS Protection & Handoff:** Proactive `300 ms` mode-0 post-press handoff blip (clears Nexteer post-override attenuation on straight release), `0x417` closed-loop `RampOut` recovery, `SteerReactnLimr` opposing-torque ROC cap, `0x41E` drive-mode adaptation, and `0x082` motor-current guard.

### Longitudinal Control, Radar & Cluster HUD
- **16.67 Hz Delphi MRR Radar:** Publishes both short+long scan pairs `(0, 1)` and `(2, 3)` instead of discarding Scans `0` & `1`, doubling radar update rate (`8.35 Hz → 16.67 Hz`) and halving radar latency (`120 ms → 60 ms`) across all Delphi MRR Ford vehicles.
- **Kinematic `ForceStops` Distance Braking (`existing_brake=True`):** Uses StarPilot's `distance_control` (`0.5 m` stop reserve, accounting for delivered deceleration during brake delay) across stop lights and vision-only stopped cars — no premature `6 m` early slams.
- **Mass-Scaled Gentle Curve Slowdown:** Automatically scales StarPilot `7.0.3`'s E2E curve-slowdown threshold from `2.80 m/s²` (`<= 1,650 kg`) smoothly down to `1.95 m/s²` (`>= 2,150 kg`) so heavy SUVs and trucks ease cleanly into tight curves.
- **Fail-Safe Radar Stopped-Lead Pull-Up:** When closing gently (`< 11 mph`) behind a radar-confirmed centered stopped car (`3.8–12 m`), lets radar `lead0` MPC finish the pull-up cleanly to `~3.4 m` while preserving hard E2E emergency braking (`<= -1.8 m/s²`) and full E2E control on vision-only leads.
- **CD6 `10R60` Smooth Braking & Creep:** `kiV = 0.35` across `0–49 mph` (ramping gently to `0.48` above `50 mph`), gentle `-0.20 m/s²` rolling creep below `4.5 mph`, split brake pre-charge/decel/release (`-0.18 / -0.22 / -0.08 m/s²`), and `AccStopStat_B_Rq` + `-0.60 m/s²` standstill hold gated strictly to `< 0.3 m/s` (`0.7 mph`) or standstill.
- **BluePilot 7.1 Integrations:** 33-frame Delphi MRR radar-unfreeze hold (`Reverse → Drive`), `> 50 mph` highway following smoother, cleared bus-2 IPMA TJA nags, audible FCW alerts, and independent per-line lane rendering on the instrument cluster.

### Universal Self-Calibration, Auto-Tuner & `comma four` Reliability
- **Universal Auto-Mount & Radar Geometry Learner (`mount_calibration.py`):** Automatically learns each installation's true `RADAR_TO_CAMERA` distance (`[1.2, 2.5] m`), radar-to-camera lateral offset + horizontal yaw (`±0.25 m`, `±1.4°`), and disengaged straight-road lateral camera mount offset (`±12 cm`, zero feedback loop) — persisted atomically and auto-reset on vehicle/VIN or remount detection.
- **Live Online Auto-Tuner (`AviatorAngleAutoTuner`):** Integrates with Galaxy's **`Use StarPilot Auto Learn`** toggle using background atomic CAS persistence (`120 s` throttle, `60 s` manual-edit grace). Adapts all 4 angle feel sliders (`FordLowSpeedFactor_ang` gated to `>= 28 mph`) plus `LaneCenteringStrength` (straight-only `<= 0.0008 /m`, `70%` safe floor).
- **Galaxy `Your Steering` Dashboard:** Parked-only cached `rlog.zst` analytics with drive-to-drive comparison, live 5-slider tuning, gap-free contiguous curvature & lane-offset plots (`<= 1200 ms` spacing), and an auto-tune activity timeline.
- **`comma four` Reliability:** Non-blocking `ThermalTelemetry` & `PowerTelemetry` daemon workers in `hardwared` (cuts max `deviceState` dt from `4.6 s` to `0.80 s` and `commIssue` drops by `82%`) plus a zero-allocation pure-scalar 100 Hz `card` hot path (`p99 = 16.4 ms`, `max = 24.6 ms`).

---

## Recommended Galaxy Settings

| Setting | Recommended Value | Notes |
| --- | --- | --- |
| **Driving Model** | **Polaris Vega 2 (`v15`)** | #1 overall in on-device GPU benchmark |
| **Ford Lateral Controller** | **StarPilot Controller (`3`)** | Runs 100 Hz Next-Gen CD6 stack |
| **Use Pinion Angle Curvature** | **ON (`True`)** | Eliminates factory RCM yaw zero bias |
| **Use StarPilot Auto Learn** | **ON (`ForceAutoTuneOff = False`)** | Live auto-tuning + Galaxy Activity feed |
| **Lane Centering** | **ON (`True`)** | Baseline **Strength `80%` (`1.20`)**, E2E Authority `35%`, Offset `0.0` |
| **Angle Feel Sliders** | **`1.0 / 1.0 / 1.0 / 1.0`** | Plant-calibrated CD6 baseline |
| **Openpilot Longitudinal + LongPitch** | **ON** | CD6 `10R60` tune + highway following smoother |
| **Force Stops (`ForceStops`)** | **ON (`Offset = 0 ft`)** | Kinematic distance braking (`0.5 m` reserve); tweak `±2–6 ft` to taste |
| **Always On Lateral / Curve Speed** | **ON** *(optional)* | Clean neutral cluster handoff & smooth curve entry |

---

## Benchmarks

### On-Device Adreno GPU Model Benchmark (935 Real CD6 Frames)
Tested across stop-light, stopped-car, 39 mph corner, and 69 mph highway HEVC clips on `comma four`:

| Rank | Model (`Ver`) | GPU Med / P95 | Stop-Light `mX` / `aMean` | Stopped-Car Gap / `aMean` | Corner `kJit` / `RMS15` | Hwy `kJit` / `Bias5` / `aJit` |
| --- | --- | --- | --- | --- | --- | --- |
| **#1** | **Polaris Vega 2** (`v15`) | **46.8 / 50.8 ms** | **13.6 m** / **-0.57** | **5.16 m** / -0.90 | **0.00119** / **17.3 cm** | **0.00036** / **+2.1 cm** / 0.04 |
| **#2** | **Polaris Vega** (`v15`) | 47.2 / 51.5 ms | 13.6 m / -0.77 | 5.16 m / -1.06 | 0.00121 / 17.3 cm | 0.00036 / +2.1 cm / 0.05 |
| **#3** | **TSF Do Over** (`v15`) | **45.7 / 49.8 ms** | 13.6 m / -0.64 | 5.16 m / **-0.75** | 0.00162 / 17.3 cm | 0.00043 / +2.1 cm / **0.03** |
| **#4** | **Smoked Cheddar** (`v16`) | 49.3 / 54.3 ms | 11.8 m / -0.77 | 6.01 m / -0.95 | 0.00133 / 18.5 cm | 0.00039 / +4.1 cm / 0.05 |
| **#5** | **Crumbly Cheddar** *(shipped `v16`)* | 49.7 / 54.5 ms | 11.8 m / -0.80 | 6.01 m / -0.96 | 0.00142 / 18.5 cm | 0.00041 / +4.1 cm / 0.06 |
| **#6** | **Cheddar** (`v16`) | 49.7 / 54.4 ms | 11.8 m / -0.83 | 6.30 m / -0.87 | 0.00190 / 19.1 cm | 0.00048 / +4.6 cm / 0.09 |
| **#7** | **CH Driving** (`v16`) | 52.4 / 57.2 ms | 11.8 m / -0.81 | 6.30 m / -0.84 | 0.00185 / 19.1 cm | 0.00047 / +4.6 cm / 0.12 |

### 100 Hz Closed-Loop Simulator (`tools/aviator/calibrate_nextgen.py --sim`)
Verified against the calibrated CD6 FOPDT EPS plant + bit-exact `ford.h` Panda safety mirror:

| Scenario | Baseline | Next-Gen CD6 | Panda Violations |
| --- | --- | --- | --- |
| **City 35 mph Turn (20% understeer)** | `83.5%` · `0.768/km` · `450 ms` | **`94.3%` · `0.549/km` (`0.533` w/ `c3`) · `350 ms` (`330 ms` w/ `c3`)** · `0.0%` ovr | **`0`** |
| **Highway 70 mph Sweeper (8% understeer)** | `93.3%` · `0.276/km` · `430 ms` | **`98.6%` · `0.211/km` · `300 ms`** · `0.2%` ovr | **`0`** |
| **S-Curve Chicane 45 mph** | `85.7%` · `0.551/km` · `490 ms` | **`94.3%` · `0.438/km` · `350 ms`** · `0.0%` ovr | **`0`** |
| **45 mph `0.20 Hz` Ping-Pong Stress** | `69.97 cm` RMS / `131.5 cm` peak | **`33.71 cm` RMS (`-51.8%`) / `60.8 cm` peak (`-53.8%`)** | **`0`** |

---

## Safety Philosophy

AviatorPilot operates strictly over Ford's standard **`0x3D3` Lane Centering Assist (LCA)** and **`0x186` ACC** interfaces. It never flashes EPS firmware, never uses ParkAid/APA or Emergency Steering Assist, and never relaxes Panda safety — instead tightening Panda enforcement with `0x07E` pinion checksums and cadence-scaled 100 Hz CD6 rate limits.

---

## Development & Verification

```bash
# Run AviatorPilot, mount calibration, ForceStop & hardware telemetry unit tests
PYTHONPATH=.:opendbc_repo python3 -m unittest \
  openpilot.starpilot.tests.test_aviator_autotune \
  openpilot.starpilot.tests.test_aviator_control \
  openpilot.starpilot.tests.test_aviator_review \
  openpilot.starpilot.tests.test_aviator_nextgen \
  openpilot.starpilot.lateral.tests.test_mount_calibration \
  openpilot.starpilot.longitudinal.tests.test_force_stop \
  openpilot.starpilot.longitudinal.tests.test_force_stop_braking \
  openpilot.system.hardware.tests.test_thermal_telemetry \
  openpilot.system.hardware.tests.test_power_telemetry -v

# Run 100 Hz closed-loop simulator & 9-corner robustness check
python3 tools/aviator/calibrate_nextgen.py --sim

# Build Panda firmware on-device
scons -u -j2 panda/board/obj/panda_h7.bin.signed panda/board/obj/version
```

---

## Lineage, Credits & Third-Party Notices

* **[openpilot](https://comma.ai/openpilot)** by comma.ai — core driving, perception, safety, and Panda foundation.
* **[StarPilot](https://github.com/StarPilotHQ/StarPilot)** by firestar5683 and contributors — fork base, Galaxy companion app, Lane Centering 2.0, StarPilot Ford angle controller, and model runner.
* **[BluePilot](https://github.com/BluePilotDev/bluepilot)** (`bp-7.0` / `bp-7.1` / `bp-dev`) principally developed by [Alan Polk](https://github.com/alan-polk) and BluePilot contributors — Ford lateral control library (`bluepilot_lateral`), Delphi MRR radar freeze hold, highway following smoother, and Ford cluster HUD.
* **[sunnypilot](https://github.com/sunnypilot/sunnypilot)** — HKG angle steering and shared openpilot adaptations.

Upstream contributors do not maintain or endorse AviatorPilot; please direct questions and issues for this fork to [DuskyProjects/AviatorPilot](https://github.com/DuskyProjects/AviatorPilot). See [CREDITS.md](CREDITS.md) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for full provenance and third-party license notices (including Apache 2.0 Material Design Icons in `LICENSE-MDI`, MIT, and applicable upstream notices).

> This project retains upstream components from Haibin Wen and SUNNYPILOT LLC subject to the notices preserved in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
