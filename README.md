# AviatorPilot

[![Branch](https://img.shields.io/badge/branch-stable-blue)](https://github.com/DuskyProjects/AviatorPilot/tree/stable)
[![Last Commit](https://img.shields.io/github/last-commit/DuskyProjects/AviatorPilot)](https://github.com/DuskyProjects/AviatorPilot)
[![Base](https://img.shields.io/badge/base-StarPilot_7.1.0_%2B_BluePilot_7.1-1f4b99)](https://github.com/DuskyProjects/AviatorPilot)
[![AGNOS](https://img.shields.io/badge/AGNOS-20.8.3-0f766e)](https://github.com/DuskyProjects/AviatorPilot)
[![Hardware](https://img.shields.io/badge/hardware-comma_3_%7C_3X_%7C_four-black)](https://comma.ai)

**AviatorPilot** is a daily-driver-focused openpilot fork built directly on **[StarPilot `7.1.0`](https://github.com/StarPilotHQ/StarPilot)** (`openpilot 0.11.3`, `AGNOS 20.8.3`) and **[BluePilot `7.1`](https://github.com/BluePilotDev/bluepilot)**.

> ### Quick Install (Custom Software URL)
> ```
> dusknoir.net/install
> ```
> Enter this all-lowercase URL under **Custom Software** during setup on a comma 3, 3X, or four. StarPilot's bundled **Polaris Vega 2** driving model comes ready out of the box (and can be switched anytime in settings).

---

## Why AviatorPilot Exists

AviatorPilot started on a **2020 Lincoln Aviator** to solve everyday driving annoyances that made a great car feel rough around the edges — sluggish curve turn-in, straightaway lane ping-pong, choppy braking and rough 10-speed gas launches, crooked factory yaw sensors, and false warning chimes.

Instead of guessing at slider values, every fix was measured against real driving logs and closed-loop replays. As other Ford and Lincoln drivers — including **Mustang Mach-E** and **F-150 Lightning** owners — began driving AviatorPilot and sending anonymized **Give Feedback** logs, those data-backed calibrations grew into a unified Ford/Lincoln steering controller covering **all 15 angle-steering Ford & Lincoln models**, while the lane-centering, braking, curve-slowdown, and daily comfort improvements apply to **every car openpilot and StarPilot support**.

---

## What Comes from Upstream vs. What AviatorPilot Adds

AviatorPilot stands on the shoulders of open-source work from comma.ai, StarPilot, BluePilot, and sunnypilot. To be completely fair about credit:

| Project | What It Provides |
| --- | --- |
| **[openpilot](https://comma.ai/openpilot)** *(comma.ai)* | Core driving models, perception, longitudinal MPC, Panda safety enforcement, hardware support, and vehicle ports. |
| **[StarPilot](https://github.com/StarPilotHQ/StarPilot)** *(firestar5683 & contributors)* | Fork foundation (`7.1.0` + `AGNOS 20.8.3`), Galaxy web companion, Lane Centering 2.0, Curve Speed Controller, EnhancedStop, Always-On Lateral, StarPort, model runner, and bundled Polaris Vega 2 model. |
| **[BluePilot](https://github.com/BluePilotDev/bluepilot)** *(Alan Polk & contributors)* | Vendored `bluepilot-lateral` v0.2.1 Ford lateral library (kept pinned & unmodified), Ford Panda safety rules, Delphi MRR radar freeze hold, highway smoother, and BlueCruise cluster HUD foundations. |
| **[sunnypilot](https://github.com/sunnypilot/sunnypilot)** *(Haibin Wen & contributors)* | Shared upstream openpilot enhancements and Hyundai MRR35 / Ford BP-7.0 lineage retained via StarPilot. |
| **AviatorPilot** *(this fork)* | Unified **Stratosphere** Ford/Lincoln angle controller with road-calibrated steering models (`100 Hz` CD6, calibrated Mach-E & F-150/Lightning CAN-FD, cross-Ford recovery), platform-aligned live Auto-Tune, `PlantSysId v2` feedback telemetry, Nexteer EPS health guards, anti-ping-pong lane-centering & curb/narrow-lane upgrades, calm manual-turn & symmetric curve-slowdown logic, smoother braking & 10-speed Ford launches, yaw-drift zeroing, and daily-driver polish. |

---

## What AviatorPilot Improves

### For Every Supported Car *(Ford, GM, Toyota, Hyundai/Kia, Honda, VW, Nissan, Subaru, Tesla, Volvo & more)*

- **Steadier Lane Centering (Dead-Center Tracking, Exit Gores, Narrow & Unmarked Roads):**
  - Eliminates right/left steady drift and dampens closing speed as the car approaches lane center so it stops ping-ponging on straightaways (**`+2.2 cm` / `0.9 in` mean** across a 41-minute real drive, **`+0.2 cm`** on suburban roads; up to **72–88% less** sustained sway under road crown while keeping **94.5%** of real-curve authority).
  - **Exit-Ramp Gore Anchoring:** When one lane line peels outward across a wide freeway exit gore, locks onto the continuing lane line across near, mid, and far lookahead from entry all the way through exit instead of pulling toward the exit ramp (`+8.3 pts`, peak gore drift cut from `30.8 -> 18.6 cm` in closed-course testing).
  - Keeps centering active in **narrow local lanes** (`7.1–8.5 ft` / `2.15–2.60 m`) and **tight suburban curves** (`< 42 mph`) with bounded anti-encroachment authority so wide trucks and SUVs resist model bias, crown, and crosswind without crossing painted lines, and smoothly recovers away from unlined curbs when only one lane line is visible.
  - **Missing-Line Side Hold (LHD & RHD) & Smooth Intersection Dropout Recovery:** When lane paint disappears on a wide unmarked road, seeds bounded road-edge hold smoothly from learned dual-line trim so you stay centered on your side without drifting toward oncoming traffic; across brief `< 4 s` intersection line dropouts, fades steering trim gently (`1.25 s` decay) instead of snapping toward oncoming traffic and recalls learned crown/model bias once lines reappear.
  - Refuses to push toward uncertain or tight roadside curbs on the outside of real curves (verifying painted-road or measured-yaw curvature so straight curbed streets don't falsely clip centering) while decaying transient driveway/intersection curb clips smoothly instead of resetting trim.
- **Smoother Braking, Following & Red-Light Stops (EnhancedStop & E2E Full-Stop Preview):**
  - **Factory 1–2–3 Follow Distances:** Aggressive = 1 bar (`0.80–0.85 s`), Standard = 2 bars (`1.10–1.15 s`), Relaxed = 3 bars (`1.40–1.45 s`), with extra margin on vision-only vehicles.
  - **Smooth Everyday Stops, Early E2E Stop Preview & Full Urgent Braking:** Coasts gently when traffic eases slightly ahead instead of brake-stabbing, begins progressive braking earlier in Experimental Mode when the driving model predicts a full stop (offsetting hydraulic lag before late hard stops), and opens full braking power cleanly for stopped cars and highway cut-ins (`+3.4–4.1 m` extra stopped-lead gap in replay benchmarks, `0` false Chill-mode brakes).
  - Powered by StarPilot 7.1's **EnhancedStop** + AviatorPilot tuning: glides smoothly to `0.0 mph` at red lights and stop signs, holds safely if a lead car runs a red light, eliminates phantom braking under green construction signals, and holds a `10 s` gas override if you press through an early stop.
- **Calm Manual Turns & Realistic Speed-Limit-Aware Curve Slowdowns:**
  - Automatically pauses aggressive takeoff boosts during signaled turns below `27 mph` and tapers throttle smoothly (`45–80%`) when you turn the wheel manually, so the car never surges mid-turn.
  - **No More Crawling Through Suburban Bends:** Calibrated curve slowdown uses pure road geometry (**97.6%** left/right symmetry across 75 real segments, **0%** false dragging on normal pavement), never locks acceleration below the speed limit on gentle bends, respects realistic cornering speed floors so `45 mph` suburban curves never crawl down to `15–20 mph`, and still applies smooth progressive braking on genuinely tight hairpins and 90-degree corners (**−94%** mild-curve over-slowing and **−100%** hairpin crawl braking in full 41-minute Route 2f replay).
  - **Uncommanded Turn & Swerve Blocking:** Prevents the car from following a lead vehicle turning out of your lane OR swerving unblinkered around a slow in-lane car down to `3.4 mph` (using direction-specific post-turn grace so finishing a left turn never blinds protection against a sudden right swerve two car lengths later), with **`0`** false triggers across all `175` non-swerve proving runs and `137,938` logged frames while yielding immediately whenever you signal or steer.
- **Everyday Polish, AGNOS 20.8.3 Parity & Zero-SSH Feedback:**
  - Full **AGNOS 20.8.3** parity with StarPilot 7.1 (swap cleanly between forks without reflashing) with a custom winged **AviatorPilot** boot logo.
  - Restores bright, natural road-camera visibility on the onroad display (matching stock gamma lift).
  - Queues dashcam clips onroad and encodes them offroad (no onroad CPU spikes), running the full control stack in **`1.85 ms`** on `comma four` (`< 5.0 ms` real-time budget).
  - Includes one-tap, privacy-scrubbed **Give Feedback** in the web companion (`http://<device-ip>:8082` or via StarPort) with steering, `PlantSysId v2`, and longitudinal set-speed telemetry — no SSH required.

### Extra Upgrades for Ford & Lincoln Drivers *(All 15 Angle-Steering Models)*

See [docs/VEHICLE_COMPATIBILITY.md](docs/VEHICLE_COMPATIBILITY.md) for the exact per-model table.

- **Unified Stratosphere Steering Controller:** Replaces guesswork curvature tables with physics-calibrated steering models strictly inside factory Panda safety limits:
  - **Lincoln Aviator & Ford Explorer (`CD6`, 2020–24) — Road-Calibrated (`100 Hz`):** Matches factory camera steering rate within **`±2%`** (`11–72 mph`), cancels CD6's slow straightaway steering-rack lag continuously, uses critically-damped `C¹` 2nd-order S-curve turn-in filtering + a zero-lag soft-knee step-edge rounder to cut `20 Hz` model-step wheel jerk by **28–44%** without adding curve lag, holds crisp counter-steer settle authority for `1.5 s` after curved lane changes, cuts suburban curve-exit overshoot **3.1×** (`13.9 -> 4.6 cm`), and adds **`+8.6 cm`** inside-line clearance.
  - **Ford Mustang Mach-E (`CAN-FD`, 2021–24) — Road-Calibrated (`20 Hz`):** Full-speed `PlantSysId` lookahead calibration (`10–32 m/s`) plus right-sized `steerActuatorDelay` (`0.10 s`), fixing `77–79%` weak gentle sweepers, `120.1%` sharp-turn oversteer, and `-162 ms` over-lead right to **`~100%`** with zero curve-exit opposite-pull kicks.
  - **Ford F-150 & F-150 Lightning (`CAN-FD`, 2021–24) — Road-Calibrated (`20 Hz`):** Calibrated from real Lightning road logs — fixed `+38–54%` neighborhood low-speed oversteer, right-sized initial steering delay (`0.08 s` / `0.28 s` initial lag so under-50 mph curves stop turning `200 ms` early), added over-compensation protection so feedforward never double-leads fast `60 ms` racks, prevented steering softening after manual nudges, and restored crisp alpha-long set-speed acceleration (`kiV = 0.42 -> 0.50`, headway-gated following smoother `< 2.0 s` only, and materialized `ConvergeToSetSpeed` default).
  - **All Other Angle-Steering Fords (Expedition, Navigator 2022–23, Ranger, Escape MK4/MK4.5, Bronco Sport, Maverick, Focus, Edge, Mondeo):** Receive universal silent-attenuation auto-recovery, physics-scaled straightaway lead, platform-aligned live Auto-Tune, and **`PlantSysId v2`** automatic calibration logging in **Give Feedback** — submit one drive report and we can build a factory-exact calibration for your model too.
- **Smooth 10-Speed Gas Takeoffs & Seamless EV Torque Control:** Capped standstill launch ramp (`<= 1.10 m/s²`), brake-faded low-speed creep compensation (eliminating `0.1 mph` head-nod while preserving full uphill hold), brisk 1st-gear starts without stalling or surging, full `2.0 m/s²` 2nd-gear pull, and automatic shift-lift to eliminate 10R60/10R80 rev-hang (**`0` RPM hangs** and max `3,098 RPM` across a full 41-minute real drive) — while **Mustang Mach-E** and **F-150 Lightning** keep instant full-power EV acceleration plus hysteresis-stabilized `0.22 s` throttle feather-out when steering approaches EPS limits mid-sweeper (eliminating boundary chatter).
- **Cleaner Sensors & Fewer Nags:** Learns and removes **99.4%** of factory yaw-sensor bias at red lights, clears lane-centering nag popups while keeping collision alerts active, handles brief USB/CAN jitter cleanly without false *"Keep Hands on Steering Wheel"* chimes, doubles Ford radar update rate (`16.7 Hz`) with unfreeze hold, and offers an optional **BlueCruise Cluster UI** toggle on supported CAN-FD models.
- **Nexteer Heavy-Duty EPS Protection:** Live steering-motor health monitoring (thermal/power derate, battery voltage, high motor current, and driver hand-force protection) on Nexteer T3T6/CD6 Fords — plus **3× faster** temporary lockout recovery on **2020–21 Chevy Silverado / GMC Sierra 1500**.

---

## Measured Highlights *(Real Road Logs & Closed-Course Proving Ground)*

Every number below comes from real logged routes across Lincoln Aviator, Mustang Mach-E, and F-150 Lightning (`2.0M+` frames, `0` Panda safety violations) plus our real-code **AviatorTrack** closed-course proving ground (**36 scenarios × 5 vehicle platforms** with curve speed-limit floors, set-speed raise verification, unblinkered swerve protection, and `20 Hz` step-smoothness benchmarks enforced, running each fork's actual production Python controllers unmodified):

| Driving Area | Measured Result | Plain-English Meaning |
| --- | --- | --- |
| **Real Road Drives *(Routes 2f & 32)*** | **`+0.8 cm`** (`0.3 in`) dual-line mean on 26-mi Route 32 (`+2.2 cm` on 41-mi Route 2f), **`0`** steering faults / nags, **`0`** 10R60 RPM hangs | Rides dead-center on highway and city roads with zero rev-hangs, zero nag popups, and smooth `C¹` corner turn-in. |
| **Curve Speed & Cornering** | **−94%** mild-curve over-slowing, **−100%** hairpin crawl braking, **3.1× less** exit overshoot (`13.9 -> 4.6 cm`), **`±2%`** CD6 rate accuracy | Holds realistic speed through `45 mph` suburban curves instead of crawling, while still braking cleanly for sharp corners. |
| **Mustang Mach-E & F-150 Lightning** | Mach-E full-speed `PlantSysId` + `0.10 s` delay + `10 mph` swerve guard (`< 10 cm` peak drift, `94.4` score); Lightning set-speed acceleration + headway-gated smoother (`94.2` score) | Balanced, predictable steering, crisp alpha-long set-speed acceleration, and active unblinkered swerve protection. |
| **Straightaway Lane Keeping** | **`5.8 cm`** (`2.3 in`) fleet closed-course RMS, **72–88% less** crown weave, **8.4×** steadier single-line | Tracks calmly down the center without left-right hunting, even on crowned, narrow, unmarked, or single-line roads. |
| **Braking, Stops & Reliability** | **`+3.4–4.1 m`** extra stopped-lead gap (`0` FCW), **`0`** green-signal phantom brakes, **99.4%** yaw-drift removed, **`1.85 ms`** comma four CPU | Smooth everyday slowdowns, reliable red-light stops, and plenty of hardware headroom on comma four. |

### 3-Way Closed-Course Benchmark *(540 Real-Code Runs: 36 Scenarios × 5 Vehicles)*

All three forks were benchmarked side-by-side in **AviatorTrack** using each repository's real production control code on identical road geometry, weather, traffic, `20 Hz` smoothness, set-speed acceleration, unblinkered swerve, and speed-limit-floor tests *(note: AviatorPilot builds directly on StarPilot 7.1 and BluePilot 7.1 — this comparison measures the incremental effect of AviatorPilot's tuning and safety guards)*:

| Fork *(Real Production Code)* | Overall Score | Pass / Warn / Fail | Fleet Avg Centering | Lincoln Aviator (CD6) | Turning & EPS Pillar |
| --- | --- | --- | --- | --- | --- |
| **AviatorPilot** *(this fork)* | **`94.2 / 100` (A)** | **`180` / `0` / `0`** (`100%`) | **`5.8 cm`** (`2.3 in`) | **`94.0`** (`5.9 cm`) | **`92.1`** |
| **BluePilot 7.1** *(upstream)* | `82.2 / 100` (D) | `143` / `21` / `16` (`79%`) | `109.2 cm` | `75.2` | `71.2` |
| **StarPilot 7.1** *(upstream)* | `77.9 / 100` (D) | `144` / `10` / `26` (`80%`) | `236.5 cm` | `65.2` | `51.9` |

- **Head-to-Head:** AviatorPilot scores **Grade A / A+ across all 6/6 pillars** (`92.2` Lane Keeping, `92.3` Wobble & Calm, `92.1` Turning & EPS, `99.5` Traffic & Stops, `96.7` Powertrain & 10R60, `91.5` Weather & Grand Course) and **Grade A across all 5/5 vehicle platforms** (`94.0–94.4`) with **`0` remaining polish items**, winning **`26W–9T–1L`** (`+12.0 pts` overall / `+18.8` CD6) vs BluePilot 7.1 and **`25W–11T–0L`** (`+16.3 pts` overall / `+28.8` CD6) vs StarPilot 7.1, plus **`95.32%` pass rate** across a **100,000-episode** RTX 4070 Monte Carlo randomized stress sweep (`10.6 cm` mean RMS).

---

## Getting Started

1. **Install:** Enter `dusknoir.net/install` under **Custom Software** on your comma 3, 3X, or four. Sensible daily-driver defaults turn on automatically on first boot and never overwrite changes you make afterward.
2. **Drive:** All 15 Ford & Lincoln angle-steering models automatically use the **Stratosphere Controller** matched to their platform; every other supported vehicle uses StarPilot's standard controller with all shared lane-centering, braking, and comfort upgrades active.
3. **Review or Share Feedback:** Open the web companion on your phone (`http://<device-ip>:8082` or via StarPort) to check **Your Steering** or tap **Give Feedback** anytime (VIN, serial, dongle ID, GPS, Wi-Fi, IP addresses, and tokens are scrubbed on-device before submission).

<details>
<summary><strong>Pre-Configured First-Boot Defaults</strong></summary>

- **All vehicles:** StarPilot's bundled **Polaris Vega 2** model, Curve Speed Controller (`Normal` comfort, Slippery Road Slowdown & Map-Ahead Curve Preview on), Lane Centering (`100%` strength, `35%` E2E authority), `ConvergeToSetSpeed` materialized on disk (respecting explicit opt-outs), Automatic Lane Changes (cruise required, close gap), Faster Takeoffs (with automatic manual-turn taper), Coast Downhills, Automatic Turn Initiation, Force Stops, Always-On Lateral, Gentle Curve Slowdown, Green Light / Lead Departing / Loud Blindspot Alerts, Parked Motion Monitoring, automatic offroad updates, and Factory 1–2–3 ACC follow bars (Bar 2 Standard default).
- **Angle-Steering Fords & Lincolns:** Unified **Stratosphere Controller** (`100 Hz` + Pinion Yaw Sensor on CD6 Aviator & Explorer; `20 Hz` on CAN-FD & Classic CAN) with live **Auto-Learn** enabled.

</details>

<details>
<summary><strong>Safety Philosophy</strong></summary>

AviatorPilot operates strictly through factory-supported lane-centering (**LCA**) and adaptive-cruise (**ACC**) interfaces. It **never** flashes steering-rack firmware, **never** uses ParkAid or Emergency Steering Assist, and **never** weakens Panda safety limits. All added protections — pinion checksum verification, cadence-scaled rate limits, live EPS health tapering, curb-clearance guards, and uncommanded-turn blocking — tighten or stay strictly inside factory envelopes.

Always keep your hands ready and eyes on the road. AviatorPilot is open-source driver-assistance software provided as-is with no warranty.

</details>

---

## Licensing, Credits & Third-Party Notices

AviatorPilot is open-source software licensed under the **MIT License** — see [LICENSE](LICENSE) — while retaining all upstream licenses, copyright notices, and third-party terms verbatim:

- **[LICENSE](LICENSE)** — MIT License (Comma.ai, Inc., StarPilot contributors, and AviatorPilot contributors).
- **[CREDITS.md](CREDITS.md)** — Full author attribution and source provenance for openpilot, StarPilot, BluePilot, sunnypilot, Jetlink, companion apps, radar/vehicle ports, and community testers.
- **[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)** — Complete third-party license texts and notices (including Apache 2.0 Material Design Icons in [LICENSE-MDI](LICENSE-MDI), Apache 2.0 `frp`, BSD-3-Clause `hostapd`, MIT `hev-socks5-tunnel`, LGPL-2.1/3.0 PulseAudio & Zeroconf, ODbL timezone boundaries, fonts, and upstream notices).
- **[docs/VEHICLE_COMPATIBILITY.md](docs/VEHICLE_COMPATIBILITY.md)** — Detailed Ford, Lincoln, GM, and multi-brand compatibility matrix.
- **[RELEASES.md](RELEASES.md)** — Current AviatorPilot highlights and retained upstream openpilot release history.

Upstream openpilot, StarPilot, BluePilot, and sunnypilot contributors do not maintain or endorse AviatorPilot; please report bugs or feature requests directly at [DuskyProjects/AviatorPilot](https://github.com/DuskyProjects/AviatorPilot/issues).

> This software is licensed under a custom license requiring permission for use.
>
> This project uses software from Haibin Wen and SUNNYPILOT LLC and is licensed under a custom license requiring permission for use.
>
> *(Required upstream acknowledgment retained verbatim for inherited Hyundai MRR35 and Ford BP-7.0 components; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for full scope and terms.)*
