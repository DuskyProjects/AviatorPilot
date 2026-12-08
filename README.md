# AviatorPilot

[![Branch](https://img.shields.io/badge/branch-stable-blue)](https://github.com/DuskyProjects/AviatorPilot/tree/stable)
[![Last Commit](https://img.shields.io/github/last-commit/DuskyProjects/AviatorPilot)](https://github.com/DuskyProjects/AviatorPilot)
[![Base](https://img.shields.io/badge/base-StarPilot_7.0.3_%2B_BluePilot_7.1-1f4b99)](https://github.com/DuskyProjects/AviatorPilot)
[![Hardware](https://img.shields.io/badge/hardware-comma_3_%7C_3X_%7C_four-black)](https://comma.ai)

**AviatorPilot** is a daily-driver-focused openpilot fork built directly on **[StarPilot `7.0.3`](https://github.com/StarPilotHQ/StarPilot)** (`openpilot 0.11.3`) and **[BluePilot `7.1`](https://github.com/BluePilotDev/bluepilot)**.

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
| **[StarPilot](https://github.com/StarPilotHQ/StarPilot)** *(firestar5683 & contributors)* | Fork foundation, Galaxy web companion, Lane Centering 2.0, Curve Speed Controller, Force Stops, Always-On Lateral, StarPort, model runner, and bundled Polaris Vega 2 model. |
| **[BluePilot](https://github.com/BluePilotDev/bluepilot)** *(Alan Polk & contributors)* | Vendored `bluepilot-lateral` v0.2.1 Ford lateral library (kept pinned & unmodified), Ford Panda safety rules, Delphi MRR radar freeze hold, highway smoother, and BlueCruise cluster HUD foundations. |
| **[sunnypilot](https://github.com/sunnypilot/sunnypilot)** *(Haibin Wen & contributors)* | Shared upstream openpilot enhancements and Hyundai MRR35 / Ford BP-7.0 lineage retained via StarPilot. |
| **AviatorPilot** *(this fork)* | Unified **Stratosphere** Ford/Lincoln angle controller with road-calibrated steering models (`100 Hz` CD6, calibrated Mach-E & F-150/Lightning CAN-FD, cross-Ford recovery), platform-aligned live Auto-Tune, `PlantSysId v2` feedback telemetry, Nexteer EPS health guards, anti-ping-pong lane-centering & curb/narrow-lane upgrades, calm manual-turn & symmetric curve-slowdown logic, smoother braking & 10-speed Ford launches, yaw-drift zeroing, and daily-driver polish. |

---

## What AviatorPilot Improves

### For Every Supported Car *(Ford, GM, Toyota, Hyundai/Kia, Honda, VW, Nissan, Subaru, Tesla, Volvo & more)*

- **Steadier Lane Centering (Less Ping-Pong, Better Narrow & Unmarked Roads):**
  - Dampens closing speed as the car approaches lane center so it stops overshooting left-to-right on straightaways (up to **72–88% less** sustained sway under road crown, while keeping **94.5%** of real-curve authority).
  - Keeps centering active in **narrow local lanes** (`7.1–8.5 ft` / `2.15–2.60 m`) when both lane lines are clear instead of dropping out mid-turn.
  - **Missing-Line Side Hold (LHD & RHD):** When lane paint disappears on a wide unmarked road, gently remembers which side of the road you were riding on so you don't drift toward oncoming traffic.
  - Refuses to push toward a curb on the outside of curbed curves while still allowing safe corrections away from the centerline.
- **Smoother Braking, Following & Red-Light Stops:**
  - **Factory 1–2–3 Follow Distances:** Aggressive = 1 bar (`0.80–0.85 s`), Standard = 2 bars (`1.10–1.15 s`), Relaxed = 3 bars (`1.40–1.45 s`), with extra margin on vision-only vehicles.
  - **Smooth Everyday Stops, Full Urgent Braking:** Coasts gently when traffic eases slightly ahead instead of brake-stabbing, while opening full braking power cleanly for stopped cars and highway cut-ins (`+3.4–4.1 m` extra stopped-lead gap in replay benchmarks, `0` false Chill-mode brakes).
  - Glides smoothly to `0.0 mph` at red lights and stop signs, hands off seamlessly to radar behind stopped traffic, and holds a `10 s` gas override if you press through an early stop.
- **Calm Manual Turns & Fair Curve Slowdowns:**
  - Automatically pauses aggressive takeoff boosts during signaled turns below `27 mph` and tapers throttle smoothly (`45–80%`) when you turn the wheel manually, so the car never surges mid-turn.
  - Uses pure road geometry for corner slowdowns so a slightly tilted windshield mount never makes left bends brake early and right bends ignore curves (**97.6%** left/right symmetry across 75 real segments, **0%** false dragging on normal pavement).
  - **Uncommanded Turn Blocking:** Prevents the car from following a lead vehicle turning out of your lane at an intersection when your blinker is off (**0%** false triggers across `137,938` logged frames), while yielding immediately whenever you steer.
- **Everyday Polish & Zero-SSH Feedback:**
  - Restores bright, natural road-camera visibility on the onroad display (matching stock gamma lift).
  - Quietly calibrates camera offset, radar alignment, and hood length as you drive, queues dashcam clips onroad and encodes them offroad (no onroad CPU spikes), and runs **~40% faster** on `comma four`.
  - Includes one-tap, privacy-scrubbed **Give Feedback** in the web companion (`http://<device-ip>:8082` or via StarPort) — no SSH required.

### Extra Upgrades for Ford & Lincoln Drivers *(All 15 Angle-Steering Models)*

See [docs/VEHICLE_COMPATIBILITY.md](docs/VEHICLE_COMPATIBILITY.md) for the exact per-model table.

- **Unified Stratosphere Steering Controller:** Replaces guesswork curvature tables with physics-calibrated steering models strictly inside factory Panda safety limits:
  - **Lincoln Aviator & Ford Explorer (`CD6`, 2020–24) — Road-Calibrated (`100 Hz`):** Matches factory camera steering rate within **`±2%`** (`11–72 mph`), cancels CD6's slow straightaway steering-rack lag continuously, adds sub-highway straightaway delay compensation that fades to zero in curves, cuts suburban curve-exit overshoot **3.1×** (`13.9 -> 4.6 cm`), and adds **`+8.6 cm`** inside-line clearance.
  - **Ford Mustang Mach-E (`CAN-FD`, 2021–24) — Road-Calibrated (`20 Hz`):** Fixed `77.4%` weak gentle sweepers and `120.1%` sharp-turn oversteer right to **`~100%`** with zero curve-exit opposite-pull kicks.
  - **Ford F-150 & F-150 Lightning (`CAN-FD`, 2021–24) — Road-Calibrated (`20 Hz`):** Calibrated from real Lightning road logs — fixed `+38–54%` neighborhood low-speed oversteer, right-sized initial steering delay (`0.08 s` / `0.28 s` initial lag so under-50 mph curves stop turning `200 ms` early), added over-compensation protection so feedforward never double-leads fast `60 ms` racks, and prevented steering softening after manual nudges.
  - **All Other Angle-Steering Fords (Expedition, Navigator 2022–23, Ranger, Escape MK4/MK4.5, Bronco Sport, Maverick, Focus, Edge, Mondeo):** Receive universal silent-attenuation auto-recovery, physics-scaled straightaway lead, platform-aligned live Auto-Tune, and **`PlantSysId v2`** automatic calibration logging in **Give Feedback** — submit one drive report and we can build a factory-exact calibration for your model too.
- **Smooth 10-Speed Gas Takeoffs (Full EV Power Preserved):** Brisk, smooth 1st-gear starts without stalling or surging, full `2.0 m/s²` 2nd-gear pull, and brief automatic lift-off to clear 10-speed rev-hang on gas models — while keeping instant full-power EV acceleration on **Mustang Mach-E** and **F-150 Lightning**.
- **Cleaner Sensors & Fewer Nags:** Learns and removes **99.4%** of factory yaw-sensor bias at red lights, clears lane-centering nag popups while keeping collision alerts active, handles brief USB/CAN jitter cleanly without false *"Keep Hands on Steering Wheel"* chimes, doubles Ford radar update rate (`16.7 Hz`) with unfreeze hold, and offers an optional **BlueCruise Cluster UI** toggle on supported CAN-FD models.
- **Nexteer Heavy-Duty EPS Protection:** Live steering-motor health monitoring (thermal/power derate, battery voltage, high motor current, and driver hand-force protection) on Nexteer T3T6/CD6 Fords — plus **3× faster** temporary lockout recovery on **2020–21 Chevy Silverado / GMC Sierra 1500**.

---

## Measured Highlights *(Real Road Logs & Closed-Loop Replays)*

Every number below comes from real logged routes and closed-loop drive replays across Lincoln Aviator, Mustang Mach-E, and F-150 Lightning (`1.9M+` frames, `0` Panda safety violations):

| Driving Area | Measured Result | Plain-English Meaning |
| --- | --- | --- |
| **Highway & Backroad Curves** | **~27–39% tighter** curve tracking, **3.1× less** exit overshoot (`13.9 -> 4.6 cm`), **`±2%`** of target on CD6 | Holds curves cleanly from entry to exit instead of drifting wide or cutting inside. |
| **Mustang Mach-E & F-150 Lightning** | Mach-E `77.4% / 120.1% -> ~100%`; Lightning `22–34 mph` oversteer & `-240 ms` lag mismatch resolved | Balanced, predictable steering from narrow neighborhood turns to highways. |
| **Straightaway Lane Keeping** | **72–88% less** sustained crown weave, **−44%** highway weave, **8.4×** steadier single-line | Tracks calmly down the center without left-right hunting, even on crowned or single-line roads. |
| **Braking & Following** | **`+3.4–4.1 m`** extra stopped-lead gap (`0` FCW), **`0`** Chill-mode phantom brakes | Smooth everyday slowdowns with full urgent braking when traffic stops ahead. |
| **Sensors, Turns & Reliability** | **99.4%** yaw-drift removed, **97.6%** L/R curve-brake symmetry, **`0%`** false turn blocks (`137,938` frames) | Straight, repeatable behavior without random chimes or lopsided corner braking. |

---

## Getting Started

1. **Install:** Enter `dusknoir.net/install` under **Custom Software** on your comma 3, 3X, or four. Sensible daily-driver defaults turn on automatically on first boot and never overwrite changes you make afterward.
2. **Drive:** All 15 Ford & Lincoln angle-steering models automatically use the **Stratosphere Controller** matched to their platform; every other supported vehicle uses StarPilot's standard controller with all shared lane-centering, braking, and comfort upgrades active.
3. **Review or Share Feedback:** Open the web companion on your phone (`http://<device-ip>:8082` or via StarPort) to check **Your Steering**, view **Auto Mount & Radar Calibration**, or tap **Give Feedback** anytime (VIN, serial, dongle ID, GPS, Wi-Fi, IP addresses, and tokens are scrubbed on-device before submission).

<details>
<summary><strong>Pre-Configured First-Boot Defaults</strong></summary>

- **All vehicles:** StarPilot's bundled **Polaris Vega 2** model, Curve Speed Controller (`Normal` comfort, Slippery Road Slowdown & Map-Ahead Curve Preview on), Lane Centering (`100%` strength, `35%` E2E authority), Automatic Lane Changes (cruise required, close gap), Faster Takeoffs (with automatic manual-turn taper), Coast Downhills, Automatic Turn Initiation, Force Stops, Always-On Lateral, Gentle Curve Slowdown, Green Light / Lead Departing / Loud Blindspot Alerts, Parked Motion Monitoring, automatic offroad updates, and Factory 1–2–3 ACC follow bars (Bar 2 Standard default).
- **Angle-Steering Fords & Lincolns:** Unified **Stratosphere Controller** (`100 Hz` + Pinion Yaw Sensor on CD6 Aviator & Explorer; `20 Hz` on CAN-FD & Classic CAN) with live **Auto-Learn** enabled.

</details>

<details>
<summary><strong>Safety Philosophy</strong></summary>

AviatorPilot operates strictly through factory-supported lane-centering (**LCA**) and adaptive-cruise (**ACC**) interfaces. It **never** flashes steering-rack firmware, **never** uses ParkAid or Emergency Steering Assist, and **never** weakens Panda safety limits. All added protections — pinion checksum verification, cadence-scaled rate limits, live EPS health tapering, curb-clearance guards, uncommanded-turn blocking, and automatic VIN/remount calibration resets — tighten or stay strictly inside factory envelopes.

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
