# AviatorPilot

[![Branch](https://img.shields.io/badge/branch-stable-blue)](https://github.com/DuskyProjects/AviatorPilot/tree/stable)
[![Last Commit](https://img.shields.io/github/last-commit/DuskyProjects/AviatorPilot)](https://github.com/DuskyProjects/AviatorPilot)
[![Base](https://img.shields.io/badge/base-StarPilot_7.1.4_%2B_BluePilot_7.1-1f4b99)](https://github.com/DuskyProjects/AviatorPilot)
[![AGNOS](https://img.shields.io/badge/AGNOS-20.8.3-0f766e)](https://github.com/DuskyProjects/AviatorPilot)
[![Hardware](https://img.shields.io/badge/hardware-comma_3_%7C_3X_%7C_four-black)](https://comma.ai)

**AviatorPilot** is a daily-driver-focused openpilot fork built directly on **[StarPilot `7.1.4`](https://github.com/StarPilotHQ/StarPilot)** (`openpilot 0.11.3`, `AGNOS 20.8.3`) and **[BluePilot `7.1`](https://github.com/BluePilotDev/bluepilot)**.

> ### Quick Install (Custom Software URL)
> ```
> dusknoir.net/install
> ```
> Enter this all-lowercase URL under **Custom Software** during setup on a comma 3, 3X, or four. The bundled **Chronos (`chronos`, v16)** driving model comes ready out of the box (and can be switched anytime in settings).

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
| **[StarPilot](https://github.com/StarPilotHQ/StarPilot)** *(firestar5683 & contributors)* | Fork foundation (`7.1.4` + `AGNOS 20.8.3`), Galaxy web companion, Horizon Dock & native turn-card controls, Lane Centering 2.0, Curve Speed Controller, EnhancedStop, Always-On Lateral, StarPort, model runner, GPU camera transforms, Small UI curve previews, and bundled Polaris Vega 2 model. |
| **[BluePilot](https://github.com/BluePilotDev/bluepilot)** *(Alan Polk & contributors)* | Vendored `bluepilot-lateral` v0.2.1 Ford lateral library (kept pinned & unmodified), Ford Panda safety rules, Delphi MRR radar freeze hold, highway smoother, and BlueCruise cluster HUD foundations. |
| **[sunnypilot](https://github.com/sunnypilot/sunnypilot)** *(Haibin Wen & contributors)* | Shared upstream openpilot enhancements and Hyundai MRR35 / Ford BP-7.0 lineage retained via StarPilot. |
| **AviatorPilot** *(this fork)* | Unified **Stratosphere** Ford/Lincoln angle controller with exact `C²` marginal-gain integral lookahead, `C¹` S-curve turn-in filtering, and AC-around-DC curve-weave damping (`100 Hz` CD6, calibrated Mach-E & F-150/Lightning CAN-FD, cross-Ford recovery), platform-aligned live Auto-Tune, `PlantSysId v2` feedback telemetry, Nexteer EPS health guards, Ford EV ABS transient debounce, anti-weave/gore/narrow-lane Lane Centering & city Auto Lane Change upgrades, direction-specific uncommanded-swerve blocking, realistic speed-limit-aware curve slowdowns, smoother braking/standstill hold & 10-speed Ford launches, yaw-drift zeroing, and daily-driver polish. |

---

## What AviatorPilot Improves

### For Every Supported Car *(Ford, GM, Toyota, Hyundai/Kia, Honda, VW, Nissan, Subaru, Tesla, Volvo & more)*

- **Steadier Lane Centering & City Auto Lane Changes (Dead-Center Tracking, Curve-Weave Calm, Exit Gores, Narrow & Unmarked Roads):**
  - Eliminates right/left steady drift and dampens closing speed as the car approaches lane center so it stops ping-ponging on **both straightaways and steady curves** (**`-0.7 cm` / `-0.3 in` mean** across a full 63-minute real drive with **`0`** straightaway ping-pong episodes; up to **72–88% less** sustained sway under road crown while keeping full curve centering authority, plus AC-around-DC curve-weave damping that calms steady-curve pumping without hurting monotone curve turn-in or painted-line encroachment margins).
  - **Exit-Ramp Gore Anchoring:** When one lane line peels outward across a wide freeway exit gore, locks onto the continuing lane line across near, mid, and far lookahead from entry all the way through exit instead of pulling toward the exit ramp (`+8.3 pts`, peak gore drift cut from `30.8 -> 18.6 cm` in closed-course testing).
  - **Reliable City & Always-On-Lateral Auto Lane Changes:** Uses signed outward lane widths with road-edge fallback when painted lines fade at intersections and 1-tick flicker smoothing so 4-lane city lane changes stay steady without spurious *"Lane Unavailable"* aborts, and works seamlessly with Always-On Lateral out of the box.
  - Keeps centering active in **narrow local lanes** (`7.1–8.5 ft` / `2.15–2.60 m`) and **tight suburban curves** (`< 42 mph`) with bounded anti-encroachment authority so wide trucks and SUVs resist model bias, crown, and crosswind without crossing painted lines, and smoothly recovers away from unlined curbs when only one lane line is visible.
  - **Missing-Line Side Hold (LHD & RHD) & Smooth Intersection Dropout Recovery:** When lane paint disappears on a wide unmarked road, seeds bounded road-edge hold smoothly from learned dual-line trim so you stay centered on your side without drifting toward oncoming traffic; across brief `< 4 s` intersection line dropouts, fades steering trim gently (`1.25 s` decay) instead of snapping toward oncoming traffic and recalls learned crown/model bias once lines reappear.
  - Refuses to push toward uncertain or tight roadside curbs on the outside of real curves (verifying painted-road or measured-yaw curvature so straight curbed streets don't falsely clip centering) while decaying transient driveway/intersection curb clips smoothly instead of resetting trim.
- **Smoother Braking, Standstill Hold, Following & Red-Light Stops (EnhancedStop & E2E Full-Stop Preview):**
  - **Factory 1–2–3 Follow Distances:** Aggressive = 1 bar (`0.80–0.85 s`), Standard = 2 bars (`1.10–1.15 s`), Relaxed = 3 bars (`1.40–1.45 s`), with extra margin on vision-only vehicles.
  - **Smooth Everyday Stops, Final-Foot Crawl Floor & Quiet Standstill Hold:** Coasts gently when traffic eases slightly ahead instead of brake-stabbing, begins progressive braking earlier in Experimental Mode when the driving model predicts a full stop (offsetting hydraulic lag before late hard stops), opens full braking power cleanly for stopped cars and highway cut-ins (`+3.4–4.1 m` extra stopped-lead gap in replay benchmarks, `0` false Chill-mode brakes), softens final-foot EnhancedStop finishes at walking pace (`-1.25 m/s²` floor at `<= 1.3 mph`, `1.5 m/s³` slew — zero stop-bar slams), and keeps standstill queue holds rock-solid without cycling ABS brake pressure at red lights.
  - Powered by StarPilot 7.1's **EnhancedStop** + AviatorPilot tuning: glides cleanly all the way to the stop bar (`2.25 m/s^2` E2E red-light safety envelope + `<= 4.5 m` horizon crawl guard so it no longer slams 10 to 12 ft short), holds safely if a lead car runs a red light, eliminates phantom braking under green construction signals, recovers smoothly from open-road and 500 to 600 ft night Chronos E2E speed bleed using `modelV2` disengage prediction heads (`gasPressProbs` / `brakePressProbs`), tracks distant moving leads out to `145 m` when the 10 s horizon is clear, and holds a `10 s` gas override if you press through an early stop.
- **Calm Manual Turns, Corner Exits & Realistic Speed-Limit-Aware Curve Slowdowns:**
  - Automatically pauses aggressive takeoff boosts during signaled turns below `27 mph`, tapers throttle smoothly (`45–80%`) when you turn the wheel manually, and applies positive-only corner-exit throttle calm (`+0.35–0.85 m/s²`) while the wheel is still cranked past `6.5 /km` so the car never surges mid-exit or brakes unnecessarily.
  - **No More Crawling Through Neighborhood, Suburban, or Highway Bends:** Calibrated curve slowdown uses pure road geometry (**97.6%** left/right symmetry across 75 real segments, **0%** false dragging on normal pavement), uses **right-censored passive comfort learning** in `CurveSpeedController` so obeying speed limits never self-poisons comfort downward, starts braking naturally (`0.55 m/s²` approach decel, `1.02` far-field scale), leaves gentle `25 mph` neighborhood curves (`<= 10.5 /km`) untouched, respects realistic heavy-SUV cornering floors (`2.45 m/s²`, `3.2 s` sharp-curve preview) so `45 mph` suburban curves and `75 mph` interstate sweepers never crawl unnecessarily, and still applies smooth progressive braking on genuinely tight hairpins and 90-degree corners (**−94%** mild-curve over-slowing and **−100%** hairpin crawl braking in full 41-minute replay).
  - **2,000-Mile Highway Crown Anti-Yo-Yo:** `LaneCenteringStrength` auto-tuning (`0.20 m` / `5.5 s` / `180 s` upward cooldown) stops multi-hour highway crown from over-boosting centering strength into ping-pong cycles while preserving fast `30 s` downward oscillation backoff.
  - **Uncommanded Turn & Swerve Blocking:** Prevents the car from following a lead vehicle turning out of your lane OR swerving unblinkered around a slow in-lane car down to `3.4 mph` (using direction-specific post-turn grace so finishing a left turn never blinds protection against a sudden right swerve two car lengths later, plus one-sided lane-edge verification), with **`0`** false triggers across all `190` non-swerve proving runs and `137,938` logged frames while yielding immediately whenever you signal or steer.
- **Everyday Polish, StarPilot 7.1.4 Parity, Stratosphere Branding & Zero-SSH Feedback:**
  - Full **StarPilot `7.1.4` + AGNOS 20.8.3** parity (swap cleanly between forks without reflashing), including StarPilot `7.1.4`'s **Horizon Dock**, native turn-card auto-hide/popout, GPU camera transforms, and Small UI curve previews, dressed in AviatorPilot's **Stratosphere Night** visual identity (custom 2:1 winged-comma emblem across C3X Nightfall, C4 Umbra, and boot logo; 46 re-paletted Umbra skin PNGs; midnight sky-blue/emerald palette; and an optional StarPilot / AviatorPilot theme switch in Galaxy).
  - **Comma 4 `locationd` Deadlock Auto-Recovery:** Automatically clears stale `GYRO_BIAS` sensor-validity lockouts (`150`-sample / `10 s` cooldown cross-check reset + `observation_input_invalid` cap) so rare post-update or thermal bias glitches self-recover without rebooting.
  - Restores bright, natural road-camera visibility on the onroad display (matching stock gamma lift).
  - Queues dashcam clips onroad and encodes them offroad (no onroad CPU spikes), running the full control stack in **`1.65 ms`** on `comma four` (`< 5.0 ms` real-time budget).
  - Includes one-tap, privacy-scrubbed **Give Feedback** in the web companion (`http://<device-ip>:8082` or via StarPort) with steering, `PlantSysId v2`, and longitudinal set-speed telemetry — no SSH required.

### Extra Upgrades for Ford & Lincoln Drivers *(All 15 Angle-Steering Models)*

See [docs/VEHICLE_COMPATIBILITY.md](docs/VEHICLE_COMPATIBILITY.md) for the exact per-model table.

- **Unified Stratosphere Steering Controller (`C²` Marginal-Gain Integral + AC Curve-Weave Damping):** Replaces guesswork curvature tables with physics-calibrated steering models strictly inside factory Panda safety limits — integrating marginal lookahead $\Phi(|\kappa|) = \int_0^{|\kappa|} M_{\text{marg}}(v, u)\,du$ directly across all 15 angle-steering Fords so mid-curve incremental gain cliffs (`k · dM/dk`) are mathematically impossible, paired with AC-around-DC curve-weave damping (tapering FOPDT derivative FF and Smith proportional pump during sustained steady-curve weave while keeping monotone turn-ins 100% crisp and DC curve authority untouched):
  - **Lincoln Aviator & Ford Explorer (`CD6`, 2020–24) — Road-Calibrated (`100 Hz`, 2,000-Mile Road-Trip Validated):** Validated across `~2,005` miles (`53` routes, `101,763` clean 100 Hz samples, `0` steering/CAN/ACC faults, `0` 10R60 gear hangs). Uses empirically saturated `0..45 m/s` `C²` lookahead (`±0.5%–3.3%`, `+0.1%` at `78 mph`), tightened soft-knee `20 Hz` step-edge rounding (**−47.1%** peak command step, **−50.8%** `c1_accel_rms` with zero micro-correction lag), calmed highway FOPDT inverse FF, `0.67–1.4 Hz` highway steady-curve weave damping (preserving 100% DC tracking), bounded CD6 AutoTune (`[0.88, 1.12]`, zero straightaway yo-yo), and **`+8.6 cm`** inside-line clearance.
  - **Ford Mustang Mach-E (`CAN-FD`, 2021–24) — Road-Calibrated (`20 Hz`):** Full-speed `PlantSysId` lookahead calibration (`10–32 m/s`) with `C²` cliff-free integral + right-sized `steerActuatorDelay` (`0.10 s`), fixing `77–79%` weak gentle sweepers, `120.1%` sharp-turn oversteer, and `-162 ms` over-lead right to **`~100%`** with zero curve-exit opposite-pull kicks, plus **Ford EV `200 ms` ABS transient debounce** and **stock-safe Mach-E regen/friction braking (`-0.42 / -0.50 / -0.15`, `MIN_GAS = -0.50`) with uphill stop guard** (never sending Lightning-only `EvDecelRequest`).
  - **Ford F-150 & F-150 Lightning (`CAN-FD`, 2021–24) — Road-Calibrated (`20 Hz`):** Calibrated from real Lightning road logs — fixed `+38–54%` neighborhood low-speed oversteer, right-sized initial steering delay (`0.08 s` / `0.28 s` initial lag so under-50 mph curves stop turning `200 ms` early), `C²` cliff-free lookahead, over-compensation protection so feedforward never double-leads fast `60 ms` racks, Lightning `EvDecelRequest` with uphill stop guard + Ford EV `200 ms` ABS transient debounce, post-nudge PSCM wake recovery, and crisp alpha-long set-speed acceleration (`kiV = 0.50`, headway-gated following smoother `< 2.0 s` only, and materialized `ConvergeToSetSpeed` default).
  - **All Other Angle-Steering Fords (Expedition, Navigator 2022–23, Ranger, Escape MK4/MK4.5, Bronco Sport, Maverick, Focus, Edge, Mondeo):** Receive `C¹/C²` cliff-free lookahead, AC-around-DC curve-weave damping, universal silent-attenuation auto-recovery, physics-scaled straightaway lead, platform-aligned live Auto-Tune, and **`PlantSysId v2`** automatic calibration logging in **Give Feedback** — submit one drive report and we can build a factory-exact calibration for your model too.
- **Natural 10-Speed Gas Takeoffs, Exact Set-Speed Hold & Seamless EV Torque Control:** Keeps Ford ICE multi-speed automatics (`10R60` / `10R80`) inside a crisp speed-scheduled non-WOT acceleration envelope (`1.35..1.50 -> 0.70 m/s^2`) so the stock TCM upshifts naturally without tripping WOT shift-hold or needing artificial mid-pull RPM throttle cutouts; removes Ford's `0.20 m/s^2` PID ceiling choke `0.9 mph` below set speed and keeps `+0.35` gentle cruise integrator trim so steady-state cruise reaches and holds exact set speed; preserves brake-faded low-speed creep compensation and uphill hold; and leaves **Mustang Mach-E** and **F-150 Lightning** with full EV acceleration plus hysteresis-stabilized `0.22 s` throttle feather-out near EPS limits.
- **Cleaner Sensors & Fewer Nags:** Learns and removes **99.4%** of factory yaw-sensor bias at red lights, clears lane-centering nag popups while keeping collision alerts active, handles brief USB/CAN jitter cleanly without false *"Keep Hands on Steering Wheel"* chimes, doubles Ford radar update rate (`16.7 Hz`) with unfreeze hold, and offers an optional **BlueCruise Cluster UI** toggle on supported CAN-FD models.
- **Nexteer Heavy-Duty EPS Protection:** Live steering-motor health monitoring (thermal/power derate, battery voltage, high motor current, and driver hand-force protection) on Nexteer T3T6/CD6 Fords — plus **3× faster** temporary lockout recovery on **2020–21 Chevy Silverado / GMC Sierra 1500**.

---

## Measured Highlights *(Real Road Logs & Closed-Course Proving Ground)*

Every number below comes from real logged routes across Lincoln Aviator, Mustang Mach-E, and F-150 Lightning (`2.4M+` frames, `0` Panda safety violations) plus our real-code **AviatorTrack** closed-course proving ground (**39 scenarios × 5 vehicle platforms** covering curve speed-limit floors, steady-curve `0.30 Hz` weave stability, set-speed raise & lazy-E2E recovery, unblinkered swerve protection, and `20 Hz` step-smoothness benchmarks, running each fork's actual production Python controllers unmodified):

| Driving Area | Measured Result | Plain-English Meaning |
| --- | --- | --- |
| **Real Road Drives *(Routes 32 & 38)*** | **`-0.7 cm`** (`-0.3 in`) lane bias across 63-min Route 38 (`+0.8 cm` on Route 32), **`0`** straightaway ping-pong, **`0`** steering faults / nags, **`0`** 10R60 RPM hangs | Rides dead-center on highway and city roads with zero rev-hangs, zero nag popups, smooth `C¹` corner turn-in, and `C²` cliff-free steady curves. |
| **Curve Speed & Cornering** | **`4×`** smaller mid-curve lookahead swing (`4.04 -> 0.99 m`), **−94%** mild-curve over-slowing, **−100%** hairpin crawl braking, **3.1× less** exit overshoot (`13.9 -> 4.6 cm`), **`±2%`** CD6 rate accuracy | Tracks steady curves cleanly without mid-curve pumping, holds realistic speed through `25 mph` neighborhood & `45 mph` suburban curves, and brakes smoothly for sharp corners. |
| **Mustang Mach-E & F-150 Lightning** | Mach-E full-speed `PlantSysId` + `0.10 s` delay + `200 ms` EV ABS debounce + `10 mph` swerve guard (`94.7` score); Lightning set-speed acceleration + city ALC + smooth 25 mph bends (`94.5` score) | Balanced, cliff-free steering, zero bump-induced EV cruise drops, crisp alpha-long set-speed acceleration, and reliable city Auto Lane Changes. |
| **Straightaway & Curve Stability** | **`5.5 cm`** (`2.2 in`) fleet closed-course RMS, **72–88% less** crown weave, **`94.1`** on Route 38 `0.30 Hz` steady-curve weave track, **8.4×** steadier single-line | Tracks calmly down the center without straightaway or steady-curve hunting, even on crowned, narrow, crosswind, unmarked, or single-line roads. |
| **Braking, Stops & Reliability** | **`+3.4–4.1 m`** extra stopped-lead gap (`0` FCW), smooth `-1.25 m/s²` final-foot stops, **`0`** standstill brake-pump cycles, **99.4%** yaw-drift removed, **`1.65 ms`** comma four CPU | Smooth everyday slowdowns, quiet red-light holds, reliable stops, and over `3×` hardware headroom on comma four. |

### Latest Proving Suite & 3-Way Closed-Course Benchmark

- **Latest Cycle-17 Proving Suite *(40 Scenarios × 5 Vehicles = 200 Real-Code Runs)*:** **Grade A `94.6 / 100`**, **`200 / 200` PASS (`0` warn, `0` fail, `0` polish items)**, **`5.6 cm`** fleet RMS — **Grade A / A+ across all 6/6 pillars** (`92.3` Lane Keeping, `92.3` Wobble & Calm, `92.9` Turning & EPS, `99.3` Traffic & Stops, `96.7` Powertrain & 10R60, `91.6` Weather & Grand Course) and **Grade A across all 5/5 platforms** (`94.2` Aviator CD6, `94.6` Lightning, `94.8` Mach-E, `94.6` Ford C2 CAN, `94.7` Universal), plus **`99.91%` survival (`22` fails / 25,000 episodes, `0.0%` fails on 4/5 platforms)** in RTX 4070 GPU randomized stress fuzzing.
- **3-Way Closed-Course Showdown *(585 Real-Code Runs: 39 Scenarios × 5 Vehicles)*:** All three forks were benchmarked side-by-side in **AviatorTrack** using each repository's real production control code on identical road geometry, weather, traffic, steady-curve `0.30 Hz` weave, `20 Hz` smoothness, set-speed acceleration, unblinkered swerve, and speed-limit-floor tests *(note: AviatorPilot builds directly on StarPilot 7.1 and BluePilot 7.1 — this comparison measures the incremental effect of AviatorPilot's tuning and safety guards)*:

| Fork *(Real Production Code)* | Overall Score | Pass / Warn / Fail | Fleet Avg Centering | Lincoln Aviator (CD6) | Turning & EPS Pillar |
| --- | --- | --- | --- | --- | --- |
| **AviatorPilot** *(this fork)* | **`94.5 / 100` (A)** | **`195` / `0` / `0`** (`100%`) | **`5.7 cm`** (`2.2 in`) | **`94.2`** (`5.8 cm`) | **`92.9`** |
| **BluePilot 7.1** *(upstream)* | `81.5 / 100` (D) | `151` / `21` / `23` (`77.4%`) | `104.4 cm` | `73.6` | `69.7` |
| **StarPilot 7.1** *(upstream)* | `77.0 / 100` (D) | `150` / `10` / `35` (`76.9%`) | `243.5 cm` | `63.9` | `50.6` |

- **Head-to-Head:** AviatorPilot wins **`28W–9T–2L`** (`+13.0 pts` overall / `+20.6` CD6) vs BluePilot 7.1 and **`28W–9T–2L`** (`+17.5 pts` overall / `+30.3` CD6) vs StarPilot 7.1 across the 585-run showdown.

---

## Getting Started

1. **Install:** Enter `dusknoir.net/install` under **Custom Software** on your comma 3, 3X, or four. Sensible daily-driver defaults turn on automatically on first boot and never overwrite changes you make afterward.
2. **Drive:** All 15 Ford & Lincoln angle-steering models automatically use the **Stratosphere Controller** matched to their platform; every other supported vehicle uses StarPilot's standard controller with all shared lane-centering, braking, and comfort upgrades active.
3. **Review or Share Feedback:** Open the web companion on your phone (`http://<device-ip>:8082` or via StarPort) to check **Your Steering** or tap **Give Feedback** anytime (VIN, serial, dongle ID, GPS, Wi-Fi, IP addresses, and tokens are scrubbed on-device before submission).

<details>
<summary><strong>Pre-Configured First-Boot Defaults</strong></summary>

- **All vehicles:** Bundled **Chronos (`chronos`, v16)** driving model (auto-migrated once for upgrading installs; switchable anytime in settings), Curve Speed Controller (`Normal` comfort, Slippery Road Slowdown & Map-Ahead Curve Preview on), Lane Centering (`100%` strength, `35%` E2E authority), `ConvergeToSetSpeed` materialized on disk (respecting explicit opt-outs), Automatic Lane Changes (AOL-ready, close gap, crisp `~3.83 s` pace), Faster Takeoffs (with automatic manual-turn & corner-exit taper), Coast Downhills, Automatic Turn Initiation, EnhancedStop, Always-On Lateral, Gentle Curve Slowdown, Green Light / Lead Departing / Loud Blindspot Alerts, Parked Motion Monitoring, automatic offroad updates, and Factory 1–2–3 ACC follow bars (Bar 2 Standard default).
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
