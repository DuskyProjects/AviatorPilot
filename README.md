# AviatorPilot

[![Branch](https://img.shields.io/badge/branch-stable-blue)](https://github.com/DuskyProjects/AviatorPilot/tree/stable)
[![Last Commit](https://img.shields.io/github/last-commit/DuskyProjects/AviatorPilot)](https://github.com/DuskyProjects/AviatorPilot)
[![Base](https://img.shields.io/badge/base-StarPilot_7.0.3_%2B_BluePilot_7.1-1f4b99)](https://github.com/DuskyProjects/AviatorPilot)
[![Hardware](https://img.shields.io/badge/hardware-comma_3_%7C_3X_%7C_four-black)](https://comma.ai)

**A smoother, sharper, daily-driver-first openpilot fork** built on **StarPilot `7.0.3`** (`openpilot 0.11.3`) and **BluePilot `7.1`**.

Originally engineered on a **Lincoln Aviator**, AviatorPilot now brings factory-calibrated steering, smooth stopping, and everyday comfort upgrades to **all 15 angle-steering Ford & Lincoln models** — plus meaningful improvements for **every other supported car** (GM, Toyota, Hyundai/Kia, Honda, VW, Nissan, Subaru, Tesla, Volvo, and more).

> ### Quick Install (Custom Software URL)
> ```
> dusknoir.net/install
> ```
> Enter this all-lowercase URL in **Custom Software** on your comma 3, 3X, or four setup screen. The **Polaris Vega 2** driving model comes built in — no separate download needed.

---

## Real-World Improvements *(Over other tested forks)*

Every figure below is measured across **1.9M+ frames of real road data & closed-loop drive replays** (Lincoln Aviator, Mustang Mach-E, and F-150 Lightning — including 75 full real-route segments, 120 nonlinear curve runs, 27 real-MPC braking scenarios, and a 162-corner stress sweep) — no guesswork.

| What You Feel Behind the Wheel | Measured Improvement | What It Means on the Road |
| --- | --- | --- |
| **Highway Curves (`55+ mph`)** | **~30–39% tighter tracking**, **~150–170 ms faster turn-in**, **`−15–21%`** sweeper curvature error, within **`±2%`** of factory response | Holds **`98–99%`** of the curve right from entry instead of drifting wide and catching up late. |
| **Suburban & Backroad Curves (`38–55 mph`)** | **~27–39% tighter tracking**, **3.1× less** curve-exit overshoot (`13.9 -> 4.6 cm`), **`+8.6 cm`** inside-line clearance, **`99.9%+`** real-route clearance | Smooth, predictable arc through winding roads (`R = 55–500 m`) with **`0%` false throttle cuts or brake pumping** on gentle sweepers. |
| **City & Neighborhood Turns (`11–38 mph`)** | **~15–41% tighter tracking**, up to **~70% stronger low-speed response** | Crisp turn-in without sluggish understeer, plus **~45–80% gentler acceleration** during manual or signaled turns so the car never floors it mid-turn. |
| **Mustang Mach-E Steering** | Gentle bends **`77.4%` -> `~100%`**, sharp turns **`120.1%` -> `~100%`** (**`97.6–98.8%`** match) | Natural, balanced steering from neighborhood corners to `70+ mph` highways with zero curve-exit opposite-pull kicks. |
| **F-150 / Lightning Steering** | Fixed **`14%`** weak straightaway response & **`15%`** sharp-turn oversteer (**`97.5–99.3%`** match) | Locked-in steering feel on wide trucks with automatic recovery if the steering rack softens after a manual nudge. |
| **Lane Centering & Anti-Weave** | **~72–88% less** sustained weave under steady crown/bias (`0.33 cm` steady-state, **`8.4×`** steadier single-line), **−44%** highway weave, **`+5.4°–8.1°`** phase margin | Pauses position trim during gentle returns without erasing road-crown compensation, cuts suburban ping-pong energy **~21%** (up to **−55%** on worst roads) and return overpush **~19%**, and keeps **`94.5%`** curve authority. |
| **Braking, Cut-Ins & Following** | **`+3.4–4.1 m`** extra stopped-lead gap (`0` FCW), **`+0.5–1.05 m`** extra 65 mph cut-in clearance, **`0`** Chill-mode phantom brakes | Keeps everyday mild/moderate braking silky smooth (`1.45 m/s³` p95 jerk, `1.6` chatters & `4.0` gas↔brake flips/hr) while ramping urgent stops cleanly to full braking with **`0`** safety faults. |
| **Corner Slowdowns & Rough Roads** | **`0%`** false dragging on normal pavement (down from **`25%`**), **`97.6%`** left/right symmetry (`520` L / `533` R across 75 segs) | Immune to slightly tilted windshield mounts; smoothly eases throttle into sharp bends (`<= 1.6 m/s³` jerk) and adds up to **`12%`** extra caution only on genuinely rough/broken roads. |
| **Unwanted Turn Blocking** | **`0%` false triggers** across **`137,938`** logged frames | Refuses to follow a car turning out of your lane at intersections when your turn signal is off, while yielding immediately when you steer. |
| **Red Lights, Stop Signs & Safety** | **`99.4%`** yaw-sensor drift eliminated, **~40%** faster model speed on `comma four`, **`0` Panda violations** across **`1.9M+`** lat + long frames | Glides cleanly to `0.0 mph` at stop lines and behind stopped cars (`0.34 s` Auto-Hold breakaway with fail-closed blocked-lead vetos), zeros crooked yaw sensors automatically, and protects steering motors live. |

---

## What's Improved for Every Car

Even if you don't drive a Ford, AviatorPilot upgrades your daily drive out of the box:

- **Smarter, Steadier Lane Centering:**
  - Stops straightaway ping-pong **before** it starts with curvature-invariant closing-velocity damping (**~72–88% less** sustained weave under steady road crown/bias — **`8.4×`** steadier on single-line roads — and **−44%** highway weave), pausing position trim during gentle returns so steady crown compensation stays intact, backed up by up to **`50%`** sway damping on **both two-line and single-line roads** while preserving **`94.5%`** real-curve authority.
  - Quietly fine-tunes your **Lane Centering Strength** over time (capped safely at **`115%`** max auto-tune) while always respecting your manual slider adjustments.
  - Centers cleanly in **narrow local lanes** (`7.1–8.5 ft` / `2.15–2.60 m`) when both lane lines are crisp instead of dropping out mid-bend.
  - **Missing-Line Side Hold (LHD & RHD):** When painted lane markings disappear on wide unmarked roads, gently remembers which side of the road you were riding on so you don't drift toward oncoming traffic.
  - Refuses to push toward a curb on the outside of curbed bends while still allowing safe inward corrections away from the centerline.
- **Calm Manual Turns & Natural Curve Braking:**
  - **No More Surging Mid-Turn:** Automatically turns off aggressive takeoff boosts whenever your turn signal is on below `27 mph` or you turn the wheel past `20–25°`, smoothly tapering acceleration by **~45–80%** (`45° -> 150°`) so the car never floors it while you make a manual turn.
  - **Smooth, Predictable Corner Slowdowns:** Uses pure road geometry (so a slightly crooked windshield mount never makes left turns brake early and right turns ignore bends), eases smoothly off throttle instead of lurching in a single frame, and smoothly fades Experimental Mode curve assist from **`100%` down to `0%`** whenever the car is already braking firmly so braking never double-stacks.
  - **Rough-Road Comfort:** Completely ignores normal paved streets (`0%` false dragging) and single potholes, gently adding up to **`12%`** extra curve caution and light coasting only on sustained rough, broken, or gravel roads.
  - **Uncommanded Turn Guard:** Blocks the car from accidentally following a lead vehicle that turns off at an intersection when your blinker is off (`0%` false triggers over `137,938` frames), while yielding immediately if you steer manually.
- **Natural Red-Light, Stop-Sign & Following Behavior:**
  - **Factory 1–2–3 Following Distances:** All three Driving Personalities match factory ACC distance bars — **Aggressive = 1 bar** (`0.80–0.85 s`), **Standard = 2 bars** (`1.10–1.15 s`), **Relaxed = 3 bars** (`1.40–1.45 s`) — with `+0.10 s` extra margin on vision-only cars.
  - **Coast Instead of Brake-Stabbing:** Gently lifts throttle and coasts (or uses smooth EV regen on Mach-E / Lightning) when traffic slows slightly ahead, while keeping instant full-strength braking whenever traffic slows hard.
  - Glides smoothly to a clean **`0.0 mph`** finish at red lights and stop signs, hands off seamlessly to radar behind stopped cars, keeps a `10 s` gas-override hold when you press through an early stop, and takes off hands-free when traffic moves.
- **Better Turn-In, Auto Calibration & Snappier `comma four`:**
  - Angle-steering cars (Nissan, Toyota TSS3, Subaru, Volvo, etc.) no longer flash false "steering limit" warnings during healthy turn-in, larger torque-steering SUVs/trucks anticipate curves earlier, steering stays active through slow creeping turns, and holding the wheel during engage never triggers an accidental lane-change nudge.
  - Quietly calibrates camera offset, radar alignment, and hood length as you drive, runs **~40% faster** on `comma four`, queues dashcam clips onroad and encodes them offroad (zero onroad CPU spikes), lists newest drives first in **Stratosphere** Drive Review, supports an onroad GPS / CN0 / USB3 debug overlay under **Developer → ui debug mode** plus nav-model route wiring, adds StarPort touch-calibration reset & car-certificate fallbacks, and includes one-tap privacy-scrubbed **Give Feedback**.

---

## Extra Upgrades for Ford, Lincoln & GM Drivers

### All 15 Angle-Steering Fords & Lincolns
*Lincoln Aviator, Ford Explorer, F-150, F-150 Lightning, Expedition, Lincoln Navigator (2022–23), Ranger, Mustang Mach-E, Escape (MK4 & MK4.5), Bronco Sport, Maverick, Focus, Edge, and Mondeo*

- **Stratosphere Clean-Sheet Steering Controller:** Built directly around Ford's decoded steering hardware — predicts upcoming curves ahead of steering-rack lag, holds steady accuracy all the way through the apex, and keeps straightaways crisp without steering chatter, strictly inside factory Panda safety limits.
- **Dedicated Platform Calibrations:** Factory-measured steering curves for **CD6** (Aviator / Explorer), **Mustang Mach-E** (bringing gentle bends from `77.4%` and sharp turns from `120.1%` right to `~100%`, with zero curve-exit opposite pull), and **CAN-FD Trucks/SUVs** (F-150 / Lightning, fixing `14%` weak straightaway steering and `15%` sharp-turn oversteer plus automatic steering handoff recovery after manual nudges).
- **Self-Tuning Feel & Stratosphere Drive Review:** Automatically dials in your steering feel over normal drives without oscillating sliders, and displays vehicle-specific drive cards (hiding irrelevant gas/pinion gauges on EVs and non-pinion models) plus automatic privacy-scrubbed steering calibration data in **Give Feedback**.
- **Show BlueCruise UI on Cluster:** Optional toggle on supported CAN-FD Ford/Lincoln models to display the native hands-free BlueCruise graphic right on your instrument cluster.
- **Smooth 10-Speed Gas Takeoffs (Full Power Kept on EVs):** Smooth 1st-gear launches, full **`2.0 m/s²`** 2nd-gear pull so merges feel brisk instead of bogged down, and automatic brief lift-off to break 10-speed rev-hang — while keeping instant full-power EV launches on **Mustang Mach-E** and **F-150 Lightning**.
- **Automatic Yaw-Sensor Zeroing & Better Radar:** Learns and removes **`99.4%`** of factory yaw-sensor drift at red lights, clears lane-centering nag popups while keeping collision alerts active, doubles Ford radar update rate (`16.7 Hz`) with unfreeze protection, and stops false *"Communication Issue"* chimes.

### Lincoln Aviator & Ford Explorer (2020–24)
- **5× Faster Steering (`100 Hz`) & Straightaway Pole Cancellation:** Matches Ford's native camera steering rate within **`±2%`** from `11–72 mph`, continuously cancels CD6's slow straightaway steering-rack lag (`280–360 ms -> 140 ms`, adding **`+5.4° to +8.1°`** phase margin), and projects true sub-highway straightaway delay (`+80 ms` across `22–45 mph`) that fades cleanly to **`0 ms`** in curves (`0.5 -> 1.5 /km`) — cutting suburban curve-exit overshoot **3.1×** (`13.9 -> 4.6 cm`) and adding **`+8.6 cm`** inside-line clearance.
- **Smoother Daily Braking, Stronger Urgent Stops & Highway Following:** Keeps everyday mild (`-2.0 m/s³`) and moderate (`-3.5 m/s³` up to `-1.2 m/s²`) braking silky smooth (`1.45 m/s³` real-route p95 jerk, `0` Chill-mode phantom brakes) while progressively opening urgent braking up to **`14.0 m/s³`** — recovering **`+3.4–4.1 m`** stopped-lead bumper clearance (`0` FCW) and **`+0.5–1.05 m`** highway cut-in clearance, alongside prompt **`0.34 s`** Auto-Hold breakaway with fail-closed blocked-lead vetos.

### Nexteer Heavy-Duty Steering Protection *(Aviator, Explorer, F-150, Lightning, Expedition, Navigator, Ranger & 2020–21 Chevy Silverado / GMC Sierra 1500)*
- Monitors live steering-motor health (heat/power limits, low battery voltage, high motor current, and temporary denials) and gently softens steering commands before hitting a hard wall.
- Uses real exterior vehicle widths for curb clearance, and gives **2020–21 Silverado / Sierra 1500** **3× faster** recovery from temporary steering lockouts.

---

## Getting Started

1. **Install** by entering `dusknoir.net/install` under **Custom Software** on your comma device. Recommended daily-driver settings turn on automatically on first boot — and never overwrite changes you make later.
2. **Just Drive** — all 15 Ford & Lincoln angle-steering models automatically use the unified **Stratosphere Controller** with the right calibration for your vehicle.
3. **Review Drives or Send Feedback** — open **Stratosphere** on your phone (`http://<device-ip>:8082` or via StarPort) to view **Your Steering**, check **Auto Mount & Radar Calibration**, or tap **Give Feedback** anytime.

---

<details>
<summary><strong>Pre-Configured Out-of-the-Box Defaults</strong></summary>

- **All vehicles:** Bundled **Polaris Vega 2** driving model, Curve Speed Controller + status indicator (`Normal` comfort, Slippery Road Slowdown & Map-Ahead Curve Preview enabled), Lane Centering (`100%` strength, `35%` E2E authority), Automatic Lane Changes (requires cruise, close gap), Faster Takeoffs (with automatic manual-turn protection), Coast Downhills, Automatic Turn Initiation, Force Stops, Always-On Lateral, Gentle Curve Slowdown, Green Light / Lead Departing / Loud Blindspot Alerts, Parked Motion Monitoring, automatic offroad updates, sensible SLC offset presets, and Factory 1–2–3 ACC distance bars (Standard Bar 2 default).
- **Angle-Steering Fords & Lincolns:** Unified **Stratosphere Controller** (`20 Hz` on CAN-FD & Classic CAN; **`100 Hz`** + **Use Pinion Yaw Sensor** on CD6 Aviator & Explorer) with live **Auto-Learn** enabled.

</details>

<details>
<summary><strong>Safety Philosophy</strong></summary>

AviatorPilot drives strictly through factory-supported lane-centering (**LCA**) and adaptive-cruise (**ACC**) interfaces. It **never** flashes custom steering-rack firmware, **never** uses ParkAid or Emergency Steering Assist, and **never** weakens Panda safety limits — adding pinion checksum fallback verification, 100 Hz cadence-scaled safety bounds, live EPS health tapering, vehicle body-envelope curb guards, uncommanded-turn blocking, and automatic VIN/remount reset protection on learned calibration.

</details>

---

## Credits & Third-Party Notices

- **[openpilot](https://comma.ai/openpilot)** by comma.ai — core driving, perception, safety, and Panda foundation.
- **[StarPilot](https://github.com/StarPilotHQ/StarPilot)** by firestar5683 and contributors — fork base, Galaxy companion app, Lane Centering 2.0, Force Stops, StarPilot Ford controller, and model runner.
- **[BluePilot](https://github.com/BluePilotDev/bluepilot)** (`bp-7.0` / `bp-7.1` / `bp-dev`) principally developed by [Alan Polk](https://github.com/alan-polk) and BluePilot contributors — Ford lateral control library, AngleSmoother anti-weave, Delphi MRR radar freeze hold, highway following smoother, and Ford cluster HUD.
- **[sunnypilot](https://github.com/sunnypilot/sunnypilot)** — shared openpilot enhancements and HKG angle steering work.

Upstream contributors do not maintain or endorse AviatorPilot; please direct questions and issues to [DuskyProjects/AviatorPilot](https://github.com/DuskyProjects/AviatorPilot). See [CREDITS.md](CREDITS.md) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for full provenance and licenses (including Apache 2.0 Material Design Icons in `LICENSE-MDI`, MIT, and upstream notices).

> This project retains upstream components from Haibin Wen and SUNNYPILOT LLC subject to the notices preserved in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
