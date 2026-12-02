# AviatorPilot

[![Branch](https://img.shields.io/badge/branch-stable-blue)](https://github.com/DuskyProjects/AviatorPilot/tree/stable)
[![Last Commit](https://img.shields.io/github/last-commit/DuskyProjects/AviatorPilot)](https://github.com/DuskyProjects/AviatorPilot)
[![Base](https://img.shields.io/badge/base-StarPilot_7.0.3_%2B_BluePilot_7.1-1f4b99)](https://github.com/DuskyProjects/AviatorPilot)
[![Hardware](https://img.shields.io/badge/hardware-comma_four-black)](https://comma.ai)

**AviatorPilot** is a driving-quality-first openpilot fork built on **StarPilot `7.0.3`** (`openpilot 0.11.3`) and **BluePilot `7.1`**. It started as a deep engineering build for the **2020–24 Lincoln Aviator** and **2020–24 Ford Explorer**, and grew into a refined daily-driver upgrade packed with **universal improvements that make openpilot smoother, safer, and smarter on every supported vehicle** — without manual calibration, mount repositioning, or endless slider tweaking.

> **Install URL (comma 3 / 3X / four → Custom Software):**
> `duskyprojects.github.io/install`
>
> *(Enter this directly into **Custom Software** on your comma setup screen — all lowercase, HTTPS, works on comma 3, comma 3X, and comma four.)*

---

## Why Use AviatorPilot?

Stock forks often feel robotic in everyday suburban driving: hugging curbs when a lane line fades, braking way too early for red lights and creeping forward at 2 mph, drifting slightly off-center because your comma isn't mounted dead-center, or flashing random *"Communication Issue"* alarms on healthy drives.

AviatorPilot fixes those real-world pain points directly.

### Better for Everyone (Any Supported Vehicle)

- **Stops Pushing Toward Curbs in Curves:** On suburban roads where one lane line fades next to a curb, stock Lane Centering guesses a wide lane width and pushes you straight toward the curb — or fights the driving model on the outside of a curve. AviatorPilot adds a universal road-edge & outside-curve guard so Lane Centering stays dead-center on straights without ever pushing you toward a curb.
- **Hands-Free Traffic Takeoffs (All OP-Long Radar Cars):** No more sitting still waiting for you to tap the gas when the car ahead pulls away. AviatorPilot launches smoothly on its own behind departing traffic while still holding firmly for red lights and stop signs.
- **Instant Braking From Cruise:** Fixes an underlying cruise-control windup bug that could cause a multi-second hesitation followed by a sudden brake jolt when transitioning from cruising to slowing down.
- **Natural, Human-Like Red-Light Stopping (All OP-Long Cars):** Brings smooth distance-controlled stopping to **all** openpilot-longitudinal vehicles (not just 3–5 specific models), removes phantom moving-car headway from stationary stop lines, approaches at a natural pace, and settles cleanly right at the line instead of creeping at 1–3 mph.
- **Cleaner Stop-and-Go Queue Pull-Ups (All Radar Cars):** In Experimental Mode, lets radar pull smoothly up to a natural gap behind stopped traffic instead of stopping 20–30 feet short while keeping full emergency E2E brake override.
- **Calmer Highway Tracking (Less Micro-Hunting):** Gently damps tiny lane-centering steering nudges above 40 mph once you're already centered within ~7 inches — cutting highway micro-chatter by up to 75% while keeping full curve authority and sustained drift correction active.
- **Learns Your Mount & Radar Automatically (+ Stratosphere Dashboard):** No need to peel off and reposition your comma mount. AviatorPilot quietly learns your camera's lateral mount offset (even with Always-On Lateral enabled, preserving warmup progress across short drives), radar alignment (offset + angle), and hood length — with a live **Auto Mount & Radar Calibration** card and one-tap reset right in **Stratosphere**.
- **Weight-Aware Curve Slowdown:** Automatically adjusts gentle curve slowdown based on your vehicle's actual curb weight — nimble sedans keep brisk curve speeds while heavier SUVs and trucks ease comfortably into tight turns.
- **Faster `comma four` & Working Blind-Spot Vision (`V-ASM`):** Moves slow power/thermal reads off the main loop and fixes `vasm_monitor` single-core CPU bottlenecks (cutting inference time by ~40% and ending endless camera-disconnect reconnect loops that starved the UI).
- **Ready Out of the Box (Polaris Vega 2 + Curated Defaults):** Ships with **Polaris Vega 2** bundled as the default driving model (no Wi-Fi download needed) and pre-configured with Lane Centering (`80%` strength, `35%` model path), Automatic Lane Changes (requiring cruise, with gap closing), Faster Takeoffs, Coast Downhills, Automatic Turn Initiation, Green Light / Lead Departing / Loud Blindspot Alerts, Parked Motion Monitoring, automatic updates, and sensible Speed Limit Controller presets — while keeping Standard following distance and never overwriting your own later edits.
- **AviatorPilot Device Branding & Stratosphere Companion UI:** Features a custom glowing `comma AVIATOR` winged boot splash, **AviatorPilot** on-device Home & settings screens, and **Stratosphere** — a bright sunlit-clouds Day theme and deep thunderstorm Night theme web companion, including a built-in **Give Feedback** page that attaches sanitized vehicle specs, ECU firmware, tuning sliders, crash tracebacks, and control logs (with VIN, serial, GPS, and passwords automatically stripped).

### Extra Upgrades for Ford, Lincoln & GM Drivers

- **Live Steering Auto-Tuning & `Your Steering` Dashboard in Stratosphere (All Angle-Steering Ford & Lincoln Models):** Automatically learns subtle steering feel refinements (low-speed curves, highway sweepers, straightaway dampening, lane changes, and anti-ping-pong lane centering strength) while you drive in both **StarPilot Controller** and **BluePilot Angle** modes across all 14 angle-steering Ford & Lincoln models — paired with unlocked angle feel sliders, a per-vehicle Auto Learn toggle, and a parked-only drive review dashboard in Stratosphere showing full-drive curve tracking, lane centering, and drive-to-drive progress *(excludes Transit LKA steering; pauses automatically if you select BluePilot Curvature)*.
- **2× Faster Delphi MRR Radar (Ford/Lincoln):** Uses all four radar scan modes instead of discarding half of them, doubling radar refresh from `8.3 Hz` to **`16.7 Hz`** and cutting detection delay in half for quicker reactions to cut-ins and slowing traffic.
- **No More False *"Take Control Immediately"* Alarms (Ford/Lincoln):** Extends StarPilot's Ford late-input reconciliation (previously limited only to the Mustang Mach-E) to **all** qualified Ford and Lincoln models, eliminating brief 2-second *"Communication Issue"* takeover chimes caused by normal millisecond CAN jitter.
- **Verified Nexteer EPS Protections & Controller Upgrades (Select Ford/Lincoln & GM Trucks):** Built strictly from verified Nexteer RH850 EPS firmware — verified Nexteer Ford platforms (**2020–24 Aviator**, **2020–24 Explorer**, **2021–23 F-150**, **2022–23 F-150 Lightning**, **2022–24 Expedition**, and **2024 Ranger**) default to **StarPilot Controller** with steering overrun-wall protection, EPS current-load tapering, dynamic highway/recovery ramp shaping, fast `RampOut` recovery, smoother > 50 mph highway following, EV low-speed braking polish on F-150 Lightning, and true truck/SUV exterior body widths for curb clearance. Verified Nexteer GM T1XX trucks (**2020–21 Chevrolet Silverado 1500** & **GMC Sierra 1500**) get **3× faster** temporary lockout recovery, high-speed slew-wall shaping, accurate steering delay calibration, and true full-size truck width for curb clearance. Unverified platforms remain untouched.
- **Smoother Mild Braking Across All Fords:** Extends gentle brake-onset rate limiting during mild highway and suburban slowdowns from Mach-E/CD6 to the entire Ford & Lincoln lineup while keeping full hard-braking authority for stops and FCW.
- **BluePilot `7.1` Refinements:** Includes radar unfreeze protection when shifting from Reverse to Drive, smoother highway following above 50 mph, audible FCW alerts, clean cluster lane rendering, and cleared factory TJA nags.

### Purpose-Built for 2020–24 Lincoln Aviator & Ford Explorer (CD6)

The Aviator (`LINCOLN_AVIATOR_MK2`) and Explorer (`FORD_EXPLORER_MK6`) share Ford's CD6 steering rack, radar, ABS, and 10-speed transmission. AviatorPilot unlocks the full CD6 control stack on both while keeping each vehicle's true weight, balance, and body dimensions:

- **5× Faster Steering (`100 Hz`):** Matches Ford's native camera command rate instead of updating at `20 Hz`, noticeably sharpening corner entry and cutting steering lag.
- **Tighter Corners Without Straightaway Ping-Pong:** Closed-loop pinion feedback and curve preview hold through tight suburban turns, while a road-curvature-aware damper cuts straightaway lane weaving in half without resisting real curves.
- **Smooth 10-Speed Braking & Responsive Highway Following:** Tuned specifically for the `10R60` transmission so low-speed braking stays progressive without abrupt brake slams, and highway following lets off the gas cleanly the moment traffic slows instead of hanging on the throttle.

---

## Real-World Results

Measured from back-to-back daily driving logs on the same vehicle vs. stock StarPilot + BluePilot:

- **~31% tighter curve tracking** with in-curve accuracy now up to **`97.7%`**, virtually zero steering max-out (`0.01%`), and **zero** curb-bound Lane Centering pushes on curbed 40–45 mph curves.
- **50% fewer lane-weaving (ping-pong) episodes**, holding within **`~1 cm`** of dead center on straights (`~3 inches` typical variation).
- **100% hands-free takeoffs from stops** — every stop behind departing traffic launched on its own with **zero** gas-pedal nudges (as quick as **`0.17 s`** roll-away) and **zero** false launches during a nearly 1-minute red-light wait.
- **~79% fewer hard braking spikes** with immediate cruise-to-brake response (eliminating 1–6 second braking delays and highway throttle hang) and smooth, natural red-light stops.
- **2× faster live radar (`16.7 Hz`, `99.9%` valid)** and **87% lower peak system timing jitter** on `comma four`.
- **Zero** steering, cruise, CAN, or Panda safety faults across full mixed city/highway drives.

---

## Quick Setup (Pre-Configured Out of the Box)

AviatorPilot automatically sets up its recommended settings on first boot (without ever overwriting your own later tweaks):

- **Pre-enabled for every vehicle:** Lane Centering (`80%` strength, `35%` model path), Automatic Lane Changes (requiring cruise, with gap closing), Faster Takeoffs, Coast Downhills, Automatic Turn Initiation, Force Stops, Always-On Lateral, Gentle Curve Slowdown, Green Light / Lead Departing / Loud Blindspot Alerts, Parked Motion Monitoring, automatic updates, and Standard (`1.45 s`) following distance.
- **Auto-enabled on 2020–24 Aviator & Explorer (CD6):** **StarPilot Controller** (`100 Hz`) and **Use Pinion Yaw Sensor** turn on automatically on your very first drive.
- **Default driving model included:** **Polaris Vega 2** ships bundled out of the box — no Wi-Fi model download needed to get started *(all other StarPilot models remain available in Stratosphere → Models)*.

---

## Safety Philosophy

AviatorPilot drives strictly through factory-supported steering (**LCA**) and cruise (**ACC**) interfaces. It **never** flashes custom EPS firmware, **never** uses ParkAid or Emergency Steering Assist, and **never** weakens Panda safety limits — in fact, it adds tighter Panda pinion checksum verification, 100 Hz cadence-scaled limits, vehicle body-envelope curb checking, and strict vehicle/VIN reset guards on all learned calibration.

---

<details>
<summary><strong>For Developers: Tests, Simulator & On-Device Builds</strong></summary>

```bash
# Run core AviatorPilot, curb guard, ForceStop, mount calibration & telemetry tests
PYTHONPATH=.:opendbc_repo python3 -m unittest \
  openpilot.starpilot.lateral.tests.test_lane_centering \
  openpilot.starpilot.lateral.tests.test_lane_runtime \
  openpilot.starpilot.lateral.tests.test_mount_calibration \
  openpilot.starpilot.longitudinal.tests.test_force_stop \
  openpilot.starpilot.longitudinal.tests.test_force_stop_runtime \
  openpilot.starpilot.tests.test_aviator_autotune \
  openpilot.starpilot.tests.test_aviator_control \
  openpilot.starpilot.tests.test_aviator_defaults_and_eps \
  openpilot.starpilot.tests.test_aviator_review \
  openpilot.starpilot.tests.test_aviator_nextgen \
  openpilot.system.hardware.tests.test_thermal_telemetry \
  openpilot.system.hardware.tests.test_power_telemetry -v

# Run 100 Hz CD6 closed-loop simulator & Panda safety mirror check
python3 tools/aviator/calibrate_nextgen.py --sim

# Rebuild Panda H7 firmware on-device
scons -u -j2 panda/board/obj/panda_h7.bin.signed panda/board/obj/version
```

</details>

---

## Credits & Third-Party Notices

- **[openpilot](https://comma.ai/openpilot)** by comma.ai — core driving, perception, safety, and Panda foundation.
- **[StarPilot](https://github.com/StarPilotHQ/StarPilot)** by firestar5683 and contributors — fork base, Galaxy companion app, Lane Centering 2.0, Force Stops, StarPilot Ford controller, and model runner.
- **[BluePilot](https://github.com/BluePilotDev/bluepilot)** (`bp-7.0` / `bp-7.1` / `bp-dev`) principally developed by [Alan Polk](https://github.com/alan-polk) and BluePilot contributors — Ford lateral control library, Delphi MRR radar freeze hold, highway following smoother, and Ford cluster HUD.
- **[sunnypilot](https://github.com/sunnypilot/sunnypilot)** — shared openpilot enhancements and HKG angle steering work.

Upstream contributors do not maintain or endorse AviatorPilot; please direct questions and issues for this fork to [DuskyProjects/AviatorPilot](https://github.com/DuskyProjects/AviatorPilot). See [CREDITS.md](CREDITS.md) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for full provenance and third-party license notices (including Apache 2.0 Material Design Icons in `LICENSE-MDI`, MIT, and applicable upstream notices).

> This project retains upstream components from Haibin Wen and SUNNYPILOT LLC subject to the notices preserved in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
