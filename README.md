# AviatorPilot

[![Branch](https://img.shields.io/badge/branch-stable-blue)](https://github.com/DuskyProjects/AviatorPilot/tree/stable)
[![Last Commit](https://img.shields.io/github/last-commit/DuskyProjects/AviatorPilot)](https://github.com/DuskyProjects/AviatorPilot)
[![Base](https://img.shields.io/badge/base-StarPilot_7.0.3_%2B_BluePilot_7.1-1f4b99)](https://github.com/DuskyProjects/AviatorPilot)
[![Hardware](https://img.shields.io/badge/hardware-comma_four-black)](https://comma.ai)

**AviatorPilot** is a driving-quality-first openpilot fork built on **StarPilot `7.0.3`** (`openpilot 0.11.3`) and **BluePilot `7.1`**. It started as a deep engineering build for the **2020–24 Lincoln Aviator** and **2020–24 Ford Explorer**, and grew into a refined daily-driver upgrade packed with **universal improvements that make openpilot smoother, safer, and smarter on every supported vehicle** — without manual calibration, mount repositioning, or endless slider tweaking.

> **Install URL (comma device → Custom Software):**
> `installer.comma.ai/DuskyProjects/AviatorPilot/stable`

---

## Why Use AviatorPilot?

Stock forks often feel robotic in everyday suburban driving: hugging curbs when a lane line fades, braking way too early for red lights and creeping forward at 2 mph, drifting slightly off-center because your comma isn't mounted dead-center, or flashing random *"Communication Issue"* alarms on healthy drives.

AviatorPilot fixes those real-world pain points directly.

### Better for Everyone (Any Supported Vehicle)

- **Stops Pushing Toward Curbs in Curves:** On suburban roads where one lane line fades next to a curb, stock Lane Centering guesses a wide lane width and pushes you straight toward the curb — or fights the driving model on the outside of a curve. AviatorPilot adds a universal road-edge & outside-curve guard so Lane Centering stays dead-center on straights without ever pushing you toward a curb.
- **Hands-Free Standstill Self-Launches (All OP-Long Radar Cars):** Eliminates the sit-and-wait delay behind departing traffic. When a radar-confirmed car pulls away and the driving model agrees to go, CEM releases cleanly without waiting for a `54 m` clear horizon, Fast Lead Takeoff fires its breakaway pulse without being blocked by standstill path jitter or negative Kalman `vEgo` undershoot, and Force Stop avoids false `"Enhanced Stop"` holds behind close stopped traffic — while preserving 100% of red-light, stop-sign, and `AlwaysHoldEnhancedStops` safety vetoes.
- **Zero-Lag Braking From Cruise (Universal PID Anti-Windup Fix):** Fixes a core `PIDController` dynamic-limit windup trap where a dynamically shrinking acceleration ceiling near set speed left stale positive integrator trapped above `pos_limit` — eliminating multi-second braking refusal and sudden `-1.1 m/s²` decel cliffs when transitioning from cruise to braking.
- **Natural, Human-Like Red-Light Stopping (All OP-Long Cars):** Brings smooth kinematic distance-controlled stopping to **all** openpilot-longitudinal vehicles (not just 3–5 specific models), removes phantom moving-car headway from stationary stop lines, approaches at a natural `1.65 m/s²` pace, and settles cleanly right at the line instead of creeping at 1–3 mph.
- **Cleaner Stop-and-Go Queue Pull-Ups (All Radar Cars):** In Experimental Mode, lets radar pull smoothly up to a natural gap behind stopped traffic instead of stopping 20–30 feet short while keeping full emergency E2E brake override.
- **Calmer Highway Tracking (Less Micro-Hunting):** Gently damps tiny lane-centering steering nudges above 40 mph once you're already centered within ~7 inches — cutting highway micro-chatter by up to 75% while keeping full curve authority and sustained drift correction active.
- **Learns Your Mount & Radar Automatically (+ Stratosphere Dashboard):** No need to peel off and reposition your comma mount. AviatorPilot quietly learns your camera's lateral mount offset (even with Always-On Lateral enabled, preserving warmup progress across short drives), radar alignment (offset + angle), and hood length — with a live **Auto Mount & Radar Calibration** card and one-tap reset right in **Stratosphere**.
- **Weight-Aware Curve Slowdown:** Automatically adjusts gentle curve slowdown based on your vehicle's actual curb weight — nimble sedans keep brisk curve speeds while heavier SUVs and trucks ease comfortably into tight turns.
- **Faster `comma four` & Working Blind-Spot Vision (`V-ASM`):** Moves slow power/thermal reads off the main loop and fixes `vasm_monitor` single-core CPU bottlenecks (cutting inference time by ~40% and ending endless camera-disconnect reconnect loops that starved the UI).
- **AviatorPilot Device Branding & Stratosphere Companion UI:** Features a custom glowing `comma AVIATOR` winged boot splash, **AviatorPilot** on-device Home/Alerts/Settings screens, and **Stratosphere** — a bright sunlit-clouds Day theme and deep thunderstorm Night theme web companion.

### Extra Upgrades for Ford & Lincoln Drivers

- **2× Faster Delphi MRR Radar:** Uses all four radar scan modes instead of discarding half of them, doubling radar refresh from `8.3 Hz` to **`16.7 Hz`** and cutting detection delay in half for quicker reactions to cut-ins and slowing traffic.
- **No More False *"Take Control Immediately"* Alarms:** Extends StarPilot's Ford late-input reconciliation (previously limited only to the Mustang Mach-E) to **all** qualified Ford and Lincoln models, eliminating brief 2-second *"Communication Issue"* takeover chimes caused by normal millisecond CAN jitter.
- **Smoother Mild Braking Across All Fords:** Extends gentle brake-onset rate limiting during mild highway and suburban slowdowns from Mach-E/CD6 to the entire Ford & Lincoln lineup while keeping full hard-braking authority for stops and FCW.
- **BluePilot `7.1` Refinements:** Includes radar unfreeze protection when shifting from Reverse to Drive, smoother highway following above 50 mph, audible FCW alerts, clean cluster lane rendering, and cleared factory TJA nags.

### Purpose-Built for 2020–24 Lincoln Aviator & Ford Explorer (CD6)

The Aviator (`LINCOLN_AVIATOR_MK2`) and Explorer (`FORD_EXPLORER_MK6`) share Ford's CD6 steering rack, radar, ABS, and 10-speed transmission. AviatorPilot unlocks the full CD6 control stack on both while keeping each vehicle's true weight, balance, and body dimensions:

- **5× Faster Steering (`100 Hz`):** Matches Ford's native camera command rate instead of updating at `20 Hz`, noticeably sharpening corner entry and cutting steering lag.
- **Tighter Corners Without Straightaway Ping-Pong:** Closed-loop pinion feedback and curve preview hold through tight suburban turns, while a road-curvature-aware damper cuts straightaway lane weaving in half without resisting real curves.
- **Smooth 10-Speed Braking & Responsive Highway Following:** Tuned specifically for the `10R60` transmission so low-speed braking stays progressive without abrupt brake slams, high-speed takeoff PID limits taper cleanly with speed, and highway smoothing feathers only unhurried brake onset (`-0.8 m/s³`) with instant throttle release instead of hanging positive acceleration into slowing traffic.
- **Live Auto-Tuning & `Your Steering` Dashboard in Stratosphere:** Learns subtle steering feel refinements over time while you drive, with a clean parked-only review page in Stratosphere showing full-drive curve tracking, lane centering, and drive-to-drive progress.

---

## Real-World Results

Measured from live daily driving telemetry on `comma four` (including a full **43-minute, 43-segment** mixed city/highway drive on `702ac3c116` plus back-to-back comparisons against stock StarPilot + BluePilot):

- **Dead-center lane keeping & curve precision:** **`-1.2 cm`** mean straightaway offset (`7.7 cm` median `|offset|`, `23.5 cm` p95 across 86,943 clean cruising frames > 22 mph), **`97.7%`** median in-curve curvature tracking (`cC / dC`), **`0.01%`** steering saturation, and **zero** curb-bound Lane Centering pushes on curbed 40–45 mph curves.
- **100% hands-free standstill launches (`4 / 4`):** Every engaged stop on the 43-minute drive self-launched automatically with **`0` gas-pedal prompts** (down to **`0.17 s`** roll-away behind departing traffic), **`0`** false red-light launches across a 54.5 s red-light wait, and **`0`** false `"Enhanced Stop"` holds behind close traffic.
- **Instant braking onset (no lag cliffs or highway throttle hang):** Eliminated `1.2–6.1 s` cruise-to-brake PID windup delays (`ui = +1.7..+2.34` trapped above `pos_limit = +0.20`) and `2.4–6.4 s` highway smoother throttle hangs (`-0.10 m/s³`) — verified via Drive 10 closed-loop replay to engage braking immediately on the first frame instead of hanging positive throttle, while keeping smooth red-light stops (`~79%` fewer hard braking spikes vs. stock).
- **2× faster live radar (`16.7 Hz`, `99.9%` valid)** and **87% lower peak system timing jitter** on `comma four`.
- **100% clean system health across 43 minutes:** **Zero** Panda safety faults, **zero** CAN timeouts/invalid frames, **zero** EPS steering faults, and **zero** ACC faults.

---

## Quick Setup (Recommended Stratosphere Settings)

Everything works great right out of the box. For the best experience in **Stratosphere** (your device's web companion at `http://<comma-ip>:8082`):

- **Driving Model:** **Polaris Vega 2** *(fastest and smoothest in on-device testing)*
- **Ford Lateral Controller:** **StarPilot Controller** *(runs the 100 Hz CD6 stack)*
- **Use Pinion Angle Curvature:** **ON** *(eliminates factory yaw-sensor drift)*
- **Use StarPilot Auto Learn:** **ON** *(enables live mount/radar learning + steering auto-tune)*
- **Lane Centering:** **ON** *(Strength `80%`, E2E Authority `35%`, Offset `0.0`)*
- **Openpilot Longitudinal & Force Stops:** **ON** *(Offset `0 ft`, tweak `±2–6 ft` to personal taste)*
- **Always On Lateral & Curve Speed:** **ON** *(optional, recommended for everyday comfort)*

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
