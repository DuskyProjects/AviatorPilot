# AviatorPilot

[![Branch](https://img.shields.io/badge/branch-stable-blue)](https://github.com/DuskyProjects/AviatorPilot/tree/stable)
[![Last Commit](https://img.shields.io/github/last-commit/DuskyProjects/AviatorPilot)](https://github.com/DuskyProjects/AviatorPilot)
[![Base](https://img.shields.io/badge/base-StarPilot_7.0.3_%2B_BluePilot_7.1-1f4b99)](https://github.com/DuskyProjects/AviatorPilot)
[![Hardware](https://img.shields.io/badge/hardware-comma_3_%7C_3X_%7C_four-black)](https://comma.ai)

**A smoother, sharper, daily-driver-first openpilot fork** built on **StarPilot `7.0.3`** (`openpilot 0.11.3`) and **BluePilot `7.1`**.

Originally engineered on a **Lincoln Aviator**, AviatorPilot now brings major real-world steering, stopping, and comfort upgrades to **all 15 angle-steering Ford & Lincoln models** — plus meaningful everyday improvements for **every other supported car** (GM, Toyota, Hyundai/Kia, Honda, VW, Nissan, Subaru, Tesla, Volvo, and more).

> ### Quick Install (Custom Software URL)
> ```
> dusknoir.net/install
> ```
> Enter this all-lowercase URL in **Custom Software** on your comma 3, 3X, or four setup screen. The **Polaris Vega 2** driving model comes built in — no separate download needed.

---

## Real-World Improvements *(Over other tested forks)*

Every number below is measured across **620,000+ frames of real road data** and closed-loop track benchmarks — no guesswork.

| What You Feel Behind the Wheel | Measured Improvement | What It Means on the Road |
| --- | --- | --- |
| **Highway Curves (`55+ mph`)** | **~30–39% tighter tracking** & **~150–170 ms faster turn-in** | Holds `98–99%` of the curve right from entry instead of drifting wide and catching up late. |
| **Suburban & Backroad Curves (`38–55 mph`)** | **~27–39% tighter tracking** | Smooth, predictable arc through winding roads with `100%` steady-state curve accuracy. |
| **City & Neighborhood Turns (`11–38 mph`)** | **~15–41% tighter tracking** & up to **~70% stronger low-speed response** | Fixes sluggish city turn-in and mid-turn understeer so turns feel crisp and natural. |
| **Highway Lane Centering** | **~15–29% steadier** & centered within **`0.2 in`** average | Tracks dead center instead of hugging the right side of the lane on crowned highways. |
| **Straightaway Ping-Ponging** | **~68% less side-to-side weave** | Calms highway sway automatically without softening steering in real bends. |
| **Red Lights & Traffic Stops** | **Natural glide right up to the line/car** | Eliminates 20–36 ft early stops and jarring 1–2 mph brake slams, while smoothly handing off to radar behind stopped cars. |
| **Sensor Accuracy & Safety** | **99.4% yaw-sensor drift eliminated**, **0** safety faults | Automatically zeros crooked factory yaw sensors at red lights and monitors steering-motor health live. |

---

## What's Improved for Every Car

Even if you don't drive a Ford, AviatorPilot upgrades your daily drive out of the box:

- **Smarter, Steadier Lane Centering:**
  - Automatically calms down straightaway side-to-side sway ("ping-ponging") without robbing steering power in real highway curves or letting the car drift off-center on crowned roads.
  - Quietly fine-tunes your **Lane Centering Strength** over time (backing off if your car weaves, nudging up if it hugs one side) while always respecting your manual slider adjustments.
  - Refuses to push toward a curb when a lane line disappears or on the outside of curbed bends.
- **Natural Red-Light & Stopped-Traffic Braking:**
  - Glides smoothly all the way to the stop line instead of braking hard 20+ feet early or slamming the brakes at 1–2 mph right before coming to a stop.
  - Hands control seamlessly to your radar when a stopped car appears ahead, so you pull up to a normal gap behind traffic instead of stopping 30+ feet back.
  - Pressing the gas pedal to override an early stop actually keeps the system out of your way for a full 10 seconds instead of immediately braking again the moment you lift off.
  - Hands-free automatic takeoff when stopped traffic ahead pulls away.
- **Better Turn-In & Fewer False Warnings Across Brands:**
  - Angle-steering cars (Nissan, Toyota TSS3, Subaru, Volvo, etc.) no longer flash false "steering limit" warnings during normal, healthy turn-in on slower steering racks.
  - Larger torque-steering SUVs and trucks anticipate curves earlier so they don't feel lazy entering a turn.
- **Smarter Curve Speeds & Auto Calibration:**
  - Curve Speed Controller ships ready to go with **Relaxed / Normal / Spirited** comfort presets, automatic slowdowns when the road is slippery, map-ahead curve preview, and one-tap learning from your recent drives.
  - Quietly calibrates your comma's camera offset, radar alignment, and hood length as you drive.
- **Snappier `comma four` + Effortless Feedback:**
  - Faster, cooler performance on `comma four` (smoother frame pacing and ~40% faster model execution).
  - Clean **Stratosphere** phone web UI with Day/Night themes and one-tap **Give Feedback** — automatically sends privacy-scrubbed logs over Wi-Fi or your phone's cellular data with zero technical setup.

---

## Extra Upgrades for Ford, Lincoln & GM Drivers

### All 15 Angle-Steering Fords & Lincolns
*Lincoln Aviator, Ford Explorer, F-150, F-150 Lightning, Expedition, Lincoln Navigator (2022–23), Ranger, Mustang Mach-E, Escape (MK4 & MK4.5), Bronco Sport, Maverick, Focus, Edge, and Mondeo*

- **Next-Gen Steering Control:** Predicts upcoming bends before your steering rack even starts lagging, tracks through the apex with closed-loop precision, and stays calm on dead-straight highways — all strictly inside factory steering limits.
- **Self-Tuning Feel & Parked Steering Review:** Automatically dials in your steering multipliers over normal driving (no more oscillating sliders) and shows an easy-to-read per-drive breakdown in **Stratosphere** when parked.
- **Automatic Yaw-Sensor Zeroing:** Many Fords leave the factory with a slightly crooked yaw sensor. AviatorPilot quietly learns and zeros out that offset while you sit at a red light, keeping steering centered even on models without pinion sensors.
- **Smooth Gas-Engine Takeoffs (Without Holding Back EVs):** Prevents Ford 10-speed automatics from hanging in 1st gear near redline on hard launches, while keeping instant full-power takeoffs on **Mustang Mach-E** and **F-150 Lightning**.
- **Clean Dashboard & Better Radar:** Removes constant lane-centering nag popups on the instrument cluster, keeps audible collision alerts working, doubles Ford radar update rate (`16.7 Hz`) with unfreeze protection, and stops false *"Communication Issue"* chimes.

### Lincoln Aviator & Ford Explorer (2020–24)
- **5× Faster Steering (`100 Hz`):** Matches Ford's native camera steering rate and uses a decoded model of Ford's own steering controller so city turns feel crisp and linear instead of sluggish on entry and twitchy on exit.
- **Smoother Low-Speed Braking & Highway Following:** Progressive brake feel in stop-and-go traffic and immediate throttle lift when highway traffic slows ahead.

### Nexteer Heavy-Duty Steering Protection *(Aviator, Explorer, F-150, Lightning, Expedition, Navigator, Ranger & 2020–21 Chevy Silverado / GMC Sierra 1500)*
- Watches live steering-motor health (heat/power limits, low battery voltage, high motor current, and temporary denials) and gently softens steering commands before hitting a hard wall.
- Uses real exterior vehicle widths for curb clearance, and gives **2020–21 Silverado / Sierra 1500** 3× faster recovery from temporary steering lockouts.

---

## Getting Started

1. **Install** by entering `dusknoir.net/install` under **Custom Software** on your comma device. Recommended daily-driver settings turn on automatically the first time you boot — and never overwrite changes you make later.
2. **Just Drive** — Ford & Lincoln angle-steering models automatically use the unified **Stratosphere Controller** with the best settings for your vehicle.
3. **Check Your Drive or Send Feedback** — open **Stratosphere** on your phone (`http://<device-ip>:8082` or via StarPort) to view **Your Steering**, check **Auto Mount & Radar Calibration**, or tap **Give Feedback** anytime.

---

<details>
<summary><strong>Pre-Configured Out-of-the-Box Defaults</strong></summary>

- **All vehicles:** Bundled **Polaris Vega 2** driving model, Curve Speed Controller + status indicator (`Normal` comfort, Slippery Road Slowdown & Map-Ahead Curve Preview enabled), Lane Centering (`100%` strength, `35%` E2E authority), Automatic Lane Changes (requires cruise, close gap), Faster Takeoffs, Coast Downhills, Automatic Turn Initiation, Force Stops, Always-On Lateral, Gentle Curve Slowdown, Green Light / Lead Departing / Loud Blindspot Alerts, Parked Motion Monitoring, automatic offroad updates, sensible SLC offset presets, and Standard (`1.45 s`) following distance.
- **Angle-Steering Fords & Lincolns:** Unified **Stratosphere Controller** (`20 Hz` Next-Gen on CAN-FD & Classic CAN; **`100 Hz`** + **Use Pinion Yaw Sensor** on CD6 Aviator & Explorer) with live **Auto-Learn** enabled.

</details>

<details>
<summary><strong>Safety Philosophy</strong></summary>

AviatorPilot drives strictly through factory-supported lane-centering (**LCA**) and adaptive-cruise (**ACC**) interfaces. It **never** flashes custom steering-rack firmware, **never** uses ParkAid or Emergency Steering Assist, and **never** weakens Panda safety limits — adding pinion checksum fallback verification, 100 Hz cadence-scaled safety bounds, live EPS health tapering, vehicle body-envelope curb guards, and automatic VIN/remount reset protection on learned calibration.

</details>

<details>
<summary><strong>For Developers: Architecture, Tests & Simulator</strong></summary>

See [`AGENTS.md`](AGENTS.md) for verified sign laws, decoded Ford CD6 PSCM physics (`FIH_LA_function`), multi-vehicle platform gates, and deploy rules, and [`docs/HANDOFF.md`](docs/HANDOFF.md) for the complete drive-by-drive engineering ledger.

```bash
# Run core AviatorPilot, multi-vehicle Wave 2, ForceStop, curb guard & BluePilot port tests
PYTHONPATH=.:opendbc_repo python3 -m unittest \
  openpilot.starpilot.tests.test_aviator_nextgen \
  openpilot.starpilot.tests.test_aviator_control \
  openpilot.starpilot.tests.test_aviator_defaults_and_eps \
  openpilot.starpilot.tests.test_aviator_autotune \
  openpilot.starpilot.tests.test_aviator_review \
  openpilot.starpilot.tests.test_bluepilot_upstream_ports \
  openpilot.starpilot.tests.test_ford_ci_registration \
  openpilot.starpilot.tests.test_wave2_multi_vehicle \
  openpilot.starpilot.longitudinal.tests.test_force_stop \
  openpilot.starpilot.longitudinal.tests.test_force_stop_runtime \
  openpilot.starpilot.longitudinal.tests.test_vision_stop \
  openpilot.starpilot.lateral.tests.test_lane_centering \
  openpilot.starpilot.curve_speed.tests.test_curve_upgrades \
  openpilot.starpilot.lateral.tests.test_mount_calibration -v

# Run 100 Hz CD6 & 20 Hz Ford closed-loop simulator + Panda safety mirror check
python3 tools/aviator/calibrate_nextgen.py --sim

# Rebuild Panda H7 firmware on-device
scons -u -j2 panda/board/obj/panda_h7.bin.signed panda/board/obj/version
```

</details>

---

## Credits & Third-Party Notices

- **[openpilot](https://comma.ai/openpilot)** by comma.ai — core driving, perception, safety, and Panda foundation.
- **[StarPilot](https://github.com/StarPilotHQ/StarPilot)** by firestar5683 and contributors — fork base, Galaxy companion app, Lane Centering 2.0, Force Stops, StarPilot Ford controller, and model runner.
- **[BluePilot](https://github.com/BluePilotDev/bluepilot)** (`bp-7.0` / `bp-7.1` / `bp-dev`) principally developed by [Alan Polk](https://github.com/alan-polk) and BluePilot contributors — Ford lateral control library, AngleSmoother anti-weave, Delphi MRR radar freeze hold, highway following smoother, and Ford cluster HUD.
- **[sunnypilot](https://github.com/sunnypilot/sunnypilot)** — shared openpilot enhancements and HKG angle steering work.

Upstream contributors do not maintain or endorse AviatorPilot; please direct questions and issues to [DuskyProjects/AviatorPilot](https://github.com/DuskyProjects/AviatorPilot). See [CREDITS.md](CREDITS.md) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for full provenance and licenses (including Apache 2.0 Material Design Icons in `LICENSE-MDI`, MIT, and upstream notices).

> This project retains upstream components from Haibin Wen and SUNNYPILOT LLC subject to the notices preserved in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
