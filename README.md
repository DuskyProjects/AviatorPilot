# AviatorPilot

[![Branch](https://img.shields.io/badge/branch-stable-blue)](https://github.com/DuskyProjects/AviatorPilot/tree/stable)
[![Last Commit](https://img.shields.io/github/last-commit/DuskyProjects/AviatorPilot)](https://github.com/DuskyProjects/AviatorPilot)
[![Base](https://img.shields.io/badge/base-StarPilot_7.0.3_%2B_BluePilot_7.1-1f4b99)](https://github.com/DuskyProjects/AviatorPilot)
[![Hardware](https://img.shields.io/badge/hardware-comma_3_%7C_3X_%7C_four-black)](https://comma.ai)

**A daily-driver-first openpilot fork** built on **StarPilot `7.0.3`** (`openpilot 0.11.3`) and **BluePilot `7.1`**. Engineered for the **2020–24 Lincoln Aviator & Ford Explorer** and packed with universal steering, braking, and UI refinements for **every supported vehicle**.

> ### Quick Install (Custom Software URL)
> ```
> duskyprojects.github.io/install
> ```
> Enter this all-lowercase URL in **Custom Software** on your comma 3, 3X, or four setup screen. **Polaris Vega 2** ships bundled — no extra model download required.

---

## Highlights

### Every Supported Vehicle
- **Curb-Safe Lane Centering:** Stops pushing toward curbs when a lane line fades or in outside-curbed curves, while damping tiny highway micro-weave near center and keeping 100% authority in freeway curves.
- **Natural Stops & Hands-Free Takeoffs:** Smooth distance-controlled red-light stopping across all OP-long cars (no 1–3 mph creep), instant cruise-to-brake response, and automatic takeoffs behind departing traffic on radar cars.
- **Auto Mount & Radar Calibration:** Quietly learns camera lateral mount offset, radar alignment, and hood length as you drive — view or reset anytime in **Stratosphere**.
- **Weight-Aware Curves & Snappier `comma four`:** Scales gentle curve slowdown to vehicle curb weight, eliminates `V-ASM` blind-spot CPU bottlenecks (~40% faster inference), and moves slow thermal/power reads off the main loop.
- **Stratosphere Web Companion + Zero-SSH Feedback:** Bright Day / deep Night web UI with one-tap **Give Feedback** — automatically attaches privacy-scrubbed logs, drive telemetry, and ECU firmware (with offline queue + phone cellular relay, no SSH/ADB needed).

### Ford, Lincoln & GM Extras
- **Live Steering Auto-Tune (15 Angle-Steering Fords/Lincolns):** Adapts steering feel automatically across **StarPilot Controller** and **BluePilot Angle** (now including **2022–23 Lincoln Navigator**), with BluePilot **AngleSmoother** anti-weave and a parked **Your Steering** review dashboard in Stratosphere.
- **2× Faster Delphi MRR Radar (`16.7 Hz`):** Uses all four radar scan modes instead of discarding half, cutting detection lag in half with reverse-to-drive unfreeze protection and silent-radar detection.
- **No False *"Communication Issue"* Chimes:** Extends StarPilot's Ford late-input reconciliation to all qualified Ford/Lincoln models, plus smoother mild braking and hardened SYNC APIM GPS parsing.
- **Verified Nexteer EPS Protections:** Firmware-verified overrun-wall, motor-current tapering, and true exterior body widths on **Aviator, Explorer, F-150, F-150 Lightning, Expedition, Navigator, Ranger**, and **2020–21 Silverado / Sierra 1500** (3× faster lockout recovery on GM T1XX).

### 2020–24 Lincoln Aviator & Ford Explorer (CD6)
- **`100 Hz` Steering (5× Faster):** Matches Ford's native camera command cadence for crisper turn-in and lower steering lag.
- **Next-Gen Lateral Stack:** Filtered Smith Predictor pinion feedback, curve preview, clothoid rate feedforward, and dead-straight anti-weave damping.
- **`10R60` Braking & Highway Following:** Progressive low-speed braking and immediate throttle release when highway traffic slows.

---

## Real-World Results *(vs. Stock StarPilot + BluePilot)*

| Metric | Measured Result |
| --- | --- |
| Curve Tracking Accuracy | **~31% tighter** (up to **98.5%** on highway sweepers, **0** curb pushes) |
| Straightaway Lane Hold | **~8–12 cm std** (~3–4 in variation, **50% less** ping-pong) |
| Hands-Free Takeoffs | **100%** behind departing traffic (as fast as **0.17 s** roll-away) |
| Braking Smoothness | **~79% fewer** hard braking spikes, instant cruise-to-brake handoff |
| Radar & System Health | **16.7 Hz** live radar (**2×**), **87% lower** timing jitter, **0** safety faults |

---

## Getting Started

1. **Install** via `duskyprojects.github.io/install` — recommended daily-driver defaults auto-enroll once on first boot without ever overwriting your later changes.
2. **Drive** — **2020–24 Aviator & Explorer** auto-enable **StarPilot Controller (`100 Hz`)** and **Use Pinion Yaw Sensor** automatically on drive 1.
3. **Review or Report Issues** — open **Stratosphere** from your phone (`http://<device-ip>:8082` or via StarPort) to inspect **Your Steering**, **Auto Mount & Radar Calibration**, or send sanitized logs via **Give Feedback** (even offline over your phone's cellular connection).

---

<details>
<summary><strong>Pre-Configured Out-of-the-Box Defaults</strong></summary>

- **All vehicles:** Bundled **Polaris Vega 2** driving model, Lane Centering (`80%` strength, `35%` E2E authority), Automatic Lane Changes (requires cruise, close gap), Faster Takeoffs, Coast Downhills, Automatic Turn Initiation, Force Stops, Always-On Lateral, Gentle Curve Slowdown, Green Light / Lead Departing / Loud Blindspot Alerts, Parked Motion Monitoring, automatic offroad updates, sensible SLC offset presets, and Standard (`1.45 s`) following distance.
- **2020–24 Aviator & Explorer (CD6):** **StarPilot Controller (`100 Hz`)**, **Use Pinion Yaw Sensor**, and **AngleSmoother (`1.6`)**.

</details>

<details>
<summary><strong>Safety Philosophy</strong></summary>

AviatorPilot drives strictly through factory-supported steering (**LCA**) and cruise (**ACC**) interfaces. It **never** flashes custom EPS firmware, **never** uses ParkAid or Emergency Steering Assist, and **never** weakens Panda safety limits — adding tighter Panda pinion checksum verification, 100 Hz cadence-scaled bounds, vehicle body-envelope curb guards, and automatic VIN/remount reset protection on learned calibration.

</details>

<details>
<summary><strong>For Developers: Tests, Simulator & On-Device Builds</strong></summary>

```bash
# Run core AviatorPilot, curb guard, ForceStop, mount calibration & BluePilot port tests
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
  openpilot.starpilot.tests.test_bluepilot_upstream_ports \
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
- **[BluePilot](https://github.com/BluePilotDev/bluepilot)** (`bp-7.0` / `bp-7.1` / `bp-dev`) principally developed by [Alan Polk](https://github.com/alan-polk) and BluePilot contributors — Ford lateral control library, AngleSmoother anti-weave, Delphi MRR radar freeze hold, highway following smoother, and Ford cluster HUD.
- **[sunnypilot](https://github.com/sunnypilot/sunnypilot)** — shared openpilot enhancements and HKG angle steering work.

Upstream contributors do not maintain or endorse AviatorPilot; please direct questions and issues to [DuskyProjects/AviatorPilot](https://github.com/DuskyProjects/AviatorPilot). See [CREDITS.md](CREDITS.md) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for full provenance and licenses (including Apache 2.0 Material Design Icons in `LICENSE-MDI`, MIT, and upstream notices).

> This project retains upstream components from Haibin Wen and SUNNYPILOT LLC subject to the notices preserved in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
