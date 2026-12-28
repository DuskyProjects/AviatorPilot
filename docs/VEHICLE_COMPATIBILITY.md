# Vehicle Compatibility

AviatorPilot supports every vehicle supported by **StarPilot `7.1.4`** (`openpilot 0.11.3`, `AGNOS 20.8.3`), and adds dedicated steering, braking, and EPS-protection upgrades for Ford, Lincoln, and select GM trucks.

This page is deliberately honest about **what has been road-calibrated from real driving logs** versus **what runs a safe baseline ready to calibrate via Give Feedback**.

---

## Ford & Lincoln Platforms (16 Models)

All 15 angle-steering Ford & Lincoln platforms run AviatorPilot's unified **Stratosphere Controller** strictly inside factory Panda safety limits. Every angle model receives exact `C²` marginal-gain integral lookahead (zero mid-curve gain cliffs), AC-around-DC steady-curve weave damping, `C¹` S-curve turn-in filtering, universal silent-attenuation recovery, manual-turn release hold, platform-aligned live Auto-Tune, yaw-sensor auto-zeroing, and `PlantSysId v2` calibration logging in **Give Feedback**.

| Vehicle | Years | Bus / Rate | Calibration Status | Key Features |
| --- | --- | --- | --- | --- |
| **Lincoln Aviator MK2** | 2020-24 | Classic CAN · **`100 Hz`** | **Road-Calibrated** *(primary dev vehicle · 2,000-mi validated)* | `100 Hz` steering, saturated `0..45 m/s` `C²` integral lookahead (`+0.1%` @ 78 mph), `0.67-1.4 Hz` highway curve-weave damping, tightened soft-knee 20 Hz step rounder (`-50.8%` step accel), bounded CD6 AutoTune `[0.88, 1.12]`, pinion yaw sensor, natural 10R60 non-WOT acceleration envelope & exact set-speed hold (no RPM-cut hacks), Nexteer T3T6 EPS health guard. |
| **Ford Explorer MK6** | 2020-24 | Classic CAN · **`100 Hz`** | **Road-Calibrated** *(shared CD6 hardware)* | Same CD6 `100 Hz` steering, saturated `0..45 m/s` `C²` integral lookahead + `0.67 Hz` curve-weave damping, soft-knee step rounder, bounded AutoTune, pinion yaw sensor, natural 10-speed non-WOT acceleration envelope & exact set-speed hold, Nexteer T3T6 EPS health guard. |
| **Ford Mustang Mach-E** | 2021–24 | CAN-FD · `20 Hz` | **Road-Calibrated** *(Issues #2, #9, #10, #17, #19, #20, #26, #39–#41)* | Full-speed `PlantSysId` lookahead table (`10–32 m/s`, `0.10 s` delay), `C²` cliff-free integral, stock-safe regen/friction braking (`-0.42 / -0.50 / -0.15`, `MIN_GAS = -0.50`, no Lightning `EvDecelRequest`) + uphill stop guard, Ford EV `200 ms` ABS transient debounce, standstill resume, full EV takeoff power, optional BlueCruise cluster UI. |
| **Ford F-150 Lightning** | 2022–23 | CAN-FD · `20 Hz` | **Road-Calibrated** *(Issues #7, #8, #12, #13, #16, #18, #21, #24–#32)* | Measured `160/60 ms` rack model, `0.08 s` initial delay, `C²` cliff-free lookahead, Lightning `EvDecelRequest` with uphill stop guard + Ford EV `200 ms` ABS transient debounce, cold-wake bus discovery retry, crisp alpha-long set-speed convergence, Nexteer EPS guard, full EV takeoff power, optional BlueCruise cluster UI. |
| **Ford F-150 MK14** | 2021-23 | CAN-FD · `20 Hz` | **Shared CAN-FD BOF Calibration** | Shares Lightning's calibrated CAN-FD BOF `C²` steering model & `0.08 s` initial delay, Nexteer EPS guard, natural 10R80 non-WOT acceleration envelope & exact set-speed hold, optional BlueCruise cluster UI. |
| **Ford Expedition MK4** | 2022–24 | CAN-FD · `20 Hz` | **Baseline + Ready to Calibrate** | Uses CAN-FD BOF controller & Nexteer EPS guard; 10-speed gas launch polish; submit one Give Feedback report to verify exact wheelbase/lookahead fit. |
| **Lincoln Navigator MK4** | 2022–23 | CAN-FD · `20 Hz` | **Baseline + Ready to Calibrate** | Uses CAN-FD BOF controller & Nexteer EPS guard; 10-speed gas launch polish; submit one Give Feedback report to fine-tune. |
| **Ford Ranger MK2** | 2024 | CAN-FD · `20 Hz` | **Baseline + Ready to Calibrate** | Uses CAN-FD BOF controller & Nexteer EPS guard; optional BlueCruise cluster UI; submit one Give Feedback report to fine-tune. |
| **Ford Escape MK4.5** | 2023–24 | CAN-FD · `20 Hz` | **Baseline + Ready to Calibrate** | Uses CAN-FD SUV controller, universal silent-attenuation recovery, and scaled straightaway lead; submit one Give Feedback report to calibrate. |
| **Ford Escape MK4 / Kuga** | 2020–23 | Classic CAN · `20 Hz` | **Baseline + Ready to Calibrate** | Uses Classic CAN C2/CD4 controller, silent-attenuation recovery, and scaled straightaway lead; submit one Give Feedback report to calibrate. |
| **Ford Bronco Sport MK1** | 2021–24 | Classic CAN · `20 Hz` | **Baseline + Ready to Calibrate** | Uses Classic CAN C2/CD4 controller, silent-attenuation recovery, and scaled straightaway lead; submit one Give Feedback report to calibrate. |
| **Ford Maverick MK1** | 2022–24 | Classic CAN · `20 Hz` | **Baseline + Ready to Calibrate** | Uses Classic CAN C2/CD4 controller, silent-attenuation recovery, and scaled straightaway lead; submit one Give Feedback report to calibrate. |
| **Ford Focus MK4** | 2018–22 | Classic CAN · `20 Hz` | **Baseline + Ready to Calibrate** | Uses Classic CAN C2/CD4 controller, silent-attenuation recovery, and scaled straightaway lead; submit one Give Feedback report to calibrate. |
| **Ford Edge MK2** | 2019–24 | Classic CAN · `20 Hz` | **Baseline + Ready to Calibrate** | Uses Classic CAN C2/CD4 controller, silent-attenuation recovery, and scaled straightaway lead; submit one Give Feedback report to calibrate. |
| **Ford Mondeo MK5** | 2014–22 | CAN-FD · `20 Hz` | **Baseline + Ready to Calibrate** | Uses CAN-FD / C2 controller, silent-attenuation recovery, and scaled straightaway lead; submit one Give Feedback report to calibrate. |
| **Ford Transit MK5** | 2025 | LKA Steering | **Stock LKA** | Uses standard LKA steering path (not an angle-steering LCA platform); receives all shared universal lane-centering, braking, and UI improvements. |

> **Want factory-exact calibration for your Ford or Lincoln?**
> Drive normally for 10–15 minutes (mix of 25–45 mph streets and a short highway stretch if possible), then open the web companion (`http://<device-ip>:8082`) and tap **Give Feedback**. AviatorPilot automatically attaches privacy-scrubbed `PlantSysId v2` steering-lag, lookahead, lane-centering, and takeoff data — no SSH, GPS, or VIN required.

---

## GM Trucks (T1XX)

| Vehicle | Years | AviatorPilot Upgrades |
| --- | --- | --- |
| **Chevrolet Silverado 1500 / GMC Sierra 1500** | 2020–21 | Firmware-verified Nexteer EPS health protection, real exterior body-width curb bounds, `0.20 s` verified actuator delay, StarPilot `7.1.4` GM FLM transition compatibility, and **3× faster** recovery from temporary steering lockouts — plus all universal improvements below. |

*(Unverified K2XX / D2XX / E2XX GM platforms remain at upstream StarPilot / openpilot defaults so nothing is changed without real verification.)*

---

## All Other Supported Vehicles *(Toyota, Lexus, Hyundai, Kia, Genesis, Honda, Acura, VW, Audi, Skoda, Subaru, Nissan, Tesla, Volvo, Chrysler/Jeep/Ram, Mazda, Rivian, etc.)*

Every non-Ford vehicle keeps its upstream openpilot / StarPilot steering controller and safety rules intact, while gaining AviatorPilot's shared daily-driver upgrades:

- **Lane Centering & Auto Lane Change:** Straightaway AND steady-curve AC weave damping, closing-velocity damping, exit-ramp gore anchoring, narrow-lane centering (`2.15–2.60 m`), unmarked-road side hold (LHD & RHD), curb-safe curve protection, highway-crown anti-yo-yo strength auto-tuning (`0.20 m` / `5.5 s` / `180 s` upward cooldown), and city-aware Auto Lane Change (`4-lane` dashed-line + road-edge fallback + Schmitt hysteresis + AOL-ready defaults).
- **Longitudinal & Curve Speed:** Factory 1-2-3 ACC follow bars, smooth everyday coasting/braking with early E2E full-stop preview and full urgent stopping power, accurate stop-bar `EnhancedStop` finishes (`2.25 m/s^2` E2E red-light safety envelope + `<= 4.5 m` horizon crawl guard, zero standstill queue brake pumping), disengage-head open-road Chronos speed-bleed recovery + `145 m` distant-lead horizon floor, calm manual-turn & corner-exit acceleration taper, **right-censored `CurveSpeedController` comfort learning** + realistic heavy-SUV curve approach timing (`2.45 m/s²`, `3.2 s` lookahead, `25 mph` neighborhood bends & `75 mph` interstate sweepers never over-slowed), and rough-road comfort gating.
- **Safety & Comfort:** Direction-specific uncommanded-turn & unblinkered-swerve blocking (active down to `3.4 mph`), Comma 4 `locationd` stale `GYRO_BIAS` auto-recovery, StarPilot `7.1.4` Horizon Dock + AGNOS `20.8.3` parity with Stratosphere Nightfall/Umbra/Onroad branding and Galaxy theme switch, natural road-camera brightness, offroad dashcam encoding, GPU camera transforms, and one-tap privacy-scrubbed **Give Feedback**.

For the full list of upstream openpilot vehicle ports and hardware requirements, see [opendbc_repo/docs/CARS.md](../opendbc_repo/docs/CARS.md).
