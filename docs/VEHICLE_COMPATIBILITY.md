# Vehicle Compatibility

AviatorPilot supports every vehicle supported by **StarPilot `7.1.0`** (`openpilot 0.11.3`, `AGNOS 20.8.3`), and adds dedicated steering, braking, and EPS-protection upgrades for Ford, Lincoln, and select GM trucks.

This page is deliberately honest about **what has been road-calibrated from real driving logs** versus **what runs a safe baseline ready to calibrate via Give Feedback**.

---

## Ford & Lincoln Platforms (16 Models)

All 15 angle-steering Ford & Lincoln platforms run AviatorPilot's unified **Stratosphere Controller** strictly inside factory Panda safety limits. Every angle model receives exact `C²` marginal-gain integral lookahead (zero mid-curve gain cliffs), AC-around-DC steady-curve weave damping, `C¹` S-curve turn-in filtering, universal silent-attenuation recovery, manual-turn release hold, platform-aligned live Auto-Tune, yaw-sensor auto-zeroing, and `PlantSysId v2` calibration logging in **Give Feedback**.

| Vehicle | Years | Bus / Rate | Calibration Status | Key Features |
| --- | --- | --- | --- | --- |
| **Lincoln Aviator MK2** | 2020–24 | Classic CAN · **`100 Hz`** | **Road-Calibrated** *(primary dev vehicle)* | `100 Hz` steering, `C²` integral lookahead + AC curve-weave damping, soft-knee 20 Hz step rounder, pinion yaw sensor, straightaway rack-pole cancellation, `+80 ms` sub-highway straight delay, 10R60 launch/shift-lift polish, Nexteer T3T6 EPS health guard. |
| **Ford Explorer MK6** | 2020–24 | Classic CAN · **`100 Hz`** | **Road-Calibrated** *(shared CD6 hardware)* | Same CD6 `100 Hz` steering, `C²` integral lookahead + curve-weave damping, pinion yaw sensor, straightaway rack-pole cancellation, 10-speed gas launch/shift-lift polish, Nexteer T3T6 EPS health guard. |
| **Ford Mustang Mach-E** | 2021–24 | CAN-FD · `20 Hz` | **Road-Calibrated** *(Issues #2, #9, #10, #17, #19, #20)* | Full-speed `PlantSysId` lookahead table (`10–32 m/s`, `0.10 s` delay), `C²` cliff-free integral, Ford EV `200 ms` ABS transient debounce, hysteresis EV turn-coast feather-out, full EV takeoff power preserved, optional BlueCruise cluster UI. |
| **Ford F-150 Lightning** | 2022–23 | CAN-FD · `20 Hz` | **Road-Calibrated** *(Issues #7, #8, #12, #13, #16, #18, #21)* | Measured `160/60 ms` rack model, `0.08 s` initial delay, `C²` cliff-free `22–34 mph` neighborhood lookahead, Ford EV `200 ms` ABS transient debounce, crisp alpha-long set-speed convergence, Nexteer EPS guard, full EV takeoff power, optional BlueCruise cluster UI. |
| **Ford F-150 MK14** | 2021–23 | CAN-FD · `20 Hz` | **Shared CAN-FD BOF Calibration** | Shares Lightning's calibrated CAN-FD BOF `C²` steering model & `0.08 s` initial delay, Nexteer EPS guard, 10R80 gas launch/shift-lift polish, optional BlueCruise cluster UI. |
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
| **Chevrolet Silverado 1500 / GMC Sierra 1500** | 2020–21 | Firmware-verified Nexteer EPS health protection, real exterior body-width curb bounds, `0.20 s` verified actuator delay, and **3× faster** recovery from temporary steering lockouts — plus all universal improvements below. |

*(Unverified K2XX / D2XX / E2XX GM platforms remain at upstream StarPilot / openpilot defaults so nothing is changed without real verification.)*

---

## All Other Supported Vehicles *(Toyota, Lexus, Hyundai, Kia, Genesis, Honda, Acura, VW, Audi, Skoda, Subaru, Nissan, Tesla, Volvo, Chrysler/Jeep/Ram, Mazda, Rivian, etc.)*

Every non-Ford vehicle keeps its upstream openpilot / StarPilot steering controller and safety rules intact, while gaining AviatorPilot's shared daily-driver upgrades:

- **Lane Centering & Auto Lane Change:** Straightaway AND steady-curve AC weave damping, closing-velocity damping, exit-ramp gore anchoring, narrow-lane centering (`2.15–2.60 m`), unmarked-road side hold (LHD & RHD), curb-safe curve protection, gentle strength auto-tuning (capped at `115%`), and city-aware Auto Lane Change (`4-lane` dashed-line + road-edge fallback + 1-tick flicker smoothing + AOL-ready defaults).
- **Longitudinal & Curve Speed:** Factory 1–2–3 ACC follow bars, smooth everyday coasting/braking with early E2E full-stop preview and full urgent stopping power, smooth walking-pace `EnhancedStop` finishes (`-1.25 m/s²` crawl floor, zero standstill queue brake pumping), calm manual-turn & corner-exit acceleration taper, realistic speed-limit-aware symmetric curve slowdowns (`25 mph` neighborhood bends never over-slowed), and rough-road comfort gating.
- **Safety & Comfort:** Direction-specific uncommanded-turn & unblinkered-swerve blocking (active down to `3.4 mph`), AGNOS `20.8.3` parity with custom winged AviatorPilot boot logo, natural road-camera brightness, offroad dashcam encoding, GPU camera transforms, and one-tap privacy-scrubbed **Give Feedback**.

For the full list of upstream openpilot vehicle ports and hardware requirements, see [opendbc_repo/docs/CARS.md](../opendbc_repo/docs/CARS.md).
