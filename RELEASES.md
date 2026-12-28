# AviatorPilot (`stable`)
* Daily-driver-focused openpilot fork built on **StarPilot `7.1.4`** (`60106ec62d`, `openpilot 0.11.3`, `AGNOS 20.8.3` with Horizon Dock, GPU camera transforms & Small UI curve previews) and **BluePilot `7.1`**, with the bundled **Chronos (`chronos`, v16)** driving model, Stratosphere Nightfall/Umbra/Onroad branding, and one-line install via `dusknoir.net/install`
* **Cycle 25 *(Dec 27 Longitudinal Forensics on Routes `0000007d` & `0000007e`: Natural Ford ICE Non-WOT Envelope, Set-Speed Hold, Chronos Bleed Recovery & Stop-Bar Placement)*:**
  * **Natural Ford ICE Non-WOT Acceleration Envelope & Removal of Artificial RPM Throttle Cutouts (`longitudinal_planner.py`, `ford/carcontroller.py`):** CAN forensics across all 17 driving segments of routes `0000007d` and `0000007e` proved `0x186` (`ACCDATA`) matches BluePilot and every pull at `<= 1.40 m/s^2` shifted cleanly at `2,690` to `2,924 RPM`; only StarPilot's sustained `+2.00 m/s^2` WOT command (`7e` s20) triggered 10R60 WOT shift-hold (`3,320 RPM`) and 162 lift ticks of `-5.00` throttle cutout. Added a speed-scheduled non-WOT envelope (`_FORD_ICE_ACCEL_BP = [0.0, 4.5, 9.0, 15.0, 25.0, 40.0]`, `_FORD_ICE_ACCEL_VALS = [1.35, 1.50, 1.40, 1.20, 0.95, 0.70]`) gated strictly on Ford non-EV ICE (`self.ford_ice_accel_cap`, leaving Mach-E, Lightning, and non-Ford brands untouched), and deleted `FordIceRpmShiftGuard` (`-168` lines) from `ford/carcontroller.py`.
  * **Fixed `-0.8` to `-1.0 mph` Steady-State Set-Speed Stall (`ford/interface.py`, `longcontrol.py`):** Shifted Ford's `get_pid_accel_limits` near-cruise knee from `cruise_speed - 0.4 m/s` to `cruise_speed`, raised Ford `LongControl` gentle-cruise `pid.i` cap to `+0.35` (for `0 < a_target <= 0.45`, keeping `+0.20` spool protection above `0.45`), preserved steady-state trim at `a_target == 0.0`, and dumped positive integral promptly on active deceleration (`a_target <= -0.02`).
  * **Open-Road & 500 to 600 ft Night Chronos E2E Speed-Bleed Recovery + Distant-Lead Horizon Floor (`encouragement.py`, `longitudinal_planner.py`):** Added `clear_disengage_coast` with hysteresis (`gasPressProbs[1] >= 0.60`, `brakePressProbs[1] <= 0.28`, `px >= max(115, 6.0*v)` entry; `0.52` / `0.35` / `max(110, 5.8*v)` hold) and smooth `base_accel` lift from `model_accel` toward `0.0`, curing Chronos open-road and far-field drag while yielding instantly on real braking; extended radar headway floor to `75` to `145 m` distant moving leads when 10 s horizon confirms `>= max(100, 7.5*v)` clear road.
  * **Eliminated Stopping 10 to 12 ft Short of Stop Bars (`enhanced_stop.py`, `longitudinal_planner.py`):** Added `MODEL_E2E_ENVELOPE_DECEL = 2.25 m/s^2` strictly for `smooth_handoff` E2E red-light approaches (preserving Chill `1.65`, stop signs `1.75`, and runaway safety) so `ForceStop` stops overriding Chronos mid-approach, and guarded final `crawl_cmd = -0.90` on live `modelV2` horizon `<= 4.5 m` (read via `as_reader()` to preserve Cap'n Proto message immutability).
* **Cycle 24 *(StarPilot `7.1.4` Sync, Dec 20–27 2,000-Mile Road-Trip Calibration, Fleet Issues `#39–#41` & Stratosphere UI Overhaul)*:**
  * **StarPilot `7.1.4` (`60106ec62d`) Sync & Horizon Dock:** Merged all 18 upstream StarPilot `7.1.4` commits (Horizon Dock onroad telemetry bar, native turn-card auto-hide/popout, GM FLM steering compatibility with AviatorPilot `GM_NEXTEER_T1XX_CARS` transition hashes, and HKG EPS warning retention alongside Ford AOL brake/cancel hooks) while preserving 100% of AviatorPilot's Stratosphere UI and control upgrades.
  * **2,000-Mile Road-Trip Corner Steering Calibration & Anti-Yo-Yo (`stratosphere_controller.py`, `starpilot_controller.py`, `aviator_nextgen_control.py`, `aviator_autotune.py`, `lane_strength_autotune.py`):** Audited ~2,005 miles across 53 routes (`828` local segments, `42` full 100 Hz `rlog.zst`, `101,763` clean samples, `0` steering/CAN/ACC faults, `0` 10R60 gear hangs). Replaced linear high-speed CD6 lookahead extrapolation with empirically saturated `0..45 m/s` `M_eff(v, |k|)` (`±0.5%–3.3%`, `+0.1%` @ `78 mph`); tightened `_CD6_STEP_KNEE_VALS = (0.0010, 0.00060, 0.00045)` & `SLOPE = 0.22` (**−47.1%** peak command step, **−50.8%** `c1_accel_rms` with zero micro-correction lag); calmed `MODEL_CD6_100HZ` FOPDT inverse FF; updated CD6 FOPDT (`0.30–0.33 s` / `0.11–0.12 s`) and `AviatorPingPongDamper` (`0.35 s` spacing / `0.34` AC atten) to damp `0.67–1.4 Hz` highway steady-curve sawtooth while preserving 100% DC curve authority; bounded CD6 curve AutoTune to `[0.88, 1.12]` with `0.90..1.12` straight deadband and `60 s` cooldown; and added 2,000-mile `LaneCenteringStrength` highway-crown anti-yo-yo (`0.20 m` / `5.5 s` / `180 s` upward cooldown) in both Ford and universal AutoTuners while keeping fast `30 s` downward oscillation backoff.
  * **Right-Censored Curve Speed Learning & Natural Heavy-SUV Cornering (`curve_speed/learning.py`, `target.py`, `runtime.py`, `curve_speed.py`, `aviator_defaults.py`):** Stopped passive speed-limit cruising from self-poisoning `CurveComfortData` (`max(measured_accel, comfort(bucket))` when `not brake_pressed`), raised comfort priors (`2.10–3.10 m/s²`, `PRIOR_MASS_MIN_SCALE = 0.95`) and approach timing (`APPROACH_DECEL = 0.55`, `FARFIELD_CURVATURE_SCALE = 1.02`), refined `GentleCurveSlowdown` (`HEAVY_VEHICLE_LAT_ACCEL = 2.45`, `CRUISE_SHARP_LOOKAHEAD_TIME = 3.2 s`, `CRUISE_MAX_BRAKE = 1.15`), and added one-time `aviator-dec27-cd6-curve-reset-once` boot cleanup (pruning poisoned `< 1.95 m/s²` curve comfort buckets and resetting auto-drifted Ford sliders while preserving manual edits).
  * **Fleet Issues `#39`, `#40`, `#41` (`locationd.py`, `ford/carcontroller.py`):** Capped `observation_input_invalid` at `limit + 1` and added a `150`-sample / `10 s` cooldown stale `GYRO_BIAS` cross-check reset so Comma 4 `locationd` self-recovers without rebooting (`#39/#40`); restricted `EvDecelRequest` strictly to `FORD_F_150_LIGHTNING_MK1`, restored stock-safe Mach-E regen/friction thresholds (`-0.42 / -0.50 / -0.15`, `MIN_GAS = -0.50`) eliminating yellow Pre-Collision Assist faults on low-speed stops, and added `min(accel, accel_pitch_compensated)` uphill stop guard for both Ford EVs (`#41`).
  * **AviatorPilot Stratosphere Visual Identity (`nightfall.py`, `umbra_home.py`, `brand.py`, 23 UI modules, 46 skin PNGs):** Replaced StarPilot purple eclipse artwork with the 2:1 glowing Stratosphere winged-comma emblem (`flash-eclipse.png` `1024×512`, `umbra-rest.png` `536×240`), re-paletted all 46 Umbra skin PNGs and 23 native UI modules into Stratosphere Midnight Thunderstorm colors (`#38bdf8` / `#7dd3fc` / `#34d399` / `#0b1426`), and switched `"AviatorPilot"` home wordmarks to `FontRole.BOLD` (fixing `Sora-800.fnt`'s 10-glyph limit).
* **Cycle 23 *(Drive 41 Bookmarks & Issues #30–#32: Lightning Highway/Sub-45 Smoothing, AutoTune OLS Guard, Ford EV Regen-First Braking, SLC Override Clear & Ramp Curve-Speed Polish)*:**
  * **Eliminated Lightning Highway Curve Chatter & Sub-45 mph Straightaway Micro-Adjustments (`stratosphere_controller.py`, `gm_geometry_runtime.py`, `lane_centering.py`, `aviator_autotune.py`, `aviator_defaults.py`):** Recalibrated `_CANFD_BOF_LOOKAHEAD` at `65–72 mph` (`25.5/27.8 m → 22.6/24.4 m`, matching measured Lightning `RL38` PlantSysId `22.4–24.0 m`), removed the erroneous `+40 ms` sub-highway delay boost on Lightning (`subhwyDelayGapS = -0.055 s`), disabled sub-highway derivative straightaway lead (`straight_lead_tau_s = 0.0`) and calmed highway FOPDT on `MODEL_CANFD_BOF_20HZ` while keeping city turn-in crisp; replaced `LaneCenteringController`'s sharp `6–9.5 cm` highway-curve damping cliff and hard `0.35` `dist_ff_acc` relay step with C1 smoothstep transitions, widened small-error `base_tau` (`0.03..0.13 m`), extended `hwy_calm` down to `31 mph`, and added a wide-lane curved-ramp inside-cut guard (`> 3.65 m`, Drive 41 Bookmark #3); raised AutoTune `STRAIGHT_MIN_CORRELATION` (`0.72 → 0.85`) with an OLS attenuation upward guard (`rms_ratio < 0.96`), plus a one-time `aviator-c23-damp-reset-once` reset of auto-learned `FordHighSpeedDampening_ang` back to `1.00×` (preserving manual Galaxy values — Issues #30, #31, #32).
  * **Ford EV Regen-First Braking & Smoother Moderate Stops (`ford/carcontroller.py`):** Raised `FORD_EV_CARS` (`Lightning` & `Mach-E`) hydraulic thresholds (`release = -0.15`, `precharge = -0.42`, `brake = -0.50 m/s²`) to utilize the full `-0.50 m/s²` `AccPrpl_A_Rq` motor-regen band before blending friction brakes, and eased non-urgent moderate brake entry (`-2.0 m/s³` through `0 → -0.50 m/s²`) while keeping `FCW` and urgent (`<= -1.8 m/s²`) stops instantaneous (Issue #32).
  * **Fixed Speed Limit Control "Only Works Once" Override Latch (`speed_limits/composition.py`):** Separated `explicit_clear` (`pedal_blocked_until_release`) from `limit_changed` so auto-accepted lower speed-limit signs automatically clear a prior `SPEED_REACHED` gas-pedal override instead of staying permanently latched (Issue #30).
  * **Smoother Ramp/Incline Curve Speed, Gas-Tap Override & Open-Road Chronos Speed Hold (`curve_speed/target.py`, `curve_speed/learning.py`, `curve_speed.py`, `longitudinal_planner.py`, `encouragement.py`):** Added 2-consecutive-point spike rejection for hill-crest pitch glitches on model horizons (`len >= 10`), softened far-field curve inflation (`1.23× @ 4/km → 1.10× @ 6/km`), raised heavy-SUV/truck priors (`PRIOR_MASS_MIN_SCALE: 0.84 → 0.92`, `HEAVY_VEHICLE_LAT_ACCEL: 1.95 → 2.15 m/s²`), capped sole-binding `CSC` curve decel (`<= 1.35 m/s²`) so Sport/Aggressive global decel doesn't leak into curves, added curve gas-tap override release (`_curve_gas_override` until the curve clears, Drive 41 Bookmark #3), widened radar-headway floor range (`95 → 125 m`) for `106–110 m` matching-speed leads, and added `clear_suburban_coast` (`25–60 mph` wide-open horizon) to stop `Chronos` speed-bleed while yielding instantaneously on stop signs, lights, curves, and leads (Drive 41 & Issue #31).
* **Cycle 22 *(Issues #28 & #29 / Drive 3b: Standstill Crawl-Up & Takeoff Unblock, Radar Floor Slew Guard, Highway Speed Hold, Brake Overshoot Damping, Lane-Change Hysteresis & Lightning Cold-Wake Discovery)*:**
  * **Fixed Standstill Crawl-Up Deadlock & Faster Ford Takeoff (`longitudinal_planner.py`, `extension.py`):** Scoped Cycle-18's stop-achievement sign-inversion guard strictly to decelerating arrivals (`a_prev < -0.05`) so gentle MPC launches/crawls from rest (`a_prev >= 0`, Drive 3b `Seg 48`) are never zeroed to `0.000` into a standstill deadlock; lowered `radar_queue_pullup`'s rolling floor (`0.35 → 0.15 m/s`) and added standstill queue-crawl release behind wide opened gaps (`>= 5.8 m` moving lead or `>= 7.2 m` stopped lead while preserving `5.0 m` standstill hold); and tuned `ford_pcm_resume` (`stopped_close_lead: 7.0 → 5.2 m`, `a_target >= 0.12`, confirmation `0.25 → 0.12 s`) to cut Auto-Hold launch lag across Ford OP-long platforms.
  * **Eliminated Distant Slower-Lead Radar Floor Surge (`longitudinal_planner.py`):** Added range (`dRel <= 95 m`), closing-speed (`v_ego - v_lead <= 3.5 m/s`), mild-negative E2E cap (`<= 0.65 m/s²`), and smooth `1.4 m/s³` upward slew-rate limiting to the radar moving-lead headway floor so locking a much slower car `128 m` ahead never teleports `aTarget` from `-0.19 → +1.31 → -0.20 m/s²` (Drive 3b `Seg 38`).
  * **Eliminated Heavy-SUV Interstate Sweeper Dips & Open-Road Chronos Speed Sag (`curve_speed.py`, `encouragement.py`):** Raised highway-only (`<= 1.6 /km`) heavy-SUV comfort multipliers in `CurveSpeed.cruise_accel_cap` (`1.00 / 1.14 / 1.30 × eff_limit`, leaving tight suburban/city `>= 2.8 /km` bends `100%` unchanged) to stop false `-0.27 m/s²` cruise dips on normal 70–75 mph interstate sweepers (Drive 3b `Seg 33`); widened `Encouragement`'s `clear_straight_coast` lateral allowance (`0.35 → 0.80 m/s²`, Drive 3b `Seg 2`) and added `clear_highway_coast` (`>= 60 mph`, dead-straight `|a_lat| < 0.45`, flat 4 s forecast, down to `-0.50 m/s²`, Drive 3b `Seg 35`) while keeping all city braking, curve, and lead yields instant.
  * **Damped Ford Firm-Braking PID Overshoot (`longcontrol.py`):** Clamped Ford braking integral windup at `-0.20 m/s²` during transient brake-booster/KF1D lag (unlocking full authority if actual deceleration ever falls short by `> 0.8 m/s²`) and added prompt `1.2 m/s²/s` negative-integrator unwind as braking eases, eliminating `-0.30..-0.48 m/s²` hydraulic brake-bite overshoots (Drive 3b `Seg 9 & 42`).
  * **Eliminated Auto Lane Change `Unavailable ↔ Available` Flicker (`adjacent_lane_evidence.py`, `auto_lane_change.py`, `desire_helper.py`, `modeld.py`):** Replaced the hard `0.50` outer-lane probability cliff with a smooth `[0.45, 0.70]` blend, added a `0.20 m` Schmitt-trigger width hold once an adjacent lane is confirmed open on the active blinker, and added a `0.30 s` (`6`-frame) UI status hold in `DesireHelper` (still aborting instantaneously on blindspot, blinker cancel, or disengage, and requiring live `auto_evidence` on trigger — Issue #28).
  * **Fixed Ford F-150 Lightning Cold-Wake `"Car Unrecognized"` Glitch (`ford/discovery.py`, `car_helpers.py`):** After `can_fingerprint()` completes with OBD mux off (giving cold-waking Ford CAN-FD buses 1–2 s to wake/recover from any OBD mux CAN2 storm), if live Ford bus traffic is confirmed and FW matching failed (`full_scan` ran or `< 3` essential Ford ECUs replied), run one clean normal-bus Ford VIN + FW retry (`+ lightning_eps_retry_bus`) so cold-starting trucks recognize on the first boot without manual resets (Issue #28).
* **Cycle 21 *(Drive 3a Out-of-Lane & Weird-Turn Fixes: Road-Edge Hold, Highway 2nd-Order Damping & Turn-Bay Gore Anchor)*:**
  * **Eliminated Intersection, Turn-Bay & Ramp `EDGE_HOLD` Yanks (`lane_centering.py`):** On Drive 3a `Seg 31` (`51 mph` curve) and `Seg 36` (`43.5 mph` 4-lane boulevard intersection), as well as `Seg 1/2`, painted-line dropouts at widening intersections/ramps triggered `_road_edge_side_hold_target` (`±0.0009..±0.0011 rad/m`, winding `_edge_hold_trim` up to `0.44 m/s²`), yanking the vehicle into turn bays or `1.01 m` over the left line. Memorized total road width (`_edge_road_width`) to reject road widenings (`> +0.55 m`) and wide multi-lane arterials (`> 9.8 m`), capped edge-hold to genuine unmarked 2-lane backroads (`<= 21.5 m/s` / `48 mph`, `|base| < 0.0018`, `std <= 0.55`, jump `<= 0.65 m`, never doubling same-sign `>= 0.0010` curves), and rapidly decayed opposing edge-hold trim (`100%` spike elimination on `Seg 31` and `Seg 36`, while preserving `100%` unmarked 2-lane backroad oncoming-drift hold).
  * **Eliminated Highway S-Swerve Overshoot & 1.25 s Opposing-Model Dropout Fight (`lane_centering.py`):** On Drive 3a highway bookmarks (`Seg 14 / 22 / 27 / 28`, `63–73 mph` with Chronos reporting `2.85–3.15 m` lane widths), width-insensitive encroachment onset (`1.35 m` firing at `3–8 cm` off-center), 1st-order-only closing damping ignoring existing steering curvature, and `_fade()`'s `1.25 s` `DROPOUT_RELEASE_TAU` held stale opposite-sign LC torque (`-0.0004..-0.0008`) while Chronos reversed `+0.0004..+0.0009` to catch the swerve (`+4.3° → -4.4°` snaps). Made highway encroachment onset width-relative (`16 cm` normal / `12 cm` narrow off-center), added exact 2nd-order rotational stopping-distance damping (`_closing_velocity_scale` net of `_disturbance_accel` so crosswind/crown holding stays 100% intact, without instant-wiping learned crown trim), yielded smoothly when Chronos reverses to catch an active return, and switched opposing-model highway dropouts to rapid `0.08 s` release (`-20%` to `-43%` peak LC spikes; stale opposing hold on `Seg 22` cut from `-0.0006..-0.0004` to `0.0000`).
  * **35 mph Turn-Bay Flare Gore Anchor (`lane_tracking.py`):** Extended `SingleLineTracker` asymmetric gore anchoring to catch massive one-sided turn-bay flares (`> +0.75 m` widening, e.g., Drive 3a `Seg 9` `3.02 → 4.28 m` at `35 mph`) down to `10.0 m/s` (`22 mph`) while keeping gentle suburban widenings (`3.10 → 3.75 m`) untouched.
* **Cycle 20 *(Drive 3a Radar Moving-Lead Headway Floor Fix — `radard` `leadTwo == leadOne` Bug)*:**
  * **Fixed `near_lead_two` Always-True Veto (`longitudinal_planner.py`):** On real openpilot drives (`radard.py`), `radarState.leadTwo` duplicates `leadOne` (`d2 == d1`) whenever a single car is ahead, causing Cycle-19's `d2 < d1 + 10.0` check to stay `True` on `100%` of single-lead frames and completely suppress the radar moving-lead headway floor (leaving Drive 3a `Seg 14 / 27 / 34 / 36` stuck at `3.3–3.5 s` / `64–108 m` behind traffic). Switched to `closer_lead_two_cutin` (`d2 < d1 - 0.5`), tightened the excess-gap blend ramp to `1.05 -> 1.25×` desired `T_FOLLOW`, and distance-scaled the fused-lead lateral gate (`min(3.0, max(1.75, 0.04 * dRel))` when `modelProb >= 0.85`) so `89–99%` of Drive 3a's far-follow frames hand cleanly back to Radar MPC while preserving `100%` cut-in, red-light, stopped-lead (`Seg 31`), curve, Relaxed, and emergency braking safety.
* **Cycle 19b *(Smooth Hard Manual-Turn Takeover: Zero-Brake Coast + 0.15 s Ford EPS Yield)*:**
  * **Zero-Brake Foot-Off-Gas Hard-Turn Coast (`curve_speed.py`, `longitudinal_planner.py`, `ford/carcontroller.py`):** When the driver manually takes over a tight turn (`|steer| >= 35°` below `40 mph` with blinker/steering press or `>= 55°`, e.g., 90° right/left turns past Ford EPS's `0.02 m⁻¹` hardware ceiling), `CurveSpeed` and `LongitudinalPlanner` smoothly release curve/E2E turn braking (`4.5 m/s³`) into gentle `-0.10 m/s²` coast instead of slamming `-1.3..-2.3 m/s²` brakes mid-turn (Drive 39 Seg 6/11), and `FordManualTurnCoastGuard` drops `AccPrpl_A_Rq` smoothly (`0.14 s`) to `INACTIVE_GAS` with zero hydraulic brake pre-charge/drag on neutral coast (`actuators.accel > -0.25`) before ramping propulsion cleanly back in over `0.35 s` once unwound below `25°`. Radar MPC (`lead0`/`lead1`), `ForceStop`, `shouldStop`, `FCW`, and emergency E2E (`<= -3.0 m/s²` or `< 12 m` horizon) retain 100% full braking authority.
  * **Fast Manual Hard-Turn Lateral Yield (`stratosphere_controller.py`):** Yields Ford EPS cleanly to `Mode 0` (`LatCtl_D_Rq = 0`) within `0.15 s` on clear low/mid-speed hard manual turns (`steeringPressed`, `< 40 mph`, blinker matching turn direction past `35°` OR wheel cranked past `75°` beyond stock EPS's `0.02 m⁻¹` ceiling) instead of fighting `3–4 Nm` for `1.5–3.0 s`, holds `Mode 0` cleanly until the wheel unwinds `< 45°` and driver torque `< 0.8 Nm`, then auto-resumes smoothly with Nexteer `ramp_type = 3`.
* **Cycle 19 *(Drive 39 Chronos Longitudinal Fixes: Set-Speed Convergence, Following Headway & Early-Braking Elimination)*:**
  * **Vision-Frame `PersonalityAccelBoost` Fix (`personality_accel_boost.py`):** Referenced `plan_ahead = pos.x[-1]/pos.t[-1] - v_ref` against the model's own initial vision speed `modelV2.velocity.x[0]` (when finite and within `3.0 m/s` of `carState.vEgo`, falling back cleanly to `vEgo`), eliminating the `-0.28` median / `-0.87 m/s` p10 tall-SUV windshield vision-speed bias that starved or zeroed Aggressive/Standard boost on open roads and highways (Drive 39 Seg 4, 21, 25, 28).
  * **Dead-Straight Clear-Road Set-Speed Convergence (`encouragement.py`):** Added `clear_straight_coast` (`-0.23 < model_accel < -0.15`, `uncapped`, zero leads, `|a_lat| < 0.35 m/s²`, flat 4 s forecast `drop <= 0.40 m/s`) so Chronos's mild `-0.16..-0.22 m/s²` open-road cruise drag no longer resets `Encouragement` and holds speed `2–4 mph` below set speed (`258/258` Drive 39 drag frames recovered; Seg 4 median target `-0.031 → +0.214 m/s²`) while firm braking (`<= -0.23 / -0.25`), curves, and leads continue to yield instantaneously.
  * **Radar-Confirmed Moving-Lead E2E Headway Floor (`longitudinal_planner.py`):** Behind a healthy radar+vision fused in-lane moving lead (`radar=True`, `modelProb >= 0.5`, `vLead >= 3.0 m/s`, `|yRel| <= 1.75 m`, no closer/near `leadTwo`) on a straight road (`|a_lat| < 1.0`, future 4 s `|r|*v < 1.0`, no curve/blinker) whose model horizon extends well PAST the lead (`pos.x[-1] > dRel + max(20, 1.2*vEgo)` — preserving 100% E2E authority for any red light, stop sign, or obstacle before the lead), smoothly blends overly-conservative E2E output up toward `min(output_a_target_mpc, a_cruise)` (capped at `<= 0` if `allowThrottle=False`) once gap exceeds `1.10×` selected `T_FOLLOW` (`1.10 → 1.40×` ramp), restoring Aggressive/Standard following distance (`1,173/2,080` excess-headway frames rescued; `0/454` stopped-lead and `0/80` hard-braking frames touched) while leaving Relaxed personality and emergency E2E braking (`<= -1.8 m/s²`) completely untouched.
  * **Lead-Gated Late-Stop Preview (`longitudinal_planner.py`):** Restricted the E2E full-stop braking preview to genuinely late lead-less stops (`not (leadOne.present and leadOne.radar)`, `preview_accel <= -1.25 m/s²`, and `>= 0.45 m/s²` steeper than current `a_e2e`) so it stops stacking early extra braking onto Chronos behind radar traffic (Drive 39 Seg 35/36).
* **Cycle 18 *(Issue #27: Lightning Curve Authority, Curve-Refusal Prevention, Post-Stop Lurch Elimination & Feedback Model/Scan Diagnostics)*:**
  * **Lateral Curve Refusal & Instant "Take Control" Prevention (`uncommanded_turn_guard.py`, `controlsd.py`):** Added an extended `30–60 m` upcoming-curve preview check (`_upcoming_curve_confirmed`) to `UncommandedTurnGuard` so anticipatory curve entries never arm Trigger D while the immediate `0–25 m` segment is still straight; scoped Trigger D's `in_lane_slow_lead` above 18 mph to genuinely slower/stopped obstacles (`vLead <= max(3.5, vEgo - 1.5)`) instead of normal cars traveling at ego speed; and separated `LaneCentering.guard_applied()` trimming from `clip_curvature` saturation on angle/curvature controllers (`controlsd.py`) so soft lane-centering trims no longer falsely charge `LatControl._check_saturation` → `EventName.steerSaturated` (`"take control / turn exceeds limit"`).
  * **Lightning CAN-FD Curve Authority & Turn-In Responsiveness (`stratosphere_controller.py`):** Lifted 40–48 mph and 65 mph `_CANFD_BOF_LOOKAHEAD_LO/HI_M` values (`17.8 / 19.8 m` @ 40 mph, `19.6 / 21.8 m` @ 48 mph, `25.5 / 27.8 m` @ 65 mph) while preserving Issue #8/#12 low-speed and Issue #22 54 mph PlantSysId calibration; bypassed `_CANFD_BOF_STEP_KNEE` during active curve turn-in (`|kappa| >= 0.0028`) and raised straightaway slope `0.45 → 0.65`; stopped `LatCtlLim_D_Stat == 1 (LimitClose)` from hard-freezing `path_angle` or killing Smith Predictor on CAN-FD BOF trucks; raised heavy-truck Nexteer current thresholds (`30/35 A → 50/55 A`); shifted `ExactFopdtInverseFF` over-compensation taper onset by `+0.08 s` so Lightning drives at `liveDelayS = 0.364 s` keep strong active curve turn-in lead (still `0.0` at `0.42 s`); and kept proven CAN-FD `ramp_type = 2 (Fast)` on non-CD6 platforms.
  * **Post-Stop Push-Forward / Jerkiness Elimination (`longitudinal_planner.py`, `radar_interface.py`, `longcontrol.py`, `extension.py`, `ford/carcontroller.py`, `enhanced_stop.py`, `projection.py`):** Fixed MPC's `get_accel_from_plan()` `-a_now` sign-inversion artifact when `v_desired_filter` reaches `0.0` (eliminating `+a_target_mpc` rebound right at stop achievement); blocked `PersonalityAccelBoost` at standstill (`vEgo < 0.3`); filtered single-tick `Steer_Assist_Data` brake-dive `dRel` rebound spikes (`>= 4` ticks / `<= 0.35 m` step); zeroed positive Ford `LongControl` PID integrator hangover when finishing stops (`vEgo < 0.5, a_target <= 0`); added `0.25 s` confirmation debounce + close-stopped-lead guard to `ford_pcm_resume`; extended standstill propulsion cap (`<= 1.00 m/s²`) & smooth low-speed launch slew to `FORD_EV_CARS` with tighter `8.0 m` stopped-lead breakaway veto; stopped `EnhancedStop` `early_lead_reset` from wiping active `forcing` stops at standstill for far-side cars `15–75 m` away; and widened standstill `KF1D` undershoot tolerance to `-0.12 m/s` (at `standstill & vEgoRaw == 0`).
  * **Stratosphere Give Feedback & Model Migration (`feedback.py`, `aviator_defaults.py`):** Fixed `_collect_software_info()` reading the real active driving model (`read_receipt()` / `requested_runtime_id()` instead of hardcoded `"bundled-default"`), used sibling `qlog.zst` on multi-segment feedback scans while keeping full `rlog.zst` on bookmarks and the mid-route anchor so `mici` captures 6–12 engaged segments inside the 10 s budget, and hardened `aviator-default-model-chronos-once` to disable `randomizer` and write its completion marker only on success.
* **Cycle 17 *(Issues #24–#26: Mach-E Standstill Resume, Lightning Stop-Sign Anti-Pumping, Suburban Straightaway Stability & Auto Lane Change)*:**
  * **Issue #26 *(Mach-E & Ford OP-Long Standstill Resume Behind Departing Lead)*:** Added safe `ford_pcm_resume` standstill release in `LongitudinalExtension` (`extension.py`) so Ford OP-long platforms exit `LongCtrlState.stopping` cleanly when `EngBrakeData.AccStopMde_D_Rq == 3` (`cruiseState.standstill`) and the planner commands launch (`aTarget >= 0.1`, zero safety blockers), clearing `AccStopStat_B_Rq = 1` instead of deadlocking until gas press; added downhill standstill-launch brake release & gentle EV standstill breakaway in `ford/carcontroller.py`; cut CAN-FD `Steer_Assist_Data` opening-velocity lag from `1.0 s → 0.40 s` (`deque(maxlen=8)`) without spurious launch track-ID resets (`radar_interface.py`); extended `StoppedLeadRelease` & `_radar_lead_departure_clear` departing-lead distance cap (`18 → 35 m`, plus `GearShifter.low`); and widened `_ego_speed` standstill KF noise tolerance (`-0.01 → -0.05 m/s` at `standstill & vEgoRaw == 0`) so Mach-E `-0.012 m/s` KF undershoots never wipe `StopLightDetector` clear timers.
  * **Issue #24a *(Lightning EV Stop-Sign Brake Pumping)*:** Eliminated the `1.0 Hz` bang-bang approach cycle in `smooth_handoff_target()` (`enhanced_stop_braking.py`) by evaluating monotone pure-kinematic demand with smooth upward release slew (`1.5–2.2 m/s³`), fixed the IEEE-754 `future_speed <= 1e-6` zero-collapse bug, slewed the final-4 m `-0.90 m/s²` crawl floor (`longitudinal_planner.py`), fixed the `starpilotLongitudinalPlan` publish ordering race, smoothed committed pinhole stop-sign distance updates (`enhanced_stop.py`), and added bidirectional `1.5 m/s³` stopping release slew + mid-stop EV hydraulic hold in `ford/carcontroller.py`.
  * **Issue #24b *(Residential 25 mph Gentle Curve Slowdown & ForceStop Curve False-Lock)*:** Refined `curve_speed.py` (`CRUISE_SHARP_CURV_START: 0.0110 → 0.0112`, `CRUISE_SHARP_CURV_LAT_A: 0.65 → 0.72`, softened sharp brake ramp, speed-aware `STEER_SHORTFALL` confirmation `0.35 s` below 36 mph for 20 Hz CAN-FD truck lag, and pure-kinematic `consec >= 2` E2E `CurveSpeed.update()` immune to windshield-mount roll bias) and added true geometric curvature floor (`|r|/v`) in `enhanced_stop_runtime.py` so E2E curve slowdowns (`v_pred < v_ego`) never trick `EnhancedStop` into red-light false-locks.
  * **Issue #25a *(Lightning 25–35 mph Straightaway Left Veer)*:** Delay-aligned `LaneCenteringController._update_disturbance_accel` against camera latency, speed-scaled `DISTURBANCE_MAX_ACCEL` (`0` at `≤ 14 m/s → 0.55 m/s²` at `22 m/s`), ramped `dist_ff_acc` smoothly `18 → 22 m/s`, gated `gore_anchor` / `widening_flare` above neighborhood speeds (`≥ 16 m/s`) so normal `3.0 → 3.8 m` suburban lanes never latch `gore_anchor`, preserved calm `0.32 s` city phase margin in `base_tau`, and tightened CAN-FD RL38 post-override Mode-0 recovery (`_CANFD_ATTEN_MIN_DES_CANFD = 0.00055`, `_CANFD_ATTEN_MIN_GAP_CANFD = 0.00045`).
  * **Issue #25b *(Auto Lane Change "Automatic Change Unavailable")*:** Scoped `adjacent_lane_available()` to the near/mid maneuver horizon (`x ≤ 40 m` instead of `0–192 m`) with `0.50` outer-line clamp confidence so far-field taper and weak outer priors stop blocking open city/suburban lanes, and refreshed `sm.update(0)` post-inference in `modeld.py` before `auto_evidence()` so Chronos inference time never causes false `carState`/`carControl` staleness rejections.
  * Verified **`200 / 200` PASS (`100.0%`, Grade A `94.6 / 100`, `0` polish items)** on `AviatorTrack` and **`99.91%` survival (`22` fails / 25,000 episodes, `Side-to-Side Ping-Pong -50%`, `0.0%` fail rate on 4/5 platforms)** on RTX 4070 GPU stress fuzzing.
* **Cycle 16 *(Zero-Polish Crosswind/Narrow-Lane Centering, Single-Line Corridor Guard & Closed-Loop Responsiveness)*:**
  * Tightened closed-loop `LaneCenteringController` response (`ACQUIRE_TAU`: `0.40 → 0.22 s` under active closed-loop lateral displacement, `0.11 s` on boundary encroachment) while preserving exact `0.40 s` open-loop/zero-error timing and strict `≤ 1.0 m/s³` acceleration-rate limits, lifting `AviatorPilot Grand Closed Course` and `35 mph Crosswind` past all polish thresholds.
  * Upgraded narrow-lane (`< 3.05 m`) encroachment & low-speed ceiling (`NARROW_LOW_SPEED_MAX_LAT_ACCEL: 0.30 → 0.48 m/s²` up to `20.5 m/s`, width-scaled highway/suburban encroachment margins and gain, smooth damping fade during active boundary rescue), cutting `Narrow-Lane Squeeze` GPU fuzz failures by **`-77%` (`13 → 3`)**.
  * Upgraded straightaway crosswind & road-crown disturbance rejection (`DISTURBANCE_MAX_ACCEL = 0.55`, `DISTURBANCE_OBS_MAX_ACCEL = 1.15`, `DISTURBANCE_TAU_S = 1.1 s`, aligned `_position_trim` slew acceleration + bounded transient disturbance feedforward that fades smoothly as trim converges) and hardened `AviatorPingPongDamper` zero-cross gating (`max(0.00006, 0.35 × |curv_dc|)`) so sustained crosswind gust lulls brushing zero never false-trip straightaway damping (`Side-to-Side Ping-Pong -40%`, `hurricane_crosswind_freeway` CD6 `83.1 → 85.3`, RMS `14.2 → 12.0 cm`).
  * Added narrow unverified single-line corridor spacing cap (`effective_spacing` bounded to `max(1.28, corridor_w - 2.15)` while preserving upstream's sharp `< 2.90 m` road-edge veto), curvature-evidence visible-line deep escape (`SINGLE_LINE_RETURN_MAX_CORR = 0.00105` when opposite curb clearance `≥ 2.15 m`), smooth `0.85 s` trim decay under curb-guard clamp (no sawtooth trim wipes), and gradual exit-ramp gore flare anchoring in `SingleLineTracker`.
  * Verified **`206 / 206`** native comma four unit tests passing, **`200 / 200` PASS (`100.0%`, Grade A `94.6 / 100`, `0` polish items, `5.5 cm` fleet RMS)** across all 40 × 5-vehicle `AviatorTrack` Proving Suite runs, and **`99.91%` survival (`37 → 23` fails, `-38%`, `0.0%` fail rate on 4/5 platforms)** across a 25,000-episode RTX 4070 GPU stress fuzz sweep.
* **Cycle 15 *(167-Vehicle Ford EPS System-ID Calibrations & CAN-FD `LatCtlSte_D_Stat` Gating)*:**
  * Executed a 220-segment, 167-vehicle multi-platform Ford EPS System-ID across `commaai/commaCarSegments` (`Explorer MK6`, `F-150 MK14`, `F-150 Lightning`, `Mustang Mach-E`, `Maverick MK1`, `Escape MK4`, `Bronco Sport MK1`, `Ranger MK2`, `Focus MK4`; `R² = 0.94–0.996`), confirming universal `80–100 ms` tire relaxation lag and Aviator/Explorer CD6 speed-squared understeer (`Ku = 0.000673`, `1.61×` @ `30 m/s`) to ~2–3%.
  * Recalibrated `CAN_C2_PLANT_CONFIG` & `MODEL_CAN_C2_CD4_20HZ` (`Maverick`, `Escape`, `Bronco Sport`; 55 vehicles, `R² = 0.95–0.991`) from legacy `200/180 ms` to measured `140–160 / 120–140 ms` yaw-frame dynamics (`straight_lead_tau = 0.085–0.095 s`), eliminating over-leading and chatter on C2 Classic CAN racks.
  * Aligned `CANFD_SUV_PLANT_CONFIG` (`Mustang Mach-E`; 13 vehicles, `R² = 0.95–0.97`) to true yaw-frame (`140–160 / 110–120 ms`) with exact measured `80 ms` tire lag (`pinion_sensor_offset_s = 0.08 s`).
  * Added low-speed (`6–10 m/s`) city rack-lag breakpoints (`220/140` & `190/100 ms`) to `CANFD_BOF_PLANT_CONFIG` (`F-150` / `Lightning`; 44 vehicles, `R² = 0.96–0.996`) while keeping proven `15–30 m/s` highway/suburban dynamics (`160–150 / 60–80 ms`) locked.
  * Gated `StratosphereController` (`SmithPredictor` + online `AutoTune`) and `PlantSysIdAccumulator` strictly on PSCM-confirmed CAN-FD `0x3CC LatCtlSte_D_Stat == 2` (`ContLatCtrl`) whenever CAN-FD telemetry is live so standby/ramp-out windows can never poison disturbance trim or plant identification.
* **Cycle 14 *(Closed-Loop 3D RGB-D Breakthroughs + Chronos 1.0 Bundled Default)*:**
  * Switched the bundled default small driving model to **Chronos (`chronos`, `v16`, `sunny_chronos_qcom_v1`)** — `#1` overall (`88.3 / 100` with AviatorPilot, `0.95 s` green-light launch, `4.97 m` silky lead queue stops, `32.9 ms/frame` native QCOM) across a 9-model × 5-scene (45-run) true Closed-Loop 3D RGB-D benchmark — with automatic one-time migration (`aviator-default-model-chronos-once`) preserving future manual model selections.
  * Fixed `EnhancedStop` upstream math bugs (`enhanced_stop.py`, `enhanced_stop_braking.py`, `longitudinal_planner.py`): replaced the biased one-way red-light depth ratchet with odometry-capped symmetric recovery, removed triple-stacked margin subtraction (`SMOOTH_HANDOFF_BUMPER_BACKOFF_M: 0.45 → 0.15 m`), and added continuous physics-based `smooth_handoff_target()` with early kinematic overshoot protection (`< -2.55 m/s²`) and progressive `1.5–4.5 m/s³` jerk limiting across all speeds (eliminating the `v >= 2.5 m/s` slew-bypass slam; `9/9` models achieve zero red-light overshoots, `TSFDO +42.2 pts`, `ch2` jerk `-42%`).
  * Fixed single-line unverified-width curb-push bang-bang oscillation & highway curve AC ripple (`lane_tracking.py`, `lane_centering.py`): track `verified_spacing` separately from blind `DEFAULT_SPACING = 1.70 m`, replace hard step cliffs at `2.45 m` and `1.25 m` with `C⁰`-continuous ramps, prevent `_position_trim` windup into unlined curbs on unverified width guesses, enable `_damp_centering_reinforcement` in single-line mode, and calm centered highway AC chatter (`FORD_ANGLE_HIGHWAY_CENTER_DAMPING = 0.28` + centered highway smoothing).
  * Verified **`200 / 200` PASS (`100.0%`, Grade A `94.4 / 100`, `COMMA4 HW GATE: READY`)** across 40 × 5-vehicle Proving Suite runs and full native comma four unit + live QCOM `ChronosModelState` boot tests.
* **Cycle 13f *(Smoked Cheddar `ch2` Bundled Default + Issue #23 Ford AOL Fix)*:**
  * Switched the bundled default small driving model from `Polaris Vega 2` (`v15`) to **Smoked Cheddar (`ch2`, `v16`)** (28 MB smaller, `#1` overall in 9-model × 9-scene Route 2d dual-camera Raw + AviatorPilot Stack evaluation at live `LAT_SMOOTH_SECONDS = 0.0`) with an automatic one-time migration (`aviator-default-model-ch2-once`) so upgrading installs switch seamlessly on first boot while preserving any future manual model selection.
  * Fixed Issue #23 random Ford Mach-E AOL drops on cruise cancel & quick brake taps in `transport_pause.py` and added PII-free `aolDrops` snapshots to Stratosphere Drive Review & Give Feedback.
* **Cycle 13 *(Route 38 Forensics & Polynomial Integral Fix)*:**
  * Replaced multiplicative `k * M(k)` lookahead scheduling in `StratosphereController` with an exact **`C²` marginal-gain integral** $\Phi(|\kappa|) / |\kappa|$ across all 15 angle-steering Fords (evaluated directly at `|kappa_total|` with zero filter lag), mathematically eliminating the `+24–34%` mid-curve incremental gain cliff that pumped `0.25–0.37 Hz` steady-curve oscillations (`Seg 22/32/55/58`; `4×` smaller mid-curve lookahead swing `4.04 -> 0.99 m`).
  * Added **AC-around-DC steady-curve weave damping** in `AviatorPingPongDamper` (tapering `ExactFopdtInverseFF` and Smith proportional `u_p` during active steady-curve pumping while preserving `100%` DC curve curvature and zero-lag monotone turn-ins), universal curve-weave damping in `LaneCenteringController`, and AutoTune curve-weave protection (`CD6_LOW_SPEED_MIN_CURV = 0.0015`).
  * Fixed standstill ABS brake pumping behind stopped queues (Bookmark #1, `Seg 3`): gated `radar_queue_pullup` to rolling speeds only (`not cs.standstill and 0.35 <= v_ego < 5.0`) so stopped holds stay rock-solid at red lights.
  * Added an automatic one-time Cycle-13 auto-learned reset on first boot (`aviator-c13-autotune-reset-once`) that clears pre-Cycle-13 auto-tuned steering factors (`FordLowSpeedFactor_ang`, `FordHighSpeedFactor_ang`, `FordHighSpeedDampening_ang`, `lane_change_factor_high_ang`), auto-tuned `LaneCenteringStrength`, and stale `LiveDelay` caches back to clean defaults for all upgrading users (while preserving explicit manual Galaxy slider edits).
  * Verified **`242 / 242`** native comma four unit tests passing and **`94.5 / 100` (Grade A, `195 / 195` PASS, `0` polish items, `1.65 ms` CPU)** across 39 `AviatorTrack` scenarios (`+13.0` over BluePilot 7.1, `+17.5` over StarPilot 7.1 in 585-run showdown).
* **Cycle 12 / 12b *(Issues #19–#21 & Route 36)*:**
  * Added Ford EV `200 ms` `AbsActv_B_Actl` transient debounce (Issue #19 Mach-E bump-slip cruise drop), direction-specific post-turn grace + one-sided Trigger D swerve guard (Issue #20), city 4-lane Auto Lane Change signed outward width + road-edge fallback + 1-tick flicker smoothing (Issue #21a), `CRUISE_SHARP_CURV_START = 0.0110` + positive-only corner-exit throttle calm (Issue #21b / Route 36), and `-1.25 m/s²` walking-pace `EnhancedStop` crawl floor + `1.5 m/s³` slew (Issue #21c).
* **Cycles 8–11 *(Routes 32 & 35, Issues #16–#18, StarPilot 7.1 Sync)*:**
  * Synced with StarPilot `7.1.0` (`8809f9fdff`, `AGNOS 20.8.3`), added `C¹` 2nd-order S-curve FOPDT turn-in filtering & CD6 `100 Hz` soft-knee step-edge rounder (`-28–44%` wheel jerk), Mach-E full-speed `PlantSysId` (`10–32 m/s`, `0.10 s` delay), Lightning crisp alpha-long set-speed convergence + distant-lead lazy-E2E recovery, AOL-ready Auto Lane Change defaults, and `1.5 s` post-LC settle tail.
* **Cycles 1–7 *(Foundation)*:**
  * Unified **Stratosphere Controller** for all 15 angle-steering Ford & Lincoln models (`100 Hz` CD6 Aviator/Explorer, `20 Hz` CAN-FD Mach-E / F-150 / Lightning / BOF / SUV / C2-CD4), universal cross-Ford silent-attenuation recovery, manual-turn release hold, platform-aligned live Auto-Tune, `PlantSysId v2` anonymized calibration telemetry in **Give Feedback**, firmware-verified Nexteer T3T6 & 2020–21 GM T1XX EPS protections, exit-ramp gore anchoring, narrow-lane & LHD/RHD unmarked-road Lane Centering, E2E full-stop braking preview, smooth 10R60/10R80 gas launches & shift-lift (`0` RPM hangs), yaw-drift auto-zeroing, and natural road-camera brightness.

See [README.md](README.md) for what AviatorPilot is and why it was built, [docs/VEHICLE_COMPATIBILITY.md](docs/VEHICLE_COMPATIBILITY.md) for exact vehicle coverage, [CREDITS.md](CREDITS.md) for upstream attribution, and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for full licenses and notices.

# Upstream openpilot release history

The entries below are retained upstream openpilot release notes for historical reference.

Version 0.11.3 (2026-XX-XX)
========================
* Autospeed
  * On supported cars, openpilot will intelligently decide what speed to drive based on the scene, including:
    * stopping at red lights, and going at green lights
    * slowing down for curves
    * adjusting speed based on surrounding traffic
  * This behavior was previously available with openpilot's "Experimental mode", but is now out of beta and always enabled
  * With openpilot deciding which speed to drive, the car's cruise speed is treated as a maximum speed openpilot will not exceed

Version 0.11.2 (2026-10-14)
=======================
* New driving model
  * Big model with 880M parameters
* Support for big models running on an external GPU
* Live stream cameras from comma connect
* Generate dashcam clips from comma connect
* Remote comma body control from comma connect
* New alert sounds
* CUPRA Born 2021-2023 support thanks to DaHansi!
* Volkswagen ID.4 2021-2025 support thanks to DaHansi!

Version 0.11.1 (2026-05-18)
========================
* New driver monitoring model
* Improved image processing pipeline for driver camera
* Improved thermal policy for comma four
* Acura MDX 2022-24 support thanks to mvl-boston!
* Rivian R1S and R1T 2025 support thanks to lukasloetkolben!

Version 0.11.0 (2026-03-17)
========================
* New driving model #36798
  * Fully trained using a learned simulator
  * Improved longitudinal performance in Experimental mode
* Reduce comma four standby power usage by 77% to 52 mW
* Kia K7 2017 support thanks to royjr!
* Lexus LS 2018 support thanks to Hacheoy!

Version 0.10.3 (2025-12-17)
========================
* New driving model #36249
  * New temporal policy architecture
  * New on-policy training physics noise model
* New driver monitoring model #36409
  * Trained on a new dataset, including comma four data
* Improved inter-process communication memory efficiency

Version 0.10.2 (2025-11-19)
========================
* comma four support

Version 0.10.1 (2025-09-08)
========================
* New driving model #36276
  * World Model: removed global localization inputs
  * World Model: 2x the number of parameters
  * World Model: trained on 4x the number of segments
  * VAE Compression Model: new architecture and training objective
  * Driving Vision Model: trained on 4x the number of segments
* New Driver Monitoring model #36198
* Acura TLX 2021 support thanks to MVL!
* Honda City 2023 support thanks to vanillagorillaa and drFritz!
* Honda N-Box 2018 support thanks to miettal!
* Honda Odyssey 2021-25 support thanks to csouers and MVL!
* Honda Passport 2026 support thanks to vanillagorillaa and MVL!

Version 0.10.0 (2025-08-05)
========================
* New driving model
  * New training architecture
     * Described in our CVPR paper: "Learning to Drive from a World Model"
     * Longitudinal MPC replaced by E2E planning from World Model in Experimental Mode
     * Action from lateral MPC as training objective replaced by E2E planning from World Model
  * Low-speed lead car ground-truth fixes
* Enable live-learned steering actuation delay
* Opt-in audio recording for dashcam video
* Acura MDX 2025 support thanks to vanillagorillaa and MVL!
* Honda Accord 2023-25 support thanks to vanillagorillaa and MVL!
* Honda CR-V 2023-25 support thanks to vanillagorillaa and MVL!
* Honda Pilot 2023-25 support thanks to vanillagorillaa and MVL!

Version 0.9.9 (2025-05-23)
========================
* New driving model
  * New training architecture using parts from MLSIM
* Steering actuation delay is now learned online
* Ford Escape 2023-24 support thanks to incognitojam!
* Ford Kuga 2024 support thanks to incognitojam!
* Hyundai Nexo 2021 support thanks to sunnyhaibin!
* Tesla Model 3 and Y support thanks to lukasloetkolben!
* Lexus RC 2023 support thanks to nelsonjchen!

Version 0.9.8 (2025-02-28)
========================
* New driving model
  * Model now gates applying positive acceleration in Chill mode
* New driver monitoring model
  * Reduced false positives related to passengers
* Image processing pipeline moved to the ISP
  * More GPU time for bigger driving models
  * Power draw reduced 0.5W, which means your device runs cooler
* Added toggle to enable driver monitoring even when openpilot is not engaged
* Localizer rewritten to remove GPS dependency at runtime
* Firehose Mode for maximizing your training data uploads
* Enable openpilot longitudinal control for Ford Q3 vehicles
* New Toyota TSS2 longitudinal tune
* Rivian R1S and R1T support thanks to lukasloetkolben!
* Ford F-150, F-150 Hybrid, Mach-E, and Ranger support

Version 0.9.7 (2024-06-13)
========================
* New driving model
  * Inputs the past curvature for smoother and more accurate lateral control
  * Simplified neural network architecture in the model's last layers
  * Minor fixes to desire augmentation and weight decay
* New driver monitoring model
  * Improved end-to-end bit for phone detection
* Adjust driving personality with the follow distance button
* Support for hybrid variants of supported Ford models
* Fingerprinting without the OBD-II port on all cars
* Improved fuzzy fingerprinting for Ford and Volkswagen

Version 0.9.6 (2024-02-27)
========================
* New driving model
  * Vision model trained on more data
  * Improved driving performance
  * Directly outputs curvature for lateral control
* New driver monitoring model
  * Trained on larger dataset
* Model path UI
  * Shows where driving model wants to be
  * Shows what model is seeing more clearly, but more jittery
* AGNOS 9
* comma body streaming and controls over WebRTC
* Improved fuzzy fingerprinting for many makes and models
* Alpha longitudinal support for new Toyota models
* Chevrolet Equinox 2019-22 support thanks to JasonJShuler and nworb-cire!
* Dodge Durango 2020-21 support
* Hyundai Staria 2023 support thanks to sunnyhaibin!
* Kia Niro Plug-in Hybrid 2022 support thanks to sunnyhaibin!
* Lexus LC 2024 support thanks to nelsonjchen!
* Toyota RAV4 2023-24 support
* Toyota RAV4 Hybrid 2023-24 support

Version 0.9.5 (2023-11-17)
========================
* New driving model
  * Improved navigate on openpilot performance using navigation instructions as an additional model input
  * Do lateral planning inside the model
  * New vision transformer architecture
* Cadillac Escalade ESV 2019 support thanks to twilsonco!
* Hyundai Azera 2022 support thanks to sunnyhaibin!
* Hyundai Azera Hybrid 2020 support thanks to chanhojung and haram-KONA!
* Hyundai Custin 2023 support thanks to sunnyhaibin and Saber422!
* Hyundai Ioniq 6 2023 support thanks to sunnyhaibin and alamo3!
* Hyundai Kona Electric 2023 (Korean version) support thanks to sunnyhaibin and haram-KONA!
* Kia K8 Hybrid (with HDA II) 2023 support thanks to sunnyhaibin!
* Kia Optima Hybrid 2019 support
* Kia Sorento Hybrid 2023 support thanks to sunnyhaibin!
* Lexus GS F 2016 support thanks to snyperifle!
* Lexus IS 2023 support thanks to L3R5!

Version 0.9.4 (2023-07-27)
========================
* comma 3X support
* Navigate on openpilot in Experimental mode
  * When navigation has a destination, openpilot will input the map information into the model, which provides useful context to help the model understand the scene
  * When navigating on openpilot, openpilot will keep left or right appropriately at forks and exits
  * When navigating on openpilot, lane change behavior is unchanged and still activated by the driver
  * When navigate on openpilot is active, the path on the map is green
* UI updates
  * Navigation settings moved to home screen and map
  * Border color always shows engagement status. Blue means disengaged, green means engaged, and grey means engaged with human overriding
  * Alerts are shown inside the border. Black means info, orange means warning, and red means critical alert
* Bookmarked segments are preserved on the device's storage
* Ford Focus 2018 support
* Kia Carnival 2023 support thanks to sunnyhaibin!

Version 0.9.3 (2023-06-29)
========================
* New driving model
  * Improved height estimation and added height tracking in liveCalibration
  * Model inputs refactor
* New driving personality setting
  * Three settings: aggressive, standard, and relaxed
  * Standard is recommended and the default
  * In aggressive mode, lead follow distance is shorter and acceleration response is quicker
  * In relaxed mode, lead follow distance is longer
* Improved fuzzy fingerprinting for Hyundai, Kia, and Genesis
* Improved thermal management logic

Version 0.9.2 (2023-05-22)
========================
* New driving model
  * Reduced turn diving
  * Trained on a new dataset
* UI updates
  * New experimental mode visualization
  * Draw MPC path instead of model-predicted path
* AGNOS 7
  * Faster boot time
  * Fixes rare no sounds bug
  * Fixes bootsplash bug at extreme temperatures
* Buick LaCrosse 2017-19 support thanks to koch-cf!
* Chevrolet Trailblazer 2021-22 support thanks to TurboCE!
* Ford Bronco Sport 2021-22 support
* Ford Escape 2020-22 support
* Ford Explorer 2020-22 support
* Ford Kuga 2020-22 support
* Ford Maverick 2022-23 support
* Genesis GV80 2023 support thanks to JWingate80!
* Honda HR-V 2023 support thanks to AlexandreSato and galegozi!
* Kia Niro EV 2023 support thanks to JosselinLecocq!
* Lexus ES 2017-18 support
* Lincoln Aviator 2021 support
* Škoda Fabia 2022-23 support thanks to jyoung8607!


Version 0.9.1 (2023-02-28)
========================
* New driving model
  * 30% improved height estimation resulting in better driving performance for tall cars
* Driver monitoring: removed timer resetting on user interaction if distracted
* UI updates
  * Adjust alert volume using ambient noise level
  * Driver monitoring icon shows driver's head pose
  * German translation thanks to Vrabetz and CzokNorris!
* Cadillac Escalade 2017 support thanks to rickygilleland!
* Chevrolet Bolt EV 2022-23 support thanks to JasonJShuler!
* Genesis GV60 2023 support thanks to sunnyhaibin!
* Hyundai Tucson 2022-23 support
* Kia K5 Hybrid 2020 support thanks to sunnyhaibin!
* Kia Niro Hybrid 2023 support thanks to sunnyhaibin!
* Kia Sorento 2022-23 support thanks to sunnyhaibin!
* Kia Sorento Plug-in Hybrid 2022 support thanks to sunnyhaibin!
* Toyota C-HR 2021 support thanks to eFiniLan!
* Toyota C-HR Hybrid 2022 support thanks to Korben00!
* Volkswagen Crafter and MAN TGE 2017-23 support thanks to jyoung8607!

Version 0.9.0 (2022-11-21)
========================
* New driving model
  * Internal feature space information content increased tenfold during training to ~700 bits, which makes the model dramatically more accurate
  * Less reliance on previous frames makes model more reactive and snappy
  * Trained in new reprojective simulator
  * Trained in 36 hours from scratch, compared to one week for previous releases
  * Training now simulates both lateral and longitudinal behavior, which allows openpilot to slow down for turns, stop at traffic lights, and more in experimental mode
* Experimental driving mode
  * End-to-end longitudinal control
  * Stops for traffic lights and stop signs
  * Slows down for turns
  * openpilot defaults to chill mode, enable experimental mode in settings
* Driver monitoring updates
  * New bigger model with added end-to-end distracted trigger
  * Reduced false positives during driver calibration
* Self-tuning torque controller: learns parameters live for each car
* Torque controller used on all Toyota, Lexus, Hyundai, Kia, and Genesis models
* UI updates
  * Matched speeds shown on car's dash
  * Multi-language in navigation
  * Improved update experience
  * Border turns grey while overriding steering
  * Bookmark events while driving; view them in comma connect
  * New onroad visualization for experimental mode
* tools: new and improved cabana thanks to deanlee!
* Experimental longitudinal support for Volkswagen, CAN-FD Hyundai, and new GM models
* Genesis GV70 2022-23 support thanks to zunichky and sunnyhaibin!
* Hyundai Santa Cruz 2021-22 support thanks to sunnyhaibin!
* Kia Sportage 2023 support thanks to sunnyhaibin!
* Kia Sportage Hybrid 2023 support thanks to sunnyhaibin!
* Kia Stinger 2022 support thanks to sunnyhaibin!

Version 0.8.16 (2022-08-26)
========================
* New driving model
  * Reduced turn cutting
* Auto-detect right hand drive setting with driver monitoring model
* Improved fan controller for comma three
* New translations
  * Japanese thanks to cydia2020!
  * Brazilian Portuguese thanks to AlexandreSato!
* Chevrolet Bolt EUV 2022-23 support thanks to JasonJShuler!
* Chevrolet Silverado 1500 2020-21 support thanks to JasonJShuler!
* GMC Sierra 1500 2020-21 support thanks to JasonJShuler!
* Hyundai Ioniq 5 2022 support thanks to sunnyhaibin!
* Hyundai Kona Electric 2022 support thanks to sunnyhaibin!
* Hyundai Tucson Hybrid 2022 support thanks to sunnyhaibin!
* Subaru Legacy 2020-22 support thanks to martinl!
* Subaru Outback 2020-22 support

Version 0.8.15 (2022-07-20)
========================
* New driving model
  * Path planning uses end-to-end output instead of lane lines at all times
  * Reduced ping pong
  * Improved lane centering
* New lateral controller based on physical wheel torque model
  * Much smoother control that's consistent across the speed range
  * Effective feedforward that uses road roll
  * Simplified tuning, all car-specific parameters can be derived from data
  * Used on select Toyota and Hyundai models at first
  * Significantly improved control on TSS-P Prius
* New driver monitoring model
  * Bigger model, covering full interior view from driver camera
  * Works with a wider variety of mounting angles
  * 3x more unique comma three training data than previous
* Navigation improvements
  * Speed limits shown while navigating
  * Faster position fix by using raw GPS measurements
* UI updates
  * Multilanguage support for settings and home screen
  * New font
  * Refreshed max speed design
  * More consistent camera view perspective across cars
* Reduced power usage: device runs cooler and fan spins less
* AGNOS 5
  * Support VSCode remote SSH target
  * Support for delta updates to reduce data usage on future OS updates
* Chrysler ECU firmware fingerprinting thanks to realfast!
* Honda Civic 2022 support
* Hyundai Tucson 2021 support thanks to bluesforte!
* Kia EV6 2022 support
* Lexus NX Hybrid 2020 support thanks to AlexandreSato!
* Ram 1500 2019-21 support thanks to realfast!

Version 0.8.14 (2022-06-01)
========================
 * New driving model
   * Bigger model, using both of comma three's road-facing cameras
   * Better at cut-in detection and tight turns
 * New driver monitoring model
   * Tweaked network structure to improve output resolution for DSP
   * Fixed bug in quantization aware training to reduce quantizing errors
   * Resulted in 7x less MSE and no more random biases at runtime
 * Added toggle to disable disengaging on the accelerator pedal
 * comma body support
 * Audi RS3 support thanks to jyoung8607!
 * Hyundai Ioniq Plug-in Hybrid 2019 support thanks to sunnyhaibin!
 * Hyundai Tucson Diesel 2019 support thanks to sunnyhaibin!
 * Toyota Alphard Hybrid 2021 support
 * Toyota Avalon Hybrid 2022 support
 * Toyota RAV4 2022 support
 * Toyota RAV4 Hybrid 2022 support

Version 0.8.13 (2022-02-18)
========================
 * Improved driver monitoring
   * Re-tuned driver pose learner for relaxed driving positions
   * Added reliance on driving model to be more scene adaptive
   * Matched strictness between comma two and comma three
 * Improved performance in turns by compensating for the road bank angle
 * Improved camera focus on the comma two
 * AGNOS 4
   * ADB support
   * improved cell auto configuration
 * NEOS 19
   * package updates
   * stability improvements
 * Subaru ECU firmware fingerprinting thanks to martinl!
 * Hyundai Santa Fe Plug-in Hybrid 2022 support thanks to sunnyhaibin!
 * Mazda CX-5 2022 support thanks to Jafaral!
 * Subaru Impreza 2020 support thanks to martinl!
 * Toyota Avalon 2022 support thanks to sshane!
 * Toyota Prius v 2017 support thanks to CT921!
 * Volkswagen Caravelle 2020 support thanks to jyoung8607!

Version 0.8.12 (2021-12-15)
========================
 * New driving model
   * Improved behavior around exits
   * Better pose accuracy at high speeds, allowing max speed of 90mph
   * Fully incorporated comma three data into all parts of training stack
 * Improved follow distance
 * Better longitudinal policy, especially in low speed traffic
 * New alert sounds
 * AGNOS 3
   * Display burn in mitigation
   * Improved audio amplifier configuration
   * System reliability improvements
   * Update Python to 3.8.10
 * Raw logs upload moved to connect.comma.ai
 * Fixed HUD alerts on newer Honda Bosch thanks to csouers!
 * Audi Q3 2020-21 support thanks to jyoung8607!
 * Lexus RC 2020 support thanks to ErichMoraga!

Version 0.8.11 (2021-11-29)
========================
 * Support for CAN FD on the red panda
 * Support for an external panda on the comma three
 * Navigation: Show more detailed instructions when approaching maneuver
 * Fixed occasional steering faults on GM cars thanks to jyoung8607!
 * Nissan ECU firmware fingerprinting thanks to robin-reckmann, martinl, and razem-io!
 * Cadillac Escalade ESV 2016 support thanks to Gibby!
 * Genesis G70 2020 support thanks to tecandrew!
 * Hyundai Santa Fe Hybrid 2022 support thanks to sunnyhaibin!
 * Mazda CX-9 2021 support thanks to Jacar!
 * Volkswagen Polo 2020 support thanks to jyoung8607!
 * Volkswagen T-Roc 2021 support thanks to jyoung8607!

Version 0.8.10 (2021-11-01)
========================
 * New driving model
   * Trained on one million minutes!!!
   * Fixed lead training making lead predictions significantly more accurate
   * Fixed several localizer dataset bugs and loss function bugs, overall improved accuracy
 * New driver monitoring model
   * Trained on latest data from both comma two and comma three
   * Increased model field of view by 40% on comma three
   * Improved model stability on masked users
   * Improved pose prediction with reworked ground-truth stack
 * Lateral and longitudinal planning MPCs now in ACADOS
 * Combined longitudinal MPCs
   * All longitudinal planning now happens in a single MPC system
   * Fixed instability in MPC problem to prevent sporadic CPU usage
 * AGNOS 2: minor stability improvements and builder repo open sourced
 * tools: new and improved replay thanks to deanlee!
 * Moved community-supported cars outside of the Community Features toggle
 * Improved FW fingerprinting reliability for Hyundai/Kia/Genesis
 * Added prerequisites for longitudinal control on Hyundai/Kia/Genesis and Honda Bosch
 * Audi S3 2015 support thanks to jyoung8607!
 * Honda Freed 2020 support thanks to belm0!
 * Hyundai Ioniq Hybrid 2020-2022 support thanks to sunnyhaibin!
 * Hyundai Santa Fe 2022 support thanks to sunnyhaibin!
 * Kia K5 2021 support thanks to sunnyhaibin!
 * Škoda Kamiq 2021 support thanks to jyoung8607!
 * Škoda Karoq 2019 support thanks to jyoung8607!
 * Volkswagen Arteon 2021 support thanks to jyoung8607!
 * Volkswagen California 2021 support thanks to jyoung8607!
 * Volkswagen Taos 2022 support thanks to jyoung8607!

Version 0.8.9 (2021-09-14)
========================
 * Improved fan control on comma three
 * AGNOS 1.5: improved stability
 * Honda e 2020 support

Version 0.8.8 (2021-08-27)
========================
 * New driving model with improved laneless performance
   * Trained on 5000+ hours of diverse driving data from 3000+ users in 40+ countries
   * Better anti-cheating methods during simulator training ensure the model hugs less when in laneless mode
   * All new desire ground-truthing stack makes the model better at lane changes
 * New driver monitoring model: improved performance on comma three
 * NEOS 18 for comma two: update packages
 * AGNOS 1.3 for comma three: fix display init at high temperatures
 * Improved auto-exposure on comma three
 * Improved longitudinal control on Honda Nidec cars
 * Hyundai Kona Hybrid 2020 support thanks to haram-KONA!
 * Hyundai Sonata Hybrid 2021 support thanks to Matt-Wash-Burn!
 * Kia Niro Hybrid 2021 support thanks to tetious!

Version 0.8.7 (2021-07-31)
========================
 * comma three support!
 * Navigation alpha for the comma three!
 * Volkswagen T-Cross 2021 support thanks to jyoung8607!

Version 0.8.6 (2021-07-21)
========================
 * Revamp lateral and longitudinal planners
   * Refactor planner output API to be more readable and verbose
   * Planners now output desired trajectories for speed, acceleration, curvature, and curvature rate
   * Use MPC for longitudinal planning when no lead car is present, makes accel and decel smoother
 * Remove "CHECK DRIVER FACE VISIBILITY" warning
 * Fixed cruise fault on some TSS2.5 Camrys and international Toyotas
 * Hyundai Elantra Hybrid 2021 support thanks to tecandrew!
 * Hyundai Ioniq PHEV 2020 support thanks to YawWashout!
 * Kia Niro Hybrid 2019 support thanks to jyoung8607!
 * Škoda Octavia RS 2016 support thanks to jyoung8607!
 * Toyota Alphard 2020 support thanks to belm0!
 * Volkswagen Golf SportWagen 2015 support thanks to jona96!
 * Volkswagen Touran 2017 support thanks to jyoung8607!

Version 0.8.5 (2021-06-11)
========================
 * NEOS update: improved reliability and stability with better voltage regulator configuration
 * Smart model-based Forward Collision Warning
 * CAN-based fingerprinting moved behind community features toggle
 * Improved longitudinal control on Toyotas with a comma pedal
 * Improved auto-brightness using road-facing camera
 * Added "Software" settings page with updater controls
 * Audi Q2 2018 support thanks to jyoung8607!
 * Hyundai Elantra 2021 support thanks to CruiseBrantley!
 * Lexus UX Hybrid 2019-2020 support thanks to brianhaugen2!
 * Toyota Avalon Hybrid 2019 support thanks to jbates9011!
 * SEAT Leon 2017 & 2020 support thanks to jyoung8607!
 * Škoda Octavia 2015 & 2019 support thanks to jyoung8607!

Version 0.8.4 (2021-05-17)
========================
 * Delay controls start until system is ready
 * Fuzzy car identification, enabled with Community Features toggle
 * Localizer optimized for increased precision and less CPU usage
 * Re-tuned lateral control to be more aggressive when model is confident
 * Toyota Mirai 2021 support
 * Lexus NX 300 2020 support thanks to goesreallyfast!
 * Volkswagen Atlas 2018-19 support thanks to jyoung8607!

Version 0.8.3 (2021-04-01)
========================
 * New model
   * Trained on new diverse dataset from 2000+ users from 30+ countries
   * Trained with improved segnet from the comma-pencil community project
   * 🥬 Dramatically improved end-to-end lateral performance 🥬
 * Toggle added to disable the use of lanelines
 * NEOS update: update packages and support for new UI
 * New offroad UI based on Qt
 * Default SSH key only used for setup
 * Kia Ceed 2019 support thanks to ZanZaD13!
 * Kia Seltos 2021 support thanks to speedking456!
 * Added support for many Volkswagen and Škoda models thanks to jyoung8607!

Version 0.8.2 (2021-02-26)
========================
 * Use model points directly in MPC (no more polyfits), making lateral planning more accurate
 * Use model heading prediction for smoother lateral control
 * Smarter actuator delay compensation
 * Improve qcamera resolution for improved video in explorer and connect
 * Adjust maximum engagement speed to better fit the model's training distribution
 * New driver monitoring model trained with 3x more diverse data
 * Improved face detection with masks
 * More predictable DM alerts when visibility is bad
 * Rewritten video streaming between openpilot processes
 * Improved longitudinal tuning on TSS2 Corolla and Rav4 thanks to briskspirit!
 * Audi A3 2015 and 2017 support thanks to keeleysam!
 * Nissan Altima 2020 support thanks to avolmensky!
 * Lexus ES Hybrid 2018 support thanks to TheInventorMan!
 * Toyota Camry Hybrid 2021 support thanks to alancyau!

Version 0.8.1 (2020-12-21)
========================
 * Original EON is deprecated, upgrade to comma two
 * Better model performance in heavy rain
 * Better lane positioning in turns
 * Fixed bug where model would cut turns on empty roads at night
 * Fixed issue where some Toyotas would not completely stop thanks to briskspirit!
 * Toyota Camry 2021 with TSS2.5 support
 * Hyundai Ioniq Electric 2020 support thanks to baldwalker!

Version 0.8.0 (2020-11-30)
========================
 * New driving model: fully 3D and improved cut-in detection
 * UI draws 2 road edges, 4 lanelines and paths in 3D
 * Major fixes to cut-in detection for openpilot longitudinal
 * Grey panda is no longer supported, upgrade to comma two or black panda
 * Lexus NX 2018 support thanks to matt12eagles!
 * Kia Niro EV 2020 support thanks to nickn17!
 * Toyota Prius 2021 support thanks to rav4kumar!
 * Improved lane positioning with uncertain lanelines, wide lanes and exits
 * Improved lateral control for Prius and Subaru

Version 0.7.10 (2020-10-29)
========================
 * Grey panda is deprecated, upgrade to comma two or black panda
 * NEOS update: update to Python 3.8.2 and lower CPU frequency
 * Improved thermals due to reduced CPU frequency
 * Update SNPE to 1.41.0
 * Reduced offroad power consumption
 * Various system stability improvements
 * Acura RDX 2020 support thanks to csouers!

Version 0.7.9 (2020-10-09)
========================
 * Improved car battery power management
 * Improved updater robustness
 * Improved realtime performance
 * Reduced UI and modeld lags
 * Increased torque on 2020 Hyundai Sonata and Palisade

Version 0.7.8 (2020-08-19)
========================
 * New driver monitoring model: improved face detection and better compatibility with sunglasses
 * Download NEOS operating system updates in the background
 * Improved updater reliability and responsiveness
 * Hyundai Kona 2020, Veloster 2019, and Genesis G70 2018 support thanks to xps-genesis!

Version 0.7.7 (2020-07-20)
========================
 * White panda is no longer supported, upgrade to comma two or black panda
 * Improved vehicle model estimation using high precision localizer
 * Improved thermal management on comma two
 * Improved autofocus for road-facing camera
 * Improved noise performance for driver-facing camera
 * Block lane change start using blindspot monitor on select Toyota, Hyundai, and Subaru
 * Fix GM ignition detection
 * Code cleanup and smaller release sizes
 * Hyundai Sonata 2020 promoted to officially supported car
 * Hyundai Ioniq Electric Limited 2019 and Ioniq SE 2020 support thanks to baldwalker!
 * Subaru Forester 2019 and Ascent 2019 support thanks to martinl!

Version 0.7.6.1 (2020-06-16)
========================
 * Hotfix: update kernel on some comma twos (orders #8570-#8680)

Version 0.7.6 (2020-06-05)
========================
 * White panda is deprecated, upgrade to comma two or black panda
 * 2017 Nissan X-Trail, 2018-19 Leaf and 2019 Rogue support thanks to avolmensky!
 * 2017 Mazda CX-5 support in dashcam mode thanks to Jafaral!
 * Huge CPU savings in modeld by using thneed!
 * Lots of code cleanup and refactors

Version 0.7.5 (2020-05-13)
========================
 * Right-Hand Drive support for both driving and driver monitoring!
 * New driving model: improved at sharp turns and lead speed estimation
 * New driver monitoring model: overall improvement on comma two
 * Driver camera preview in settings to improve mounting position
 * Added support for many Hyundai, Kia, Genesis models thanks to xx979xx!
 * Improved lateral tuning for 2020 Toyota Rav 4 (hybrid)

Version 0.7.4 (2020-03-20)
========================
 * New driving model: improved lane changes and lead car detection
 * Improved driver monitoring model: improve eye detection
 * Improved calibration stability
 * Improved lateral control on some 2019 and 2020 Toyota Prius
 * Improved lateral control on VW Golf: 20% more steering torque
 * Fixed bug where some 2017 and 2018 Toyota C-HR would use the wrong steering angle sensor
 * Support for Honda Insight thanks to theantihero!
 * Code cleanup in car abstraction layers and ui

Version 0.7.3 (2020-02-21)
========================
 * Support for 2020 Highlander thanks to che220!
 * Support for 2018 Lexus NX 300h thanks to kengggg!
 * Speed up ECU firmware query
 * Fix bug where manager would sometimes hang after shutting down the car

Version 0.7.2 (2020-02-07)
========================
 * ECU firmware version based fingerprinting for Honda & Toyota
 * New driving model: improved path prediction during turns and lane changes and better lead speed tracking
 * Improve driver monitoring under extreme lighting and add low accuracy alert
 * Support for 2019 Rav4 Hybrid thanks to illumiN8i!
 * Support for 2016, 2017 and 2020 Lexus RX thanks to illumiN8i!
 * Support for 2020 Chrysler Pacifica Hybrid thanks to adhintz!

Version 0.7.1 (2020-01-20)
========================
 * comma two support!
 * Lane Change Assist above 45 mph!
 * Replace zmq with custom messaging library, msgq!
 * Supercombo model: calibration and driving models are combined for better lead estimate
 * More robust updater thanks to jyoung8607! Requires NEOS update
 * Improve low speed ACC tuning

Version 0.7 (2019-12-13)
========================
 * Move to SCons build system!
 * Add Lane Departure Warning (LDW) for all supported vehicles!
 * NEOS update: increase wifi speed thanks to jyoung8607!
 * Adaptive driver monitoring based on scene
 * New driving model trained end-to-end: improve lane lines and lead detection
 * Smarter torque limit alerts for all cars
 * Improve GM longitudinal control: proper computations for 15Hz radar
 * Move GM port, Toyota with DSU removed, comma pedal in community features; toggle switch required
 * Remove upload over cellular toggle: only upload qlog and qcamera files if not on wifi
 * Refactor Panda code towards ISO26262 and SIL2 compliance
 * Forward stock FCW for Honda Nidec
 * Volkswagen port now standard: comma Harness intercepts stock camera

Version 0.6.6 (2019-11-05)
========================
 * Volkswagen support thanks to jyoung8607!
 * Toyota Corolla Hybrid with TSS 2.0 support thanks to u8511049!
 * Lexus ES with TSS 2.0 support thanks to energee!
 * Fix GM ignition detection and lock safety mode not required anymore
 * Log panda firmware and dongle ID thanks to martinl!
 * New driving model: improve path prediction and lead detection
 * New driver monitoring model, 4x smaller and running on DSP
 * Display an alert and don't start openpilot if panda has wrong firmware
 * Fix bug preventing EON from terminating processes after a drive
 * Remove support for Toyota giraffe without the 120Ohm resistor

Version 0.6.5 (2019-10-07)
========================
 * NEOS update: upgrade to Python3 and new installer!
 * comma Harness support!
 * New driving model: improve path prediction
 * New driver monitoring model: more accurate face and eye detection
 * Redesign offroad screen to display updates and alerts
 * Increase maximum allowed acceleration
 * Prevent car 12V battery drain by cutting off EON charge after 3 days of no drive
 * Lexus CT Hybrid support thanks to thomaspich!
 * Louder chime for critical alerts
 * Add toggle to switch to dashcam mode
 * Fix "invalid vehicle params" error on DSU-less Toyota

Version 0.6.4 (2019-09-08)
========================
 * Forward stock AEB for Honda Nidec
 * Improve lane centering on banked roads
 * Always-on forward collision warning
 * Always-on driver monitoring, except for right hand drive countries
 * Driver monitoring learns the user's normal driving position
 * Honda Fit support thanks to energee!
 * Lexus IS support

Version 0.6.3 (2019-08-12)
========================
 * Alert sounds from EON: requires NEOS update
 * Improve driver monitoring: eye tracking and improved awareness logic
 * Improve path prediction with new driving model
 * Improve lane positioning with wide lanes and exits
 * Improve lateral control on RAV4
 * Slow down for turns using model
 * Open sourced regression test to verify outputs against reference logs
 * Open sourced regression test to sanity check all car models

Version 0.6.2 (2019-07-29)
========================
 * New driving model!
 * Improve lane tracking with double lines
 * Strongly improve stationary vehicle detection
 * Strongly reduce cases of braking due to false leads
 * Better lead tracking around turns
 * Improve cut-in prediction by using neural network
 * Improve lateral control on Toyota Camry and C-HR thanks to zorrobyte!
 * Fix unintended openpilot disengagements on Jeep thanks to adhintz!
 * Fix delayed transition to offroad when car is turned off

Version 0.6.1 (2019-07-21)
========================
 * Remote SSH with comma prime and [ssh.comma.ai](https://ssh.comma.ai)
 * Panda code Misra-c2012 compliance, tested against cppcheck coverage
 * Lockout openpilot after 3 terminal alerts for driver distracted or unresponsive
 * Toyota Sienna support thanks to wocsor!

Version 0.6 (2019-07-01)
========================
 * New model, with double the pixels and ten times the temporal context!
 * Car should not take exits when in the right lane
 * openpilot uses only ~65% of the CPU (down from 75%)
 * Routes visible in connect/explorer after only 0.2% is uploaded (qlogs)
 * loggerd and sensord are open source, every line of openpilot is now open
 * Panda safety code is MISRA compliant and ships with a signed version on release2
 * New NEOS is 500MB smaller and has a reproducible usr/pipenv
 * Lexus ES Hybrid support thanks to wocsor!
 * Improve tuning for supported Toyota with TSS 2.0
 * Various other stability improvements

Version 0.5.13 (2019-05-31)
==========================
 * Reduce panda power consumption by 70%, down to 80mW, when car is off (not for GM)
 * Reduce EON power consumption by 40%, down to 1100mW, when car is off
 * Reduce CPU utilization by 20% and improve stability
 * Temporarily remove mapd functionalities to improve stability
 * Add openpilot record-only mode for unsupported cars
 * Synchronize controlsd to pandad to reduce latency
 * Remove panda support for Subaru giraffe

Version 0.5.12 (2019-05-16)
==========================
 * Improve lateral control for the Prius and Prius Prime
 * Compress logs before writing to disk
 * Remove old driving data when storage reaches 90% full
 * Fix small offset in following distance
 * Various small CPU optimizations
 * Improve offroad power consumption: require NEOS Update
 * Add default speed limits for Estonia thanks to martinl!
 * Subaru Crosstrek support thanks to martinl!
 * Toyota Avalon support thanks to njbrown09!
 * Toyota Rav4 with TSS 2.0 support thanks to wocsor!
 * Toyota Corolla with TSS 2.0 support thanks to wocsor!

Version 0.5.11 (2019-04-17)
========================
 * Add support for Subaru
 * Reduce panda power consumption by 60% when car is off
 * Fix controlsd lag every 6 minutes. This would sometimes cause disengagements
 * Fix bug in controls with new angle-offset learner in MPC
 * Reduce cpu consumption of ubloxd by rewriting it in C++
 * Improve driver monitoring model and face detection
 * Improve performance of visiond and ui
 * Honda Passport 2019 support
 * Lexus RX Hybrid 2019 support thanks to schomems!
 * Improve road selection heuristic in mapd
 * Add Lane Departure Warning to dashboard for Toyota thanks to arne182

Version 0.5.10 (2019-03-19)
========================
 * Self-tuning vehicle parameters: steering offset, tire stiffness and steering ratio
 * Improve longitudinal control at low speed when lead vehicle harshly decelerates
 * Fix panda bug going unexpectedly in DCP mode when EON is connected
 * Reduce white panda power consumption by 500mW when EON is disconnected by turning off WIFI
 * New Driver Monitoring Model
 * Support QR codes for login using comma connect
 * Refactor comma pedal FW and use CRC-8 checksum algorithm for safety. Reflashing pedal is required.
   Please see `#hw-pedal` on [discord](https://discord.comma.ai) for assistance updating comma pedal.
 * Additional speed limit rules for Germany thanks to arne182
 * Allow negative speed limit offsets

Version 0.5.9 (2019-02-10)
========================
 * Improve calibration using a dedicated neural network
 * Abstract planner in its own process to remove lags in controls process
 * Improve speed limits with country/region defaults by road type
 * Reduce mapd data usage with gzip thanks to eFiniLan
 * Zip log files in the background to reduce disk usage
 * Kia Optima support thanks to emmertex!
 * Buick Regal 2018 support thanks to HOYS!
 * Comma pedal support for Toyota thanks to wocsor! Note: tuning needed and not maintained by comma
 * Chrysler Pacifica and Jeep Grand Cherokee support thanks to adhintz!

Version 0.5.8 (2019-01-17)
========================
 * Open sourced visiond
 * Auto-slowdown for upcoming turns
 * Chrysler/Jeep/Fiat support thanks to adhintz!
 * Honda Civic 2019 support thanks to csouers!
 * Improve use of car display in Toyota thanks to arne182!
 * No data upload when connected to Android or iOS hotspots and "Enable Upload Over Cellular" setting is off
 * EON stops charging when 12V battery drops below 11.8V

Version 0.5.7 (2018-12-06)
========================
 * Speed limit from OpenStreetMap added to UI
 * Highlight speed limit when speed exceeds road speed limit plus a delta
 * Option to limit openpilot max speed to road speed limit plus a delta
 * Cadillac ATS support thanks to vntarasov!
 * GMC Acadia support thanks to CryptoKylan!
 * Decrease GPU power consumption
 * NEOSv8 autoupdate

Version 0.5.6 (2018-11-16)
========================
 * Refresh settings layout and add feature descriptions
 * In Honda, keep stock camera on for logging and extra stock features; new openpilot giraffe setting is 0111!
 * In Toyota, option to keep stock camera on for logging and extra stock features (e.g. AHB); 120Ohm resistor required on giraffe.
 * Improve camera calibration stability
 * More tuning to Honda positive accelerations
 * Reduce brake pump use on Hondas
 * Chevrolet Malibu support thanks to tylergets!
 * Holden Astra support thanks to AlexHill!

Version 0.5.5 (2018-10-20)
========================
 * Increase allowed Honda positive accelerations
 * Fix sporadic unexpected braking when passing semi-trucks in Toyota
 * Fix gear reading bug in Hyundai Elantra thanks to emmertex!

Version 0.5.4 (2018-09-25)
========================
 * New Driving Model
 * New Driver Monitoring Model
 * Improve longitudinal mpc in mid-low speed braking
 * Honda Accord hybrid support thanks to energee!
 * Ship mpc binaries and sensibly reduce build time
 * Calibration more stable
 * More Hyundai and Kia cars supported thanks to emmertex!
 * Various GM Volt improvements thanks to vntarasov!

Version 0.5.3 (2018-09-03)
========================
 * Hyundai Santa Fe support!
 * Honda Pilot 2019 support thanks to energee!
 * Toyota Highlander support thanks to daehahn!
 * Improve steering tuning for Honda Odyssey

Version 0.5.2 (2018-08-16)
========================
 * New calibration: more accurate, a lot faster, open source!
 * Enable orbd
 * Add little endian support to CAN packer
 * Fix fingerprint for Honda Accord 1.5T
 * Improve driver monitoring model

Version 0.5.1 (2018-08-01)
========================
 * Fix radar error on Civic sedan 2018
 * Improve thermal management logic
 * Alpha Toyota C-HR and Camry support!
 * Auto-switch Driver Monitoring to 3 min counter when inaccurate

Version 0.5 (2018-07-11)
========================
 * Driver Monitoring (beta) option in settings!
 * Make visiond, loggerd and UI use less resources
 * 60 FPS UI
 * Better car parameters for most cars
 * New sidebar with stats
 * Remove Waze and Spotify to free up system resources
 * Remove rear view mirror option
 * Calibration 3x faster

Version 0.4.7.2 (2018-06-25)
==========================
 * Fix loggerd lag issue
 * No longer prompt for updates
 * Mitigate right lane hugging for properly mounted EON (procedure on wiki)

Version 0.4.7.1 (2018-06-18)
==========================
 * Fix Acura ILX steer faults
 * Fix bug in mock car

Version 0.4.7 (2018-06-15)
==========================
 * New model!
 * GM Volt (and CT6 lateral) support!
 * Honda Bosch lateral support!
 * Improve actuator modeling to reduce lateral wobble
 * Minor refactor of car abstraction layer
 * Hack around orbd startup issue

Version 0.4.6 (2018-05-18)
==========================
 * NEOSv6 required! Will autoupdate
 * Stability improvements
 * Fix all memory leaks
 * Update C++ compiler to clang6
 * Improve front camera exposure

Version 0.4.5 (2018-04-27)
==========================
 * Release notes added to the update popup
 * Improve auto shut-off logic to disallow empty battery
 * Added onboarding instructions
 * Include orbd, the first piece of new calibration algorithm
 * Show remaining upload data instead of file numbers
 * Fix UI bugs
 * Fix memory leaks

Version 0.4.4 (2018-04-13)
==========================
 * EON are flipped! Flip your EON's mount!
 * Alpha Honda Ridgeline support thanks to energee!
 * Support optional front camera recording
 * Upload over cellular toggle now applies to all files, not just video
 * Increase acceleration when closing lead gap
 * User now prompted for future updates
 * NEO no longer supported :(

Version 0.4.3.2 (2018-03-29)
============================
 * Improve autofocus
 * Improve driving when only one lane line is detected
 * Added fingerprint for Toyota Corolla LE
 * Fixed Toyota Corolla steer error
 * Full-screen driving UI
 * Improved path drawing

Version 0.4.3.1 (2018-03-19)
============================
 * Improve autofocus
 * Add check for MPC solution error
 * Make first distracted warning visual only

Version 0.4.3 (2018-03-13)
==========================
 * Add HDR and autofocus
 * Update UI aesthetic
 * Grey panda works in Waze
 * Add alpha support for 2017 Honda Pilot
 * Slight increase in acceleration response from stop
 * Switch CAN sending to use CANPacker
 * Fix pulsing acceleration regression on Honda
 * Fix openpilot bugs when stock system is in use
 * Change starting logic for chffrplus to use battery voltage

Version 0.4.2 (2018-02-05)
==========================
 * Add alpha support for 2017 Lexus RX Hybrid
 * Add alpha support for 2018 ACURA RDX
 * Updated fingerprint to include Toyota Rav4 SE and Prius Prime
 * Bugfixes for Acura ILX and Honda Odyssey

Version 0.4.1 (2018-01-30)
==========================
 * Add alpha support for 2017 Toyota Corolla
 * Add alpha support for 2018 Honda Odyssey with Honda Sensing
 * Add alpha support for Grey Panda
 * Refactored car abstraction layer to make car ports easier
 * Increased steering torque limit on Honda CR-V by 30%

Version 0.4.0.2 (2018-01-18)
==========================
 * Add focus adjustment slider
 * Minor bugfixes

Version 0.4.0.1 (2017-12-21)
==========================
 * New UI to match chffrplus
 * Improved lateral control tuning to fix oscillations on Civic
 * Add alpha support for 2017 Toyota Rav4 Hybrid
 * Reduced CPU usage
 * Removed unnecessary utilization of fan at max speed
 * Minor bug fixes

Version 0.3.9 (2017-11-21)
==========================
 * Add alpha support for 2017 Toyota Prius
 * Improved longitudinal control using model predictive control
 * Enable Forward Collision Warning
 * Acura ILX now maintains openpilot engaged at standstill when brakes are applied

Version 0.3.8.2 (2017-10-30)
==========================
 * Add alpha support for 2017 Toyota RAV4
 * Smoother lateral control
 * Stay silent if stock system is connected through giraffe
 * Minor bug fixes

Version 0.3.7 (2017-09-30)
==========================
 * Improved lateral control using model predictive control
 * Improved lane centering
 * Improved GPS
 * Reduced tendency of path deviation near right side exits
 * Enable engagement while the accelerator pedal is pressed
 * Enable engagement while the brake pedal is pressed, when stationary and with lead vehicle within 5m
 * Disable engagement when park brake or brake hold are active
 * Fixed sporadic longitudinal pulsing in Civic
 * Cleanups to vehicle interface

Version 0.3.6.1 (2017-08-15)
============================
 * Mitigate low speed steering oscillations on some vehicles
 * Include board steering check for CR-V

Version 0.3.6 (2017-08-08)
==========================
 * Fix alpha CR-V support
 * Improved GPS
 * Fix display of target speed not always matching HUD
 * Increased acceleration after stop
 * Mitigated some vehicles driving too close to the right line

Version 0.3.5 (2017-07-30)
==========================
 * Fix bug where new devices would not begin calibration
 * Minor robustness improvements

Version 0.3.4 (2017-07-28)
==========================
 * Improved model trained on more data
 * Much improved controls tuning
 * Performance improvements
 * Bugfixes and improvements to calibration
 * Driving log can play back video
 * Acura only: system now stays engaged below 25mph as long as brakes are applied

Version 0.3.3  (2017-06-28)
===========================
 * Improved model trained on more data
 * Alpha CR-V support thanks to energee and johnnwvs!
 * Using the opendbc project for DBC files
 * Minor performance improvements
 * UI update thanks to pjlao307
 * Power off button
 * 6% more torque on the Civic

Version 0.3.2  (2017-05-22)
===========================
 * Minor stability bugfixes
 * Added metrics and rear view mirror disable to settings
 * Update model with more crowdsourced data

Version 0.3.1  (2017-05-17)
===========================
 * visiond stability bugfix
 * Add logging for angle and flashing

Version 0.3.0  (2017-05-12)
===========================
 * Add CarParams struct to improve the abstraction layer
 * Refactor visiond IPC to support multiple clients
 * Add raw GPS and beginning support for navigation
 * Improve model in visiond using crowdsourced data
 * Add improved system logging to diagnose instability
 * Rewrite baseui in React Native
 * Moved calibration to the cloud

Version 0.2.9  (2017-03-01)
===========================
 * Retain compatibility with NEOS v1

Version 0.2.8  (2017-02-27)
===========================
 * Fix bug where frames were being dropped in minute 71

Version 0.2.7  (2017-02-08)
===========================
 * Better performance and pictures at night
 * Fix ptr alignment issue in pandad
 * Fix brake error light, fix crash if too cold

Version 0.2.6  (2017-01-31)
===========================
 * Fix bug in visiond model execution

Version 0.2.5  (2017-01-30)
===========================
 * Fix race condition in manager

Version 0.2.4  (2017-01-27)
===========================
 * OnePlus 3T support
 * Enable installation as NEOS app
 * Various minor bugfixes

Version 0.2.3  (2017-01-11)
===========================
 * Reduce space usage by 80%
 * Add better logging
 * Add Travis CI

Version 0.2.2  (2017-01-10)
===========================
 * Board triggers started signal on CAN messages
 * Improved autoexposure
 * Handle out of space, improve upload status

Version 0.2.1  (2016-12-14)
===========================
 * Performance improvements, removal of more numpy
 * Fix pandad process priority
 * Make counter timer reset on use of steering wheel

Version 0.2  (2016-12-12)
=========================
 * Car/Radar abstraction layers have shipped, see openpilot/cereal/car.capnp
 * controlsd has been refactored
 * Shipped plant model and testing maneuvers
 * visiond exits more gracefully now
 * Hardware encoder in visiond should always init
 * ui now turns off the screen after 30 seconds
 * Switch to openpilot release branch for future releases
 * Added preliminary Docker container to run tests on PC

Version 0.1  (2016-11-29)
=========================
 * Initial release of openpilot
 * Adaptive cruise control is working
 * Lane keep assist is working
 * Support for Acura ILX 2016 with AcuraWatch Plus
 * Support for Honda Civic 2016 Touring Edition
