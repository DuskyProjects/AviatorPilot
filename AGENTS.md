# AGENTS.md — AviatorPilot Engineering Law

Read this file first before touching code, math, tuning, or deployments in **AviatorPilot** (`stable` branch, fork of StarPilot).
Goal: zero repeated bugs, zero stacked fighting loops, verified math across **all supported vehicles**.

---

## 1. Mandatory Workflow

1. **Codebase MCP First (`codebase-memory-mcp`)**
   - Query the indexed symbol graph before editing (`AviatorPilot-starpilot`, `C-Users-Dusky-Documents-Projects-Comma-StarPilot`, `C-Users-Dusky-Documents-Projects-Comma-bluepilot`, `eps-ford-t3t6`).
   - Note: indexing the full `AviatorPilot` monorepo crashes on Windows (`exit=-1073741819`). Index `openpilot/starpilot` with `mode="fast"` as `AviatorPilot-starpilot`.
2. **Ponytail 7-Rung Minimization Discipline**
   - Delete dead, fighting, or redundant layers before adding parameters.
   - Never stack two smoothers, two lane-centering loops, or two competing gain ramps.
   - Every constant must have telemetry or analytical proof.
3. **Caveman Communication**
   - Ultra-terse, high-signal, zero filler. Lead with exact numbers, file links, and pass/fail verdicts.
4. **Heavy Compute on Local PC, Never Comma ARM**
   - Pull compact `.npz` extracts from `comma@10.0.0.154`, run system-ID / optimization / closed-loop replay locally in Python (`numpy`/`scipy`), and immediately delete temporary files from `/data/tmp/` on the comma.
   - Comma Python venv (for Linux + capnp unit tests only): `/usr/local/venv/bin/python` with `PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo`.

---

## 2. Verified Sign & Unit Law Table

Never guess a sign. Every sign below is verified against `fordcan_ext.py`, `starpilot_controller.py`, `lane_centering.py`, and 264k+ frames of real CAN telemetry.

| Signal / Variable | Positive (`+`) | Negative (`-`) | Units / Notes |
|---|---|---|---|
| `modelV2.laneLines[i].y` | **RIGHT** | **LEFT** | meters; `car_pos = 0.5*(lY + rY)` > 0 means car is **LEFT** of center, < 0 means **RIGHT** of center |
| `actuators.curvature` / `desiredCurvature` / `kappa_cmd` | **RIGHT** turn | **LEFT** turn | `rad/m` |
| Internal `path_angle` (in `starpilot_controller.py`) | **RIGHT** turn | **LEFT** turn | `rad`, range `[-0.5235, +0.5000]` |
| Wire `0x3D3` `LatCtlPath_An_Actl` (`c1`) & `LatCtlCurv_NoRate_Actl` (`c3`) | **LEFT** turn | **RIGHT** turn | **NEGATED** by `fordcan_ext.py` on CAN wire |
| `CS.out.steeringAngleDeg` | **LEFT (CCW)** | **RIGHT (CW)** | degrees |
| `CS.out.steeringTorque` | **LEFT (CCW)** | **RIGHT (CW)** | Nm |
| `opposing_tq` vs internal `delta_req = path_angle - path_angle_last` | **Opposing** when `delta_req * steeringTorque > 0` | Helping when `< 0` | Internal `+right` opposed by `+left` torque (`max(0, copysign(1, delta_req) * steeringTorque)`) |
| `CS.out.yawRate` | **LEFT (CCW)** | **RIGHT (CW)** | `rad/s` (note Aviator `0x091` standstill bias `-0.01003 rad/s`) |
| `modelV2.orientationRate.z` | **RIGHT** turn | **LEFT** turn | `rad/s` (matches `desiredCurvature` sign) |
| `liveCalibration.rpyCalib[0]` (`roll`) | Roll right | Roll left | `rad`; verify closed-loop sign in `openpilot/starpilot/lateral/mount_calibration.py` before touching |

---

## 3. Decoded Ford CD6 PSCM Physics (`FIH_LA_function`)

`eps-ford-t3t6/libFIHQM.a` only links a 26-byte stub for `FIH_LA_function` (Ford links the proprietary binary at factory).
Ground truth was decoded empirically from **Drive 18** (`n = 264,401` clean 100 Hz frames, **$R^2 = 0.97265$**, RMSE `0.123 mrad/m`):

$$\kappa_{\text{PSCM}}(s) = \frac{1}{M_{\text{eff}}(v, |c_1|)} \cdot \frac{e^{-L s}}{\tau s + 1} \cdot c_1(s)$$

1. **Pure-Pursuit Lookahead Half-Distance $M_{\text{eff}} = L_d / 2$:**
   - **$v < 18\text{ m/s}$ (<40 mph):** **100% linear** in `c1` (`0.002..0.150 rad`) with a **flat lookahead floor $M_{\text{eff}} \approx 20.0\text{–}20.5\text{ m}$ ($L_d \approx 41\text{ m}$)** — **ZERO curvature cliff**.
   - **$18\text{–}25\text{ m/s}$ (40–55 mph):** $M_{\text{eff}} \approx 22.5\text{–}25.0\text{ m}$.
   - **$v \ge 29\text{ m/s}$ ($\ge 65\text{ mph}$):** **$0.98 \cdot v$** straight (`|kappa| <= 0.00035`) blending smoothly to **$1.085 \cdot v$** curves (`|kappa| >= 0.00120`), with **linear constant lookahead time above `32 m/s`** (never clamp at `32 m/s`!).
2. **Rack Dynamics (`0x3D3 -> 0x07E` pinion):**
   - Clean 1st-order FOPDT: **$L = 160\text{ ms}$, $\tau = 180\text{ ms}$ ($L + \tau = 340\text{ ms}$)** across 25–72 mph. 2nd-order adds only $\Delta R^2 = 0.0004$.
3. **Tire Relaxation (`0x07E` pinion $\to$ unbiased `0x091` yaw):**
   - `+70 ms` (20–38 mph), `+100 ms` (38–56 mph), `+120–130 ms` (56–76 mph), gain `0.973–0.990`.
   - `DEFAULT_AVIATOR_PLANT_CONFIG` stores full chassis-yaw `(dead_time_s, tau_s)` and subtracts `pinion_sensor_offset_s = 0.12 s` when `pinion_feedback=True`.
4. **RCM `0x091` Standstill Yaw Bias:**
   - Aviator RCM `0x091` has `-0.01003 rad/s` (`-0.575 deg/s`) zero offset; PSCM auto-zeros internally (`b_pin = -0.006 mrad/m`). Always keep `FordPrefSteerAngleCurvature=1` (pinion feedback) on pinion-capable Fords.
5. **`0x3D3 c3` (`LatCtlCurv_NoRate_Actl`):**
   - **Zero physical effect** in angle-primary mode ($\Delta R^2 = 0.00003$, $b = -0.014\text{ s}$). Keep `enable_c3_clothoid_ff=False` by default.
6. **Nexteer EPS Hardware Protections (`eps-ford-t3t6`):**
   - `0x082 SteMdule_I_Est`: `0xFFF` (`NoDataExists`) decodes to `140.75 A` — ignore values `>= 135 A`!
   - `0x082 SteMdule_D_Stat == 1` (`Normal_Op_Limited_Assist` = `SF009A`/`SF019B` thermal/power derate), `0x082 SteMdule_U_Meas in [6.5, 11.2) V` (brownout), and `0x3CC LaActDeny_B_Actl` (`CF065A` denial): taper ROC (`0.75x`), freeze Smith trim, and dirty AutoTune on all 7 Nexteer T3T6/CD6 models.
   - `0x07E` checksum (`MM531A`): active fallback to yaw curvature + trim/autotune freeze after `>= 3` consecutive bad checksums while pinion curvature is active.
   - `0x091` standstill yaw auto-zero: zeros permanent `0.002..0.025 rad/s` RCM offset after `>= 1.5 s` continuous standstill across all 16 Fords.
   - `SteerReactnLimr` (`Rte.c:1974-1985`): 2D `(VehSpd kph x opposing HwTq Nm)` handwheel velocity wall before overrun ramp-down.

---

## 4. Multi-Vehicle & Hardware-Gated Boundaries

**AviatorPilot serves ALL supported vehicles, not one car.** Never leak CD6-only behavior onto other platforms.

| Platform Group | Models | Rate | Plant Config | Gain Model & Guards |
|---|---|---|---|---|
| **Ford CD6** | `LINCOLN_AVIATOR_MK2`, `FORD_EXPLORER_MK6` | 100 Hz | `DEFAULT_AVIATOR_PLANT_CONFIG` | Decoded `M_eff(v, |kappa|)` Lookahead Inverse + Nexteer `0x082`/`SteerReactnLimr` guards + `c3=0` default |
| **Ford CAN-FD BOF** | `F-150`, `F-150 Lightning`, `Expedition`, `Navigator`, `Ranger` | 20 Hz | `CANFD_BOF_PLANT_CONFIG` | Calibrated `v_ego * curvature_factor` 3-pt table + Nexteer T3T6 guards; **`c3=0` mandatory** (Panda `ford.h`) |
| **Ford CAN-FD SUV** | `Mustang Mach-E`, `Escape MK4.5` | 20 Hz | `CANFD_SUV_PLANT_CONFIG` | Calibrated `v_ego * curvature_factor` 3-pt table; **NO Nexteer T3T6 guards**; **`c3=0` mandatory** |
| **Ford Classic CAN C2/CD4** | `Escape MK4`, `Bronco Sport`, `Maverick`, `Focus`, `Edge`, `Mondeo` | 20 Hz | `CAN_C2_PLANT_CONFIG` | Calibrated `v_ego * curvature_factor` 3-pt table; **NO Nexteer T3T6 guards**; **`c3=0` mandatory** |
| **Ford LKA-Only** | `FORD_TRANSIT_MK5` | — | `None` | Excluded from `FORD_ANGLE_CARS` and `FORD_NEXTGEN_CARS` |
| **Ford Longitudinal** | ICE vs EV/Hybrid | — | — | ICE `ACCEL_MAX = 2.0 m/s²` takeoff avoids 10R60 1st-gear hang; keep EV/hybrid profiles separate |
| **GM / Toyota / Hyundai** | T1XX Silverado, Camry Hybrid, Hyundai sealed | — | — | Strict platform-key gating; never modify stock/sealed brand defaults globally |

### Critical Upstream Non-Bugs & Sealed Contracts (DO NOT BREAK)
- `starpilotLateralState.laneCentering.appliedCorrection` logging `~0.050 / v²` (`0.053 mrad/m` @ 30 m/s) is intentional 1-tick incremental reporting pinned by `test_lane_host.py:209` (`curvature - without_lane`); actual `des - mod` applies **100.0%** of `LC req`. **Do NOT alter `controlsd.py:745-750`.**
- `FORD_PINION_WHEELBASE` & `CarSpecs` in `opendbc/car/ford/values.py` are row-locked to Panda C `ford_pinion_geometry` (`bluepilot_lateral/safety/ford.h`): never change Ford wheelbases/steerRatios in Python without synchronized Panda firmware updates.
- `model_turn_assist_supported(CP)` is sealed to `HYUNDAI_IONIQ_6` (`test_turn_assist.py:160`); `ForceStopRuntime` already enables `distance_handoff=True` for standard openpilot-longitudinal vehicles (`test_force_stop_runtime.py:245`).
- Universal cross-brand upgrades active across non-Ford vehicles:
  - `LaneCenteringController` reversal-gated 0.20 Hz straightaway ping-pong damper (`>= 3/4` `±10 cm` reversals; `0.0` on curves & one-sided drift) + `UniversalLaneStrengthAutoTuner` (`openpilot/starpilot/lateral/lane_strength_autotune.py`, excluded on `FORD_ANGLE_CARS` to avoid double-ownership).
  - `LatControlAngle`: FOPDT delay-aligned saturation detection (`lat_delay`-aware, zero false turn-entry saturation alerts on Nissan/Toyota TSS3/Subaru/Volvo/etc.).
  - `LatControlTorque`: delay-scaled jerk lookahead (`clip(0.19, 0.55 * lat_delay, 0.35)`) — bit-for-bit `0.19 s` for `lat_delay <= 0.345 s`, timely turn-in FF for high-delay SUVs/trucks.

---

## 5. Mistakes Never To Repeat (Solved Bugs Ledger)

1. **`tau_pole > net_lead` in backward-Euler lead-lag** (`AviatorLeadConditioner`, `AviatorNextGenLateral`): inverted lead into lag. Always assert analytical ramp advance `out - target == net_lead * slope` at BOTH `dt=0.01` and `dt=0.05`.
2. **`opposing_tq` sign inversion** (`-delta_req * steeringTorque` instead of `+delta_req * steeringTorque`): throttled helping torque and ignored opposing torque. Test BOTH `+3.5` and `-3.5 Nm` for left and right turns.
3. **`MountCalibration` sign & biased CAN yaw gate**: never bypass clean-highway straightaway gating or invert roll sign.
4. **Smith Predictor ZOH 1-tick delay shift**: internal `y_delayed` MUST match a true ZOH FOPDT plant to `< 1e-12` at both `100 Hz` and `20 Hz`.
5. **`AviatorPingPongDamper` false-firing starvation**: `peak_thresh=0.00008 / max_road_kappa=0.00045 / n_rev>=2` false-fired on 62% of highway straights and 45% of gentle curves, starving centering to `0.85x`. Keep thresholds `>= 0.00018 / <= 0.00030 / n_rev>=3,4` and keep regression test 4c.
6. **Unfiltered `AviatorAngleAutoTuner` rack-LPF bias & `cmd_d` oscillation mismatch**: comparing unfiltered `cmd_d` against rack-LPF `measured` biased `gain_ratio` down 8–15% (17 writes/drive, `FordLowSpeedFactor_ang=1.09`), and passing `cmd_d` to `_observe_straight_oscillation` false-fired 4 `oscillation` cuts on a `1.00x` car. Always:
   - Pass transport dead-time `L` (`max(0.12, lagd - 0.27)` pinion; `max(0.15, lagd - 0.15)` yaw).
   - Filter `cmd_d -> cmd_f` via `RACK_LPF_TAU_S = 0.18 s`.
   - Pass `cmd_f` to **both** `_observe_gain_bucket` and `_observe_straight_oscillation`.
7. **High-speed `_interp_1d` endpoint clamping (`v > 32 m/s`)**: clamping `lookahead_m` at 32 m/s starved curvature above 72 mph. Always scale linearly (`0.98*v` / `1.085*v`) above `32 m/s`.

---

## 6. StarPilot Capnp Schema, Prebuilt Receipt & Deploy Gate

- **Exact Capnp Names (no guessing):** `vehicleParameters` (`vp.angleOffsetDeg`, not `liveParameters`), `extrinsicsCalibration`, `starpilotLateralState.laneCentering`, `leadOne.present` (not `status`), DBC `LatCtlRng_L_Max` (not `LatCtlRangeMax`).
- **Prebuilt Manifest (`prebuilt.json`) on Windows:**
  - Compute the Linux receipt via `openpilot.common.prebuilt_manifest.revision_digest(git, 'HEAD')` (or write from Linux) with **LF** line endings.
  - Amend the commit so `HEAD` matches `prebuilt.json`, and verify `valid_receipt(git, 'HEAD') == True` on Linux before pushing.
- **Live Device Deploy Gate (`comma@10.0.0.154`):**
  1. Check `cat /data/params/d/IsOffroad` == `1` **FIRST**. **NEVER** restart `comma.service` if `IsOffroad != 1`.
  2. Run full Linux unit tests (`test_aviator_nextgen`, `test_aviator_control`, `test_aviator_defaults_and_eps`, `test_aviator_review`, `test_aviator_autotune`, `test_bluepilot_upstream_ports`, `test_ford_ci_registration`).
  3. `git pull --ff-only origin stable`, verify `git status --porcelain` is empty (`DIRTY=0`) and `LINUX_PREBUILT_RECEIPT_VALID == True`.
  4. Verify `/data/tmp` has zero leftover scratch files.
  5. Restart `comma.service` only while `IsOffroad == 1`; confirm `ACTIVE=active` and `POST_IS_OFFROAD=1`.
