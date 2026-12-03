# Contributing to AviatorPilot

Start with the [project overview](../README.md), [vehicle compatibility guide](VEHICLE_COMPATIBILITY.md), [build guide](how-to/laptop-device-build.md), and [developer commands](../tools/STARPILOT_DEVELOPMENT.md).

## Scope and behavior

Keep each change focused on one feature or defect. Describe the behavior before and after the change, the affected vehicle platforms or interfaces, and how it was verified. Preserve daily-driver stability across **all** supported makes and models unless a change explicitly targets a verified platform subset.

Prefer small, platform-audited integration points around upstream openpilot, StarPilot, and BluePilot interfaces:

- Gate hardware-specific EPS protections and cadence upgrades strictly to forensically verified platforms (for example, `FORD_CD6_CARS`, `FORD_NEXTEER_T3T6_CD6_CARS`, `GM_NEXTEER_T1XX_CARS`) — never assume shared EPS firmware across unverified trims or generations.
- Keep feature settings, state, and side effects with their owning feature, with regression coverage for both enabled and non-target vehicles.
- Comments should explain an invariant, safety contract, firmware behavior, or non-obvious tuning decision.

## Safety and interfaces

- Never disable or weaken driver monitoring, excessive actuation checks, or Panda safety limits. See [Safety](SAFETY.md) and [Limitations](LIMITATIONS.md).
- Follow cereal's [custom-fork guidance](../openpilot/cereal/README.md#custom-forks). Preserve upstream message definitions and field meanings; put fork-specific messaging in the custom schema.
- Dependencies are tracked source folders. Use the [vendoring workflow](../tools/vendor/README.md), retain provenance and licenses in [CREDITS.md](../CREDITS.md) and [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md), and refresh `prebuilt.json` via `openpilot/common/prebuilt_manifest.py` whenever protected files change.

## Verification

Run checks appropriate to the change and include the results in the pull request:

- **Bug fixes:** Demonstrate the failure and the corrected behavior with a regression test.
- **Lateral or longitudinal control:** Verify engagement, driver override, reset, rate/saturation limits, and multi-platform behavior (including non-target models and non-Ford vehicles).
- **Vehicle or safety changes:** Identify the exact platform/firmware configuration and run the affected interface, car controller, and Panda safety test suites.
- **UI or Stratosphere changes:** Verify both desktop/phone layout and on-device rendering without regressions.
- **Performance changes:** Provide a reproducible before/after measurement.

Keep automated tests, offline log replays, bench checks, and road-test results clearly separated. State what remains unverified rather than generalizing a single-vehicle result across the fleet.

## Reporting driving feedback without a PR

Drivers do not need SSH, ADB, or a pull request to help improve AviatorPilot — open **Stratosphere → Give Feedback** from your phone (`http://<device-ip>:8082` or via StarPort) to send a privacy-scrubbed diagnostic report automatically. See [How to Give Feedback](contributing/feedback.md).

## Commit history

Use concise, descriptive commit titles and keep related code, tests, docs, and `prebuilt.json` updates together.

For upstream contributions intended directly for comma.ai's openpilot, follow the [upstream openpilot contribution guide](https://github.com/commaai/openpilot/blob/master/docs/CONTRIBUTING.md).
