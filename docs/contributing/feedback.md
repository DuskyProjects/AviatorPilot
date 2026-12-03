# How to Give Feedback

Driver feedback is the fastest way to improve steering, braking, and vehicle tuning in **AviatorPilot**.

## One-Tap Feedback via Stratosphere (Recommended — No SSH Required)

1. Connect your phone to your comma device (`http://<device-ip>:8082` or via StarPort).
2. Open **Stratosphere → Give Feedback**.
3. Pick a category, severity, and short description of what happened vs. what you expected.
4. Submit — Stratosphere automatically attaches a **privacy-scrubbed** diagnostic bundle:
   - Vehicle fingerprint, specs, active tuning sliders, and learned mount & radar calibration
   - Sanitized ECU firmware table (no VIN)
   - Latest drive steering/curve/lane/fault telemetry summary (auto-analyzed on-device)
   - Recent auto-tune history, crash logs, and control log tail
   - Works even without Wi-Fi via the offline outbox or phone cellular relay.

> Privacy: VIN, device serial, dongle ID, GPS coordinates, Wi-Fi credentials, IP addresses, and auth tokens are stripped on-device before anything leaves your comma.

## Manual GitHub Issues

You can also open an issue directly on [DuskyProjects/AviatorPilot](https://github.com/DuskyProjects/AviatorPilot/issues/new/choose) using the **Vehicle Driving Feedback & Diagnostics** or **Bug report** template (you can download and attach the sanitized `.json.gz` diagnostics bundle from Stratosphere).

Before reporting driving behavior issues, please check:

- **AviatorPilot is up to date** on `stable` (`dusknoir.net/install`)
- **Windshield and camera lenses are clean**
- **Device is firmly mounted** (AviatorPilot's Auto Mount Calibration learns small lateral offsets automatically once driven straight)

Please do **not** send AviatorPilot bug reports to upstream comma.ai, StarPilot, or BluePilot support channels.
