# Safety

AviatorPilot (built on openpilot, StarPilot, and BluePilot) is an Adaptive Cruise Control (ACC) and Automated Lane Centering (ALC) Level 2 driver assistance system. Like other ACC and ALC systems, it is a failsafe passive system that requires the driver to stay alert and pay attention at all times.

AviatorPilot is **not** an autonomous driving system, a collision avoidance system or a substitute for safe and attentive driving. The driver is always responsible for the safe operation of the vehicle and must be ready to take control at any time. You can override AviatorPilot at any time by braking, accelerating, or steering. The system may disengage without warning. Read [Limitations](https://github.com/DuskyProjects/AviatorPilot/blob/stable/docs/LIMITATIONS.md) carefully before driving.

To assist the driver in maintaining alertness, AviatorPilot preserves upstream openpilot's camera-based Driver Monitoring (DM), which alerts when driver distraction or inattention is detected.

**Driver alertness is necessary, but not sufficient, for safe use**, and AviatorPilot is provided with no warranty of fitness for any purpose.

## Core Safety Architecture

AviatorPilot inherits openpilot's Level 2 safety design and enforces two fundamental requirements:

1. **Immediate driver override:** The driver can always retake manual control immediately by pressing the brake pedal, turning the steering wheel, or pressing cancel.
2. **Bounded actuation:** While engaged, Panda's independent hardware safety firmware constrains steering and longitudinal commands within strict physical limits (observing ISO 11270 and ISO 15622 bounds).

## AviatorPilot Fork Safety Commitments

AviatorPilot strictly follows comma.ai's fork safety standards:

- **Driver monitoring is never disabled or weakened** (`openpilot/selfdrive/monitoring`).
- **Excessive actuation checks are never disabled or weakened** (`openpilot/selfdrive/selfdrived/helpers.py`).
- **Factory interfaces only:** AviatorPilot drives exclusively through factory-supported LCA/LKAS and ACC CAN interfaces, never flashes custom EPS firmware, and never uses ParkAid or Emergency Steering Assist.
- **Strict platform gating & Panda safety tests:** All Ford 100 Hz CD6 bounds, `0x07E` pinion checksum verification, `c3` clothoid clamps, and verified Nexteer EPS guards are strictly gated to verified platforms and covered by the full safety test suite (`opendbc_repo/opendbc/safety/tests` and `opendbc_repo/opendbc/bluepilot_lateral/safety/tests`).

For safety debugging workflows, see [Debugging Panda Safety](https://github.com/DuskyProjects/AviatorPilot/blob/stable/docs/DEBUGGING_SAFETY.md). For security or safety defect reporting, see [SECURITY.md](https://github.com/DuskyProjects/AviatorPilot/blob/stable/SECURITY.md).
