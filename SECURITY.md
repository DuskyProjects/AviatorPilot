# Security Policy

## Scope

This policy covers **AviatorPilot** (`DuskyProjects/AviatorPilot`), including fork-specific vehicle control code, Panda safety extensions, the Stratosphere web companion, and the feedback relay.

## Reporting a Vulnerability or Safety Defect

- **Sensitive security vulnerabilities** (such as authentication bypass, remote code execution, token exposure, or relay abuse): please report privately via [GitHub Security Advisories](https://github.com/DuskyProjects/AviatorPilot/security/advisories/new) on `DuskyProjects/AviatorPilot`.
- **Driving safety defects or unexpected vehicle actuation:** please open a [GitHub Issue](https://github.com/DuskyProjects/AviatorPilot/issues/new/choose) labeled **Safety concern** (or submit directly via **Stratosphere → Give Feedback** with sanitized logs attached) so affected drivers can be warned and patched immediately.
- **Upstream openpilot / AGNOS / comma hardware vulnerabilities:** please report directly to comma.ai at `security@comma.ai` (and `adeeb@comma.ai`).

## Safety Commitments

AviatorPilot operates strictly through factory-supported steering and cruise interfaces, never flashes custom EPS firmware, and preserves driver monitoring, excessive actuation checks, and Panda safety enforcement. See [docs/SAFETY.md](docs/SAFETY.md) for details.
