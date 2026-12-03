# AviatorPilot Documentation

The `docs/` tree contains the documentation for **[AviatorPilot](https://github.com/DuskyProjects/AviatorPilot)** (built on openpilot, StarPilot, and BluePilot):

- [Project Overview & Quick Install](../README.md) (`dusknoir.net/install`)
- [Vehicle Compatibility](VEHICLE_COMPATIBILITY.md) and [Upstream Car Reference](CARS.md)
- [Safety](SAFETY.md), [Limitations](LIMITATIONS.md), and [Stock Feature Integration](INTEGRATION.md)
- [Contributing Guide](CONTRIBUTING.md) and [How to Give Feedback](contributing/feedback.md)
- [Laptop & Device Build Guide](how-to/laptop-device-build.md)

## Local docs preview

**1. Build the site**
```bash
python3 docs/serve.py --build
```

**2. Serve locally** (rebuilds on change)
```bash
python3 docs/serve.py
```
