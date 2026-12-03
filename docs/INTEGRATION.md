# Integration with Stock Features

In all supported cars:
* Stock Lane Keep Assist (LKA) and stock ALC are replaced by AviatorPilot / openpilot ALC, which functions when engaged (or when Always-On Lateral is armed and active).
* Stock LDW is replaced by openpilot LDW.

Additionally, on specific supported cars (see Speed control in [Vehicle Compatibility](VEHICLE_COMPATIBILITY.md) and ACC in [Supported Cars](CARS.md)):
* Stock ACC is replaced by AviatorPilot / openpilot ACC (either by default or when **Optional Alpha Long** is enabled).
* openpilot FCW operates alongside or in place of stock FCW depending on vehicle platform.

AviatorPilot preserves all other stock safety and convenience features where supported by the vehicle interface, including Automatic Emergency Braking (AEB — note that Optional Alpha Long may disable stock AEB on some vehicles; verify for your exact model), auto high-beam, blind spot monitoring, and side collision warning.
