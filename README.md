# nRF52840 Tracker — SteamVR Driver

This is an [OpenVR](https://github.com/ValveSoftware/openvr) driver for full-body
**SuperMini nRF52840** trackers.

The whole project is made up of three repositories:

| Component | Repo | Role |
|-----------|------|------|
| Transmitter | [nrf52840_9dof_transmitter](https://github.com/Glebhl/nrf52840_9dof_transmitter) | Worn tracker(s) |
| Receiver / USB dongle | [nrf52840_9dof_receiver](https://github.com/Glebhl/nrf52840_9dof_receiver) | Listens to all trackers and bridges packets to USB |
| **SteamVR driver (this repo)** | [nrf52840_steamvr_driver](https://github.com/Glebhl/nrf52840_steamvr_driver) | OpenVR driver for SteamVR |

```
  ┌──────────────┐                    ┌────────────┐                 ┌──────────────┐
  │  Tracker(s)  │   2.4 GHz radio    │  Receiver  │   USB serial    │ SteamVR      │
  │  (this repo) │  ───────────────>  │  dongle    │  ────────────>  │ driver (DLL) │
  └──────────────┘                    └────────────┘                 └──────────────┘
```

> ⚠️ **Status: work in progress.** Not all functionality is implemented and the
> system is not yet fully working end to end.


## What it does

The driver uses nRF52840 trackers orientations to calculate bones positions and
registers them as HTC VIVE Trackers.

## Building

The driver is a single C++20 DLL built with `g++` (MinGW-w64). The project
has a VS Code Built Task [`.vscode/tasks.json`](.vscode/tasks.json).

Or compile with this command:
```bash
g++ -std=c++20 -shared -Iinclude src/steamvr/*.cpp src/serial/*.cpp src/filters/*.cpp src/config/*.cpp -o driver_mytracker.dll
```

The only dependency is the OpenVR driver header
[`include/openvr_driver.h`](include/openvr_driver.h); no extra libraries are
required.

## Installing into SteamVR

SteamVR loads external drivers from its `drivers/` directory.
The driver folder must follow the standard OpenVR layout:

```
mydriver/
  driver.vrdrivermanifest         — driver manifest (name: "mytracker")
  bin/win64/driver_mydriver.dll   — the built DLL
  resources/default.vrsettings    — driver settings (optional)
```

driver.vrdrivermanifest:
```
{
  "alwaysActivate": true,  // May be used to turn the driver on and off
  "name": "mydriver",
  "directory": "",
  "resourceOnly": false,
}
```


1. Build the DLL and copy it to `mytracker/bin/win64/driver_mytracker.dll`.
2. Register the driver with SteamVR, e.g.:

   ```
   "C:\Program Files (x86)\Steam\steamapps\common\SteamVR\bin\win64\vrpathreg.exe" adddriver "<path>\mytracker"
   ```

   (or copy the `mytracker` folder into the SteamVR folder, usually
   `C:\Program Files (x86)\Steam\steamapps\common\SteamVR\drivers\`).
3. Start SteamVR. The trackers will appear as VIVE trackers; assign them to body
   roles in the SteamVR full-body / binding UI.

Driver logs are written via `VRDriverLog` (prefixed `mytracker:`) and show up in
SteamVR's web console / log files.
