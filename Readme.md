# openUC2 Micro-Manager device adapter

Micro-Manager device adapter for openUC2 microscopes driven by the UC2 ESP32 firmware
(JSON over USB serial). It provides:

| Device | Type | What it does |
|---|---|---|
| `openUC2-Hub` | Hub | Owns the serial port, checks the firmware, shows `FirmwareName` / `FirmwareVersion` |
| `openUC2-XYStage` | XY stage | Steppers X (id 1) and Y (id 2) |
| `openUC2-ZStage` | Stage (focus) | Stepper Z (id 3) |
| `openUC2-Laser1` … `Laser4` | Shutter | Laser ids 0–3; open/close switches the laser, `UC2LaserPower` (0–1024) sets the power |

The camera is not part of this adapter; add your camera's own Micro-Manager adapter
(e.g. Daheng) in the hardware configuration wizard.

Originally developed by Christian Karras (April 2025, tested with Micro-Manager 2.0.3 20250304,
firmware `UC2_Feather V2.0`, Daheng Mercury 2 / MV-CE060-10UC).

## Setting up in Micro-Manager

1. Start Micro-Manager with the "None" configuration.
2. Devices → Hardware Configuration Wizard → Create new configuration.
3. Add `openUC2` → `openUC2-Hub`, select the board's COM port and set its `BaudRate` to `115200`.
4. Select all devices offered by the hub, add your camera, finish the wizard and save the configuration.

If the board does not answer (wrong port, wrong baud rate, port in use by ImSwitch or a serial monitor),
loading the hub fails after about 5 s with an error saying so.

Example configurations: `UC2_NoCam_Port5.cfg`, `UC2_Daheng_Port5.cfg` (adjust the COM port).

### Lasers
- Pick a laser as the shutter device; open/close switches it on/off (switch "Auto" shutter off if you want manual control).
- Set the power in the Device Property Browser: `openUC2-LaserN` → `UC2LaserPower`.

### Stages
- Use the normal Micro-Manager stage controls.
- Speeds (`SpeedX`, `SpeedY`, `SpeedZ`, in steps/s) apply to absolute and relative moves.
- Homing: `HomeDirection*` (`POS`/`NEG`), `HomePolarity*` (`POS` → endstop polarity 1, `NEG` → 0),
  `HomeSpeed*` and `HomeTimeout*` (firmware homing timeout in ms, default 20000).
- A move is finished when the firmware reports `isDone:1`. Some firmware versions do not always send it;
  the adapter then polls the position and treats the move as finished once the axis is at its target or
  has stopped moving, so Micro-Manager does not wait forever.

## Compile-time settings

Axis ids, step sizes (0.3125 µm/step), travel limits, default speeds and homing settings, laser ids and the
expected firmware name (`UC2_Feather`) are set in `UC2Defaults.h`. There are no endstops in the limit
handling yet; the min/max positions there are soft limits.

## Building

The adapter builds inside a checkout of
[micro-manager/mmCoreAndDevices](https://github.com/micro-manager/mmCoreAndDevices). The DLL has to be built
against the same device interface version as the Micro-Manager you load it into (current nightlies: 75).

Visual Studio 2022 (v143 toolset), from anywhere:

```powershell
msbuild openUC2.vcxproj /p:Configuration=Release /p:Platform=x64 /p:MMCoreAndDevicesDir=C:\path\to\mmCoreAndDevices /p:SolutionDir=C:\path\to\output\
```

If this folder sits at `mmCoreAndDevices\DeviceAdapters\openUC2`, `MMCoreAndDevicesDir` can be omitted.
The result is `build\Release\x64\mmgr_dal_openUC2.dll` under `SolutionDir`; copy it into the Micro-Manager
installation folder. `Makefile.am` is provided for the Linux/macOS autotools build inside mmCoreAndDevices.

GitHub Actions (`.github/workflows/build.yml`) builds the adapter against mmCoreAndDevices `main`,
runs the simulator tests and uploads the DLL as an artifact.

## Testing without hardware

`tests/UC2FirmwareSim` is a Micro-Manager serial port device that emulates the firmware (state, moves,
homing, lasers) and can inject faults (`Mute`, `DropIsDone`, `FirmwareName`). `tests/test_adapter_sim.py`
loads it together with the adapter in [pymmcore](https://pypi.org/project/pymmcore/) and checks
initialisation, moves, homing, limits and lasers:

```powershell
msbuild tests\UC2FirmwareSim\UC2FirmwareSim.vcxproj /p:Configuration=Release /p:Platform=x64 /p:MMCoreAndDevicesDir=C:\path\to\mmCoreAndDevices /p:SolutionDir=C:\path\to\output\
```

```powershell
$env:UC2_ADAPTER_DIR = "C:\path\to\output\build\Release\x64"; python tests\test_adapter_sim.py
```

pymmcore's device interface version must match the one the DLLs were built against.

## Known limitations
- `SetOrigin` does nothing yet; limits and step sizes are compile-time constants.
- Positions are only updated from messages the firmware sends after adapter moves, so joystick moves are not seen.
- Homing longer than Micro-Manager's `Core-TimeoutMs` (default 5 s) makes `waitForDevice` report a timeout; raise that core property if needed.
- Laser state is not read back from the board; the number of lasers is fixed at 4.
- No hardware triggering or stage sequencing.
