"""Smoke test of the openUC2 adapter on a real board.

Safe by design: no homing, lasers and LEDs are never switched on, and every move is a small
move (default 100 steps = 31 um) that returns to its start position. SetOrigin is tested by
zeroing the X/Y counters and writing the old values back. Stage sequencing runs a firmware stage
scan through 3 points (start, +STEPS, start) with all lights off; the objective slider moves the A axis
by STEPS and back.

    set UC2_ADAPTER_DIR=C:\\path\\to\\build\\Release\\x64     (contains mmgr_dal_openUC2.dll)
    set MM_DIR=C:\\Program Files\\Micro-Manager-2.0           (contains mmgr_dal_SerialManager.dll)
    set UC2_PORT=COM3
    python tests/test_adapter_hardware.py

Optional: UC2_DTR=Disable to check the error message for a port that resets the board,
UC2_STEPS to change the move size, UC2_LOG=path for the Micro-Manager debug log.
"""

import os
import sys
import time

import pymmcore

ADAPTER_DIR = os.environ["UC2_ADAPTER_DIR"]
MM_DIR = os.environ["MM_DIR"]
PORT = os.environ.get("UC2_PORT", "COM3")
DTR = os.environ.get("UC2_DTR", "Enable")
STEPS = int(os.environ.get("UC2_STEPS", "100"))
STEP_UM = 0.3125


def timed(label, fn):
    t0 = time.monotonic()
    result = fn()
    print(f"  {label}: {time.monotonic() - t0:.2f} s")
    return result


def main():
    core = pymmcore.CMMCore()
    core.setDeviceAdapterSearchPaths([ADAPTER_DIR, MM_DIR])
    log = os.environ.get("UC2_LOG")
    if log:
        core.setPrimaryLogFile(log)
        core.enableDebugLog(True)

    core.loadDevice(PORT, "SerialManager", PORT)
    core.setProperty(PORT, "BaudRate", "115200")
    core.setProperty(PORT, "DTR", DTR)
    core.initializeDevice(PORT)

    core.loadDevice("Hub", "openUC2", "openUC2-Hub")
    core.setProperty("Hub", "Port", PORT)
    timed("hub init", lambda: core.initializeDevice("Hub"))
    print("  firmware:", core.getProperty("Hub", "FirmwareName"), core.getProperty("Hub", "FirmwareVersion"))
    print("  port DTR now:", core.getProperty(PORT, "DTR"))

    print("  emergency stop:", core.getProperty("Hub", "EmergencyStop"))
    print("  installed devices:", ", ".join(core.getInstalledDevices("Hub")))

    for label, name in [("XY", "openUC2-XYStage"), ("Z", "openUC2-ZStage"), ("L2", "openUC2-Laser2"),
                        ("LED", "openUC2-LEDMatrix")]:
        core.loadDevice(label, "openUC2", name)
        core.setParentLabel(label, "Hub")
        timed(f"{label} init", lambda: core.initializeDevice(label))
    core.setXYStageDevice("XY")
    core.setFocusDevice("Z")

    failures = []

    def check(cond, msg):
        print(("  ok   " if cond else "  FAIL ") + msg)
        if not cond:
            failures.append(msg)

    x0, y0 = core.getXYPosition()
    z0 = core.getPosition()
    print(f"start position: x={x0} um, y={y0} um, z={z0} um")
    d = STEPS * STEP_UM

    print(f"X +{STEPS} steps and back")
    core.setRelativeXYPosition(d, 0)
    timed("wait", lambda: core.waitForDevice("XY"))
    x1, y1 = core.getXYPosition()
    check(abs(x1 - (x0 + d)) < STEP_UM and abs(y1 - y0) < STEP_UM, f"X moved to {x1} (expected {x0 + d})")
    core.setRelativeXYPosition(-d, 0)
    timed("wait", lambda: core.waitForDevice("XY"))
    x2, _ = core.getXYPosition()
    check(abs(x2 - x0) < STEP_UM, f"X back at {x2} (expected {x0})")

    print(f"Y absolute +{STEPS} steps and back")
    core.setXYPosition(x0, y0 + d)
    timed("wait", lambda: core.waitForDevice("XY"))
    _, y1 = core.getXYPosition()
    check(abs(y1 - (y0 + d)) < STEP_UM, f"Y moved to {y1} (expected {y0 + d})")
    core.setXYPosition(x0, y0)
    timed("wait", lambda: core.waitForDevice("XY"))
    _, y2 = core.getXYPosition()
    check(abs(y2 - y0) < STEP_UM, f"Y back at {y2} (expected {y0})")

    print(f"Z +{STEPS} steps and back")
    try:
        core.setPosition(z0 + d)
        timed("wait", lambda: core.waitForDevice("Z"))
        z1 = core.getPosition()
        check(abs(z1 - (z0 + d)) < STEP_UM, f"Z moved to {z1} (expected {z0 + d})")
        core.setPosition(z0)
        timed("wait", lambda: core.waitForDevice("Z"))
        z2 = core.getPosition()
        check(abs(z2 - z0) < STEP_UM, f"Z back at {z2} (expected {z0})")
    except RuntimeError as e:
        check(False, f"Z move refused: {str(e).splitlines()[0]}")

    print(f"X and Y together +{STEPS} steps and back (one command)")
    core.setXYPosition(x0 + d, y0 + d)
    timed("wait", lambda: core.waitForDevice("XY"))
    x1, y1 = core.getXYPosition()
    check(abs(x1 - (x0 + d)) < STEP_UM and abs(y1 - (y0 + d)) < STEP_UM, f"XY at {x1}, {y1}")
    core.setXYPosition(x0, y0)
    timed("wait", lambda: core.waitForDevice("XY"))
    x2, y2 = core.getXYPosition()
    check(abs(x2 - x0) < STEP_UM and abs(y2 - y0) < STEP_UM, f"XY back at {x2}, {y2}")

    print("SetOrigin XY, then restore the old counters")
    sx, sy = round(x0 / STEP_UM), round(y0 / STEP_UM)
    core.setOriginXY("XY")
    xo, yo = core.getXYPosition()
    check(xo == 0.0 and yo == 0.0, f"XY after SetOrigin: {xo}, {yo}")
    core.setSerialPortCommand(PORT, '{"task":"/motor_act","setpos":{"steppers":[{"stepperid":1,"posval":%d},'
                              '{"stepperid":2,"posval":%d}]}}' % (sx, sy), "\n")
    time.sleep(1.2)                  # the hub's background refresh (PositionRefreshMs) picks up the new counters
    xr, yr = core.getXYPosition()
    check(abs(xr - x0) < STEP_UM and abs(yr - y0) < STEP_UM, f"XY counters restored: {xr}, {yr}")

    print("Hard limit state:", core.getProperty("XY", "HardLimitX"), core.getProperty("XY", "HardLimitY"),
          core.getProperty("Z", "HardLimitZ"))

    print("XY stage sequence (firmware stage scan, 3 points, back at start)")
    core.setProperty("Hub", "StageSequencing", "On")
    core.setProperty("Hub", "SequenceSettleMs", "10")
    core.setProperty("Hub", "SequenceExposureMs", "10")
    core.setProperty("Hub", "SequenceStartDelayMs", "50")
    core.loadXYStageSequence("XY", [x0, x0 + d, x0], [y0, y0, y0])
    t0 = time.monotonic()
    core.startXYStageSequence("XY")
    status = ""
    while time.monotonic() - t0 < 10:
        status = core.getProperty("Hub", "SequenceStatus")
        if status.startswith("stage scan finished"):
            break
        time.sleep(0.05)
    print(f"  {status} after {time.monotonic() - t0:.2f} s, triggers: {core.getProperty('Hub', 'SequenceTriggers')}")
    check(status == "stage scan finished: 3 frames, complete", "stage scan completed with 3 frames")
    check(core.getProperty("Hub", "SequenceTriggers") == "3", "3 camera trigger notifications")
    core.stopXYStageSequence("XY")
    time.sleep(0.3)
    xs, ys = core.getXYPosition()
    check(abs(xs - x0) < STEP_UM and abs(ys - y0) < STEP_UM, f"XY back at start after the scan: {xs}, {ys}")

    print("Z linear sequence (2 slices), then back")
    core.setStageLinearSequence("Z", d, 2)
    t0 = time.monotonic()
    core.startStageSequence("Z")
    while time.monotonic() - t0 < 10:
        status = core.getProperty("Hub", "SequenceStatus")
        if status.startswith("stage scan finished") and core.getProperty("Hub", "SequenceTriggers") == "2":
            break
        time.sleep(0.05)
    check(status == "stage scan finished: 2 frames, complete", f"Z scan: {status}")
    time.sleep(0.3)
    check(abs(core.getPosition() - (z0 + d)) < STEP_UM, f"Z at last slice: {core.getPosition()}")
    core.setPosition(z0)
    core.waitForDevice("Z")
    check(abs(core.getPosition() - z0) < STEP_UM, f"Z back at {core.getPosition()}")
    core.setProperty("Hub", "StageSequencing", "Off")

    print("Objective slider on the A axis (+STEPS and back)")
    core.loadDevice("Obj", "openUC2", "openUC2-ObjectiveSlider")
    core.setParentLabel("Obj", "Hub")
    core.initializeDevice("Obj")
    core.loadDevice("A", "openUC2", "openUC2-Stage")
    core.setParentLabel("A", "Hub")
    core.setProperty("A", "StepSizeUm", "1")
    core.initializeDevice("A")
    a0 = int(round(core.getPosition("A")))
    core.setProperty("Obj", "Position-0-Steps", str(a0))
    core.setProperty("Obj", "Position-1-Steps", str(a0 + STEPS))
    core.setState("Obj", 1)
    timed("wait", lambda: core.waitForDevice("Obj"))
    check(round(core.getPosition("A")) == a0 + STEPS and core.getState("Obj") == 1, f"A at {core.getPosition('A')} (state {core.getState('Obj')})")
    core.setState("Obj", 0)
    timed("wait", lambda: core.waitForDevice("Obj"))
    check(round(core.getPosition("A")) == a0 and core.getState("Obj") == 0, f"A back at {core.getPosition('A')}")

    print("Laser 2 (info, power 0 and close only; never switched on)")
    print("  pin:", core.getProperty("L2", "FirmwarePin"), " max:", core.getProperty("L2", "MaxValue"))
    core.setProperty("L2", "UC2LaserPower", "0")
    core.setShutterOpen("L2", False)
    check(not core.getShutterOpen("L2"), "laser 2 closed")

    print("LED matrix (off only)")
    try:
        core.setShutterOpen("LED", False)
        check(True, "LED matrix off acknowledged")
    except RuntimeError as e:
        check(False, f"LED matrix off: {str(e).splitlines()[0]}")

    print(f"{'ALL OK' if not failures else str(len(failures)) + ' FAILURE(S)'}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
