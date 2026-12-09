"""End-to-end tests of the openUC2 adapter against the simulated firmware.

Needs pymmcore whose device interface version matches the one the DLLs were built against,
and a folder containing mmgr_dal_openUC2.dll and mmgr_dal_UC2FirmwareSim.dll:

    set UC2_ADAPTER_DIR=C:\\path\\to\\build\\Release\\x64
    python tests/test_adapter_sim.py          (or: python -m pytest tests/test_adapter_sim.py)
"""

import os
import sys
import time

import pymmcore

ADAPTER_DIR = os.environ.get("UC2_ADAPTER_DIR", "")
STEP_UM = 0.3125


def make_core(mute=False, drop_is_done=False, firmware_name=None, children=True):
    core = pymmcore.CMMCore()
    core.setDeviceAdapterSearchPaths([ADAPTER_DIR])
    core.loadDevice("SimPort", "UC2FirmwareSim", "UC2FirmwareSim")
    core.initializeDevice("SimPort")
    core.setProperty("SimPort", "Mute", "1" if mute else "0")
    core.setProperty("SimPort", "DropIsDone", "1" if drop_is_done else "0")
    if firmware_name is not None:
        core.setProperty("SimPort", "FirmwareName", firmware_name)

    core.loadDevice("Hub", "openUC2", "openUC2-Hub")
    core.setProperty("Hub", "Port", "SimPort")
    core.initializeDevice("Hub")
    if children:
        for label, name in [("XY", "openUC2-XYStage"), ("Z", "openUC2-ZStage"), ("L1", "openUC2-Laser1")]:
            core.loadDevice(label, "openUC2", name)
            core.setParentLabel(label, "Hub")
            core.initializeDevice(label)
        core.setXYStageDevice("XY")
        core.setFocusDevice("Z")
    return core


def last_command(core):
    return core.getProperty("SimPort", "LastCommand")


def expect_error(fn, text):
    try:
        fn()
    except Exception as e:  # pymmcore raises RuntimeError with the device error text
        assert text in str(e), f"expected '{text}' in error, got: {e}"
        return str(e)
    raise AssertionError(f"expected an error containing '{text}'")


# --- hub / initialisation ---------------------------------------------------

def test_firmware_info():
    core = make_core(children=False)
    assert core.getProperty("Hub", "FirmwareName") == "UC2_Feather"
    assert core.getProperty("Hub", "FirmwareVersion") == "sim-1.0"


def test_no_answer_fails_fast_instead_of_hanging():
    t0 = time.monotonic()
    expect_error(lambda: make_core(mute=True, children=False), "No answer from the openUC2 board")
    assert time.monotonic() - t0 < 8, "hub init must give up after ~5 s"


def test_wrong_firmware_is_reported_by_name():
    expect_error(lambda: make_core(firmware_name="SomethingElse", children=False), "SomethingElse")


# --- stages ----------------------------------------------------------------

def test_xy_absolute_move():
    core = make_core()
    core.setXYPosition(1000.0, 500.0)
    core.waitForDevice("XY")
    x, y = core.getXYPosition()
    assert abs(x - 1000.0) < STEP_UM and abs(y - 500.0) < STEP_UM


def test_xy_absolute_move_uses_speed_property():
    core = make_core()
    core.setProperty("XY", "SpeedX", "2000")
    core.setXYPosition(100.0, 0.0)   # Y already at 0 -> only the X command is sent
    assert '"speed":2000' in last_command(core), last_command(core)
    core.waitForDevice("XY")


def test_relative_move_limit_check_uses_target():
    core = make_core()
    # target = 0 + 110000 steps, inside [-100000, 1000000]; the old check (pos - delta) rejected it
    core.setRelativeXYPosition(110000 * STEP_UM, 0.0)
    core.stop("XY")
    core.waitForDevice("XY")
    # target below the minimum must be rejected
    core.setXYPosition(0.0, 0.0)
    core.waitForDevice("XY")
    expect_error(lambda: core.setRelativeXYPosition(-110000 * STEP_UM, 0.0), "GOAL POSITION TOO SMALL")


def test_z_move_rounds_to_nearest_step():
    core = make_core()
    core.setPosition(10.0 * STEP_UM - 0.01)   # just below 10 steps; truncation would give 9
    core.waitForDevice("Z")
    assert '"position":10,' in last_command(core), last_command(core)


def test_busy_ends_when_firmware_drops_isdone():
    core = make_core(drop_is_done=True)
    t0 = time.monotonic()
    core.setPosition(100.0)          # 320 steps at 5000 steps/s = 64 ms
    core.waitForDevice("Z")
    elapsed = time.monotonic() - t0
    assert abs(core.getPosition() - 100.0) < STEP_UM
    assert elapsed < 2.0, f"Busy() took {elapsed:.2f} s without isDone"


def test_homing_direction_and_polarity():
    core = make_core()
    core.setProperty("Z", "HomeDirectionZ", "NEG")
    core.setProperty("Z", "HomePolarityZ", "NEG")
    core.home("Z")
    cmd = last_command(core)
    assert '"direction":-1' in cmd and '"endstoppolarity":0' in cmd, cmd
    core.waitForDevice("Z")
    assert core.getPosition() == 0.0

    core.setProperty("Z", "HomeDirectionZ", "POS")
    core.setProperty("Z", "HomePolarityZ", "POS")
    core.home("Z")
    cmd = last_command(core)
    assert '"direction":1' in cmd and '"endstoppolarity":1' in cmd, cmd
    core.waitForDevice("Z")


def test_xy_homing_finishes():
    core = make_core()
    core.setXYPosition(50.0, 50.0)
    core.waitForDevice("XY")
    core.home("XY")
    core.waitForDevice("XY")
    assert core.getXYPosition() == (0.0, 0.0) or tuple(core.getXYPosition()) == (0.0, 0.0)


def test_property_names_and_values():
    core = make_core()
    assert "NEG" in core.getAllowedPropertyValues("XY", "HomeDirectionX")
    assert "NEG" in core.getAllowedPropertyValues("XY", "HomeDirectionY")
    z_props = core.getDevicePropertyNames("Z")
    for name in ("HomeTimeoutZ", "HomePolarityZ", "HomeDirectionZ"):
        assert name in z_props
    assert "HomeTimeoutX" not in z_props
    core.setProperty("XY", "HomeTimeoutX", "60000")   # was capped at the speed range before


# --- laser -------------------------------------------------------------------

def test_laser_on_off():
    core = make_core()
    core.setProperty("L1", "UC2LaserPower", "500")
    core.setShutterOpen("L1", True)
    assert '"LASERval": 500' in last_command(core), last_command(core)
    assert core.getShutterOpen("L1")
    core.setShutterOpen("L1", False)
    assert '"LASERval": 0' in last_command(core), last_command(core)


def main():
    if not ADAPTER_DIR:
        print("Set UC2_ADAPTER_DIR to the folder with the built DLLs")
        return 2
    tests = [(n, f) for n, f in globals().items() if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        t0 = time.monotonic()
        try:
            fn()
            print(f"PASS {name} ({time.monotonic() - t0:.2f} s)")
        except Exception as e:
            failed += 1
            print(f"FAIL {name}: {type(e).__name__}: {e}")
    print(f"{len(tests) - failed}/{len(tests)} passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
