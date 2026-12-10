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


def make_core(mute=False, drop_is_done=False, firmware_name=None, children=True, legacy=False, refresh_ms=0):
    core = pymmcore.CMMCore()
    core.setDeviceAdapterSearchPaths([ADAPTER_DIR])
    core.loadDevice("SimPort", "UC2FirmwareSim", "UC2FirmwareSim")
    core.initializeDevice("SimPort")
    core.setProperty("SimPort", "Mute", "1" if mute else "0")
    core.setProperty("SimPort", "DropIsDone", "1" if drop_is_done else "0")
    core.setProperty("SimPort", "LegacyFirmware", "1" if legacy else "0")
    if firmware_name is not None:
        core.setProperty("SimPort", "FirmwareName", firmware_name)

    core.loadDevice("Hub", "openUC2", "openUC2-Hub")
    core.setProperty("Hub", "Port", "SimPort")
    core.initializeDevice("Hub")
    # background position refresh off unless a test needs it (keeps LastCommand deterministic)
    core.setProperty("Hub", "PositionRefreshMs", str(refresh_ms))
    if children:
        for label, name in [("XY", "openUC2-XYStage"), ("Z", "openUC2-ZStage"), ("L1", "openUC2-Laser1"),
                            ("L2", "openUC2-Laser2"), ("LED", "openUC2-LEDMatrix")]:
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


def test_soft_limits():
    core = make_core()
    # off by default: any target is sent
    core.setRelativeXYPosition(-200000.0, 0.0)
    core.stop("XY")
    core.waitForDevice("XY")
    core.setXYPosition(0.0, 0.0)
    core.waitForDevice("XY")

    core.setProperty("XY", "SoftLimits", "On")
    core.setProperty("XY", "SoftLimitMinUmX", "-100")
    core.setProperty("XY", "SoftLimitMaxUmX", "100")
    # relative moves are checked against the target (start + distance)
    core.setRelativeXYPosition(90.0, 0.0)
    core.waitForDevice("XY")
    expect_error(lambda: core.setRelativeXYPosition(20.0, 0.0), "outside the soft limits")
    expect_error(lambda: core.setXYPosition(-150.0, 0.0), "outside the soft limits")

    core.setProperty("Z", "SoftLimits", "On")
    core.setProperty("Z", "SoftLimitMaxUmZ", "10")
    expect_error(lambda: core.setPosition(20.0), "outside the soft limits")


def test_xy_move_is_one_command_with_qid():
    core = make_core()
    n = int(core.getProperty("SimPort", "CommandCount"))
    core.setXYPosition(100.0, 200.0)
    cmd = last_command(core)
    assert int(core.getProperty("SimPort", "CommandCount")) == n + 1, "X and Y must go in one /motor_act"
    assert '"stepperid":1' in cmd and '"stepperid":2' in cmd and '"qid":' in cmd, cmd
    core.waitForDevice("XY")
    x, y = core.getXYPosition()
    assert abs(x - 100.0) < STEP_UM and abs(y - 200.0) < STEP_UM


def test_set_origin():
    core = make_core()
    core.setXYPosition(100.0, 50.0)
    core.waitForDevice("XY")
    core.setOriginXY("XY")
    assert core.getProperty("SimPort", "ExternalMoveX") == "0", "firmware X counter must be 0"
    assert tuple(core.getXYPosition()) == (0.0, 0.0)
    core.setXYPosition(10.0, 0.0)
    core.waitForDevice("XY")
    assert abs(core.getXYPosition()[0] - 10.0) < STEP_UM

    core.setPosition(30.0)
    core.waitForDevice("Z")
    core.setOrigin("Z")
    assert core.getPosition() == 0.0
    # adapter (software) origin: firmware counter unchanged
    core.setPosition(20.0)
    core.waitForDevice("Z")
    core.setAdapterOrigin("Z", 0.0)
    assert abs(core.getPosition()) < 1e-9
    core.setPosition(-20.0)
    core.waitForDevice("Z")
    assert '"position":0,' in last_command(core), last_command(core)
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


def test_homing_not_ended_by_command_done():
    core = make_core()
    core.setPosition(50.0)
    core.waitForDevice("Z")
    t0 = time.monotonic()
    core.home("Z")   # the simulator acknowledges /home_act with state:done at once, homes in 0.8 s
    core.waitForDevice("Z")
    assert time.monotonic() - t0 > 0.7, "homing ended before the firmware reported it"
    assert core.getPosition() == 0.0


def test_emergency_stop_blocks_moves():
    core = make_core()
    core.setProperty("SimPort", "Emergency", "1")
    time.sleep(0.1)
    assert core.getProperty("Hub", "EmergencyStop") == "Active"
    expect_error(lambda: core.setXYPosition(10.0, 10.0), "Emergency stop")
    core.setProperty("SimPort", "Emergency", "0")
    time.sleep(0.1)
    assert core.getProperty("Hub", "EmergencyStop") == "Off"
    core.setXYPosition(10.0, 10.0)
    core.waitForDevice("XY")


def test_position_refresh_follows_joystick():
    core = make_core(refresh_ms=100)
    core.setProperty("SimPort", "ExternalMoveX", "3200")   # moved without a command
    time.sleep(0.5)
    assert abs(core.getXYPosition()[0] - 3200 * STEP_UM) < STEP_UM


def test_legacy_firmware_without_qid():
    core = make_core(legacy=True)
    core.setXYPosition(100.0, 0.0)
    core.waitForDevice("XY")
    assert abs(core.getXYPosition()[0] - 100.0) < STEP_UM
    core.setProperty("L2", "UC2LaserPower", "100")
    core.setShutterOpen("L2", True)
    core.setShutterOpen("L2", False)


def test_axis_mapping_pre_init():
    core = pymmcore.CMMCore()
    core.setDeviceAdapterSearchPaths([ADAPTER_DIR])
    core.loadDevice("SimPort", "UC2FirmwareSim", "UC2FirmwareSim")
    core.initializeDevice("SimPort")
    core.loadDevice("Hub", "openUC2", "openUC2-Hub")
    core.setProperty("Hub", "Port", "SimPort")
    core.initializeDevice("Hub")
    core.loadDevice("Z", "openUC2", "openUC2-ZStage")
    core.setParentLabel("Z", "Hub")
    core.setProperty("Z", "StepperIdZ", "0")      # Z on the A axis
    core.setProperty("Z", "StepSizeUmZ", "0.1")
    core.initializeDevice("Z")
    core.setFocusDevice("Z")
    core.setPosition(10.0)
    cmd = last_command(core)
    assert '"stepperid":0' in cmd and '"position":100,' in cmd, cmd
    core.waitForDevice("Z")


def test_detection():
    core = pymmcore.CMMCore()
    core.setDeviceAdapterSearchPaths([ADAPTER_DIR])
    core.loadDevice("SimPort", "UC2FirmwareSim", "UC2FirmwareSim")
    core.loadDevice("Hub", "openUC2", "openUC2-Hub")
    core.setProperty("Hub", "Port", "SimPort")
    assert core.detectDevice("Hub") == pymmcore.CanCommunicate
    core.initializeDevice("Hub")
    installed = core.getInstalledDevices("Hub")
    assert "openUC2-XYStage" in installed and "openUC2-LEDMatrix" in installed, installed
    assert "openUC2-Laser2" in installed
    assert "openUC2-Laser1" not in installed, "laser 0 has no output pin in the (simulated) firmware"


# --- WP6: hard limits, unsupported tasks, objective slider, extra axis ---------------

def test_hard_limit_status():
    core = make_core(refresh_ms=50)
    time.sleep(0.4)   # every 4th refresh reads the full status
    assert core.getProperty("XY", "HardLimitX") == "OK", core.getProperty("XY", "HardLimitX")
    core.setProperty("SimPort", "HardLimitX", "1")
    time.sleep(0.4)
    assert core.getProperty("XY", "HardLimitX") == "Triggered"
    assert core.getProperty("XY", "HardLimitY") == "OK"
    assert core.getProperty("Z", "HardLimitZ") == "OK"


def test_unsupported_task_fails_fast():
    core = make_core()
    core.setProperty("SimPort", "RejectTask", "/ledarr_act")
    t0 = time.monotonic()
    expect_error(lambda: core.setShutterOpen("LED", True), "not supported by this firmware")
    assert time.monotonic() - t0 < 0.5, "must not wait for the answer timeout"


def add_device(core, label, name, pre=None):
    core.loadDevice(label, "openUC2", name)
    core.setParentLabel(label, "Hub")
    for k, v in (pre or {}).items():
        core.setProperty(label, k, v)
    core.initializeDevice(label)


def test_objective_slider():
    core = make_core()
    add_device(core, "Obj", "openUC2-ObjectiveSlider", {"NumberOfPositions": "3"})
    core.setProperty("Obj", "Position-1-Steps", "5000")
    core.setProperty("Obj", "Position-2-Steps", "-3000")
    core.setProperty("Obj", "Speed", "20000")
    core.setState("Obj", 1)
    assert '"stepperid":0' in last_command(core) and '"position":5000,' in last_command(core), last_command(core)
    core.waitForDevice("Obj")
    assert core.getState("Obj") == 1
    assert core.getStateLabel("Obj") == "Position-2"
    core.setStateLabel("Obj", "Position-3")
    core.waitForDevice("Obj")
    assert core.getState("Obj") == 2
    core.setProperty("Obj", "Home", "Start")
    assert '"/home_act"' in last_command(core) and '"direction":-1' in last_command(core), last_command(core)
    core.waitForDevice("Obj")
    assert core.getState("Obj") == 0   # homed to 0 = Position-0-Steps


def test_extra_axis_stage():
    core = make_core()
    add_device(core, "A", "openUC2-Stage", {"StepperId": "0", "StepSizeUm": "1.0"})
    core.setPosition("A", 25.0)
    assert '"stepperid":0' in last_command(core) and '"position":25,' in last_command(core), last_command(core)
    core.waitForDevice("A")
    assert core.getPosition("A") == 25.0
    assert not core.isStageSequenceable("A")


# --- WP7: stage sequencing (firmware stage scan) --------------------------------------

def wait_sequence_done(core, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        st = core.getProperty("Hub", "SequenceStatus")
        if st.startswith("stage scan finished"):
            return st
        time.sleep(0.05)
    raise AssertionError("sequence did not finish: " + core.getProperty("Hub", "SequenceStatus"))


def test_not_sequenceable_by_default():
    core = make_core()
    assert not core.isXYStageSequenceable("XY")
    assert not core.isStageSequenceable("Z")
    core.setProperty("Hub", "StageSequencing", "On")
    assert core.isXYStageSequenceable("XY")
    assert core.isStageSequenceable("Z")
    assert core.getXYStageSequenceMaxLength("XY") == 150


def test_xy_sequence():
    core = make_core()
    core.setProperty("Hub", "StageSequencing", "On")
    core.setProperty("Hub", "SequenceStartDelayMs", "50")
    xs = [0.0, 31.25, 62.5, 31.25]
    ys = [0.0, 0.0, 31.25, 31.25]
    core.loadXYStageSequence("XY", xs, ys)
    core.startXYStageSequence("XY")
    assert core.getProperty("Hub", "SequenceStatus") == "Waiting"
    st = wait_sequence_done(core)
    assert "4 frames, complete" in st, st
    assert core.getProperty("Hub", "SequenceTriggers") == "4"
    cmd = core.getProperty("SimPort", "LastScan")
    assert '"coordinates":[{"x":0,"y":0},{"x":100,"y":0},{"x":200,"y":100},{"x":100,"y":100}]' in cmd, cmd
    assert '"tPre":20' in cmd and '"tPost":20' in cmd and '"illumination":[0,0,0,0,0]' in cmd, cmd
    core.stopXYStageSequence("XY")
    time.sleep(0.1)
    x, y = core.getXYPosition()
    assert abs(x - 31.25) < STEP_UM and abs(y - 31.25) < STEP_UM


def test_xy_and_z_sequences_are_one_scan():
    core = make_core()
    core.setProperty("Hub", "StageSequencing", "On")
    core.setProperty("Hub", "SequenceStartDelayMs", "50")
    core.loadXYStageSequence("XY", [10.0, 20.0], [0.0, 0.0])
    core.loadStageSequence("Z", [1.25, 2.5])
    n = int(core.getProperty("SimPort", "ScanCount"))
    core.startXYStageSequence("XY")
    core.startStageSequence("Z")
    wait_sequence_done(core)
    assert int(core.getProperty("SimPort", "ScanCount")) == n + 1
    cmd = core.getProperty("SimPort", "LastScan")
    assert '{"x":32,"y":0,"z":4},{"x":64,"y":0,"z":8}' in cmd, cmd


def test_z_linear_sequence_keeps_xy():
    core = make_core()
    core.setXYPosition(100.0, 50.0)
    core.waitForDevice("XY")
    core.setProperty("Hub", "StageSequencing", "On")
    core.setProperty("Hub", "SequenceStartDelayMs", "0")
    core.setStageLinearSequence("Z", 3.125, 3)
    core.startStageSequence("Z")
    st = wait_sequence_done(core)
    assert "3 frames" in st, st
    assert '{"x":320,"y":160,"z":0},{"x":320,"y":160,"z":10},{"x":320,"y":160,"z":20}' in core.getProperty("SimPort", "LastScan"), core.getProperty("SimPort", "LastScan")


def test_sequence_stop_aborts_scan():
    core = make_core()
    core.setProperty("Hub", "StageSequencing", "On")
    core.setProperty("Hub", "SequenceStartDelayMs", "0")
    core.setProperty("Hub", "SequenceExposureMs", "500")
    core.loadXYStageSequence("XY", [0.0, 10.0, 20.0, 30.0], [0.0] * 4)
    core.startXYStageSequence("XY")
    time.sleep(0.3)
    core.stopXYStageSequence("XY")
    st = wait_sequence_done(core)
    assert "aborted" in st, st


def test_sequence_respects_soft_limits():
    core = make_core()
    core.setProperty("Hub", "StageSequencing", "On")
    core.setProperty("XY", "SoftLimits", "On")
    core.setProperty("XY", "SoftLimitMaxUmX", "50")
    core.loadXYStageSequence("XY", [0.0, 100.0], [0.0, 0.0])
    expect_error(lambda: core.startXYStageSequence("XY"), "outside the soft limits")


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
    assert '"LASERval":500' in last_command(core), last_command(core)
    assert core.getShutterOpen("L1")
    core.setShutterOpen("L1", False)
    assert '"LASERval":0' in last_command(core), last_command(core)


def test_laser_info_and_percent():
    core = make_core()
    assert core.getProperty("L2", "FirmwarePin") == "12"
    assert core.getProperty("L2", "MaxValue") == "1024"
    assert core.getProperty("L2", "LaserId") == "1"
    core.setProperty("L2", "PowerPercent", "50")
    assert core.getProperty("L2", "UC2LaserPower") == "512"
    core.setShutterOpen("L2", True)
    assert core.getProperty("SimPort", "LaserValues") == "0,512,0,0"
    core.setShutterOpen("L2", False)
    assert core.getProperty("SimPort", "LaserValues") == "0,0,0,0"


def test_old_shutter_name_still_loads():
    # configurations made with the first adapter version (2025) use "openUC2-LED-Laser"
    core = make_core()
    add_device(core, "Old", "openUC2-LED-Laser")
    assert core.getDeviceName("Old") == "openUC2-LED-Laser"
    assert core.getProperty("Old", "LaserId") == "1"
    core.setProperty("Old", "UC2LaserPower", "100")
    core.setShutterOpen("Old", True)
    assert core.getProperty("SimPort", "LaserValues") == "0,100,0,0"
    core.setShutterOpen("Old", False)
    assert core.getProperty("SimPort", "LaserValues") == "0,0,0,0"


def test_led_matrix():
    core = make_core()
    core.setProperty("LED", "Pattern", "Left")
    core.setProperty("LED", "Red", "10")
    core.setShutterOpen("LED", True)
    cmd = last_command(core)
    assert '"action":"halves"' in cmd and '"region":"left"' in cmd and '"r":10' in cmd, cmd
    core.setProperty("LED", "Pattern", "Rings")   # re-applied while on
    assert '"action":"rings"' in last_command(core), last_command(core)
    core.setShutterOpen("LED", False)
    assert '"action":"off"' in last_command(core), last_command(core)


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
