"""Tests of the Drone wiring around the override logic: the command gate, the handover, the
watchdog thread and run_mission. ROS is stubbed (see conftest.py); these tests are skipped when real
ROS is installed because they would try to create real nodes.

    cd swarm_ws/swarm && python3 -m pytest test/test_drone_gate.py -v
"""
import time
from types import SimpleNamespace
from unittest import mock

import pytest

from conftest import ROS_IS_STUBBED
from swarm import drone_api_new as api
from swarm.drone_api_new import Drone, ManualOverride, MissionAbort, OverrideConfig, Status

pytestmark = pytest.mark.skipif(not ROS_IS_STUBBED, reason="needs the stubbed ROS layer")

REST = [1500, 1500, 1500, 1500, 1000, 1425, 1500, 1500, 1500, 1500]


def rc_msg(**override):
    ch = list(REST)
    for k, v in override.items():
        ch[int(k[1:]) - 1] = v
    return SimpleNamespace(channels=ch)


def state_msg(mode="GUIDED", connected=True, armed=True):
    return SimpleNamespace(mode=mode, connected=connected, armed=armed)


@pytest.fixture
def drone(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)                      # override_<name>.log lands in tmp
    # the stubbed ROS classes cannot carry request fields, so give the recorder real ones
    monkeypatch.setattr(api, "SetMode", SimpleNamespace(Request=lambda custom_mode: SimpleNamespace(custom_mode=custom_mode)))
    monkeypatch.setattr(api, "CommandTOL", SimpleNamespace(Request=lambda altitude: SimpleNamespace(altitude=altitude)))
    d = Drone("drone9", peers=["drone8", "drone9"], origin=(0.0, 9.0),
              override=OverrideConfig(mode_channel=6, handover_timeout=2.0))
    d.home_z = 0.0
    yield d
    d._closing.set()


def arm_watchdog(d, now=None):
    """Feed enough rc/in to pass the pre-arm check, then activate like takeoff() does."""
    now = time.monotonic()
    for i in range(15):
        d._rc_samples.append((now - 1.4 + i * 0.1, tuple(REST)))
    res = d.monitor.prearm_check(list(d._rc_samples), 6, now)
    assert res.ok, res.lines
    d.monitor.activate(res.baseline, res.watch, 6, "GUIDED", now)
    d._on_state(state_msg())                          # vehicle armed in GUIDED


def record_modes(d):
    """Replace the MAVROS plumbing by a recorder of requested flight modes."""
    asked = []

    def fake_call(client, req, timeout=None, *, handover=False):
        if not handover:
            d.check_override()
        asked.append(req)
        return SimpleNamespace(mode_sent=True, success=True)

    d._call = fake_call
    d._wait_mode = lambda mode, timeout: True
    return asked


def modes(asked):
    return [getattr(r, "custom_mode", None) for r in asked if getattr(r, "custom_mode", None)]


# ----------------------------------------------------------------------------- the gate
def test_every_command_is_refused_after_a_stick_override(drone):
    arm_watchdog(drone)
    record_modes(drone)
    drone._on_rc(rc_msg(c2=1900))                     # pilot shoves the pitch stick
    assert drone.is_overridden() and drone.status == Status.OVERRIDDEN
    for call in (lambda: drone.goto(1, 1, 1), lambda: drone.set_mode("GUIDED"), drone.arm, drone.disarm,
                 drone.stop, lambda: drone.takeoff(1.0), lambda: drone.land(), lambda: drone.wait(0.1),
                 lambda: drone.move_to(1, 1, 1), lambda: drone.step_body(1.0), drone.check_override):
        with pytest.raises(ManualOverride):
            call()


def test_gate_closes_even_for_the_raw_service_call(drone):
    arm_watchdog(drone)
    drone._on_rc(rc_msg(c1=1900))
    with pytest.raises(ManualOverride):
        Drone._call(drone, mock.MagicMock(), object())


def test_mission_except_exception_cannot_swallow_it(drone):
    arm_watchdog(drone)
    drone._on_rc(rc_msg(c1=1900))
    reached = []
    try:
        try:
            drone.goto(0, 0, 1)
        except Exception:
            reached.append("swallowed")
    except ManualOverride:
        reached.append("propagated")
    assert reached == ["propagated"]


# ----------------------------------------------------------------------------- the handover
def run_handover(d, trigger):
    asked = record_modes(d)
    trigger()
    assert d._handover_done.wait(3.0), "handover thread did not finish"
    return modes(asked)


def test_stick_override_hands_over_in_loiter(drone):
    arm_watchdog(drone)
    assert run_handover(drone, lambda: drone._on_rc(rc_msg(c2=1900))) == ["LOITER"]


def test_handover_falls_back_to_next_mode_and_keeps_retrying(drone):
    arm_watchdog(drone)
    asked = record_modes(drone)
    seen = []
    drone._wait_mode = lambda mode, timeout: (seen.append(mode) or mode == "BRAKE")   # LOITER, POSHOLD refuse
    drone._on_rc(rc_msg(c2=1900))
    assert drone._handover_done.wait(3.0)
    assert modes(asked)[:3] == ["LOITER", "POSHOLD", "BRAKE"]


def test_handover_retries_past_three_attempts(drone):
    arm_watchdog(drone)
    asked = record_modes(drone)
    drone._wait_mode = lambda mode, timeout: len(asked) >= 7      # only succeeds on the 7th request
    drone._on_rc(rc_msg(c1=1900))
    assert drone._handover_done.wait(3.0)
    assert len(modes(asked)) >= 7


def test_mode_switch_override_sends_no_mode_command(drone):
    arm_watchdog(drone)
    assert run_handover(drone, lambda: [drone._on_rc(rc_msg(c6=1555)) for _ in range(2)]) == []
    assert drone.monitor.trigger.kind == "mode_switch"


def test_pilot_mode_change_override_sends_no_mode_command(drone):
    arm_watchdog(drone)
    assert run_handover(drone, lambda: drone._on_state(state_msg("LAND"))) == []
    assert drone.monitor.trigger.kind == "mode_change"


def test_invalid_rc_lands(drone):
    arm_watchdog(drone)
    assert run_handover(drone, lambda: [drone._on_rc(rc_msg(c1=0)) for _ in range(2)]) == ["LAND"]
    assert drone.monitor.trigger.kind == "rc_lost"


def test_rc_silence_is_caught_by_the_watchdog_thread_and_lands(drone):
    """No rc/in at all: only the plain watchdog thread can notice. Nothing else is calling in."""
    drone.override_cfg.rc_timeout = 0.3
    arm_watchdog(drone)
    asked = record_modes(drone)
    deadline = time.monotonic() + 3.0
    while not drone.is_overridden() and time.monotonic() < deadline:
        drone._on_state(state_msg())                  # FCU state keeps flowing, RC does not
        time.sleep(0.05)
    assert drone.is_overridden(), "RC silence went unnoticed"
    assert drone.monitor.trigger.kind == "rc_lost"
    assert drone._handover_done.wait(3.0)
    assert modes(asked) == ["LAND"]


def test_fcu_silence_is_caught_by_the_watchdog_thread(drone):
    drone.override_cfg.state_timeout = 0.3
    arm_watchdog(drone)
    record_modes(drone)
    deadline = time.monotonic() + 3.0
    while not drone.is_overridden() and time.monotonic() < deadline:
        drone._on_rc(rc_msg())                        # RC fine, FCU state silent
        time.sleep(0.05)
    assert drone.is_overridden() and drone.monitor.trigger.kind == "fcu_link"


def test_script_requested_land_is_not_an_override(drone):
    arm_watchdog(drone)
    asked = record_modes(drone)
    drone.set_mode("LAND")
    drone._on_state(state_msg("LAND"))
    assert not drone.is_overridden() and modes(asked) == ["LAND"]


def test_override_is_logged_to_a_file(drone, tmp_path):
    arm_watchdog(drone)
    record_modes(drone)
    drone._on_rc(rc_msg(c1=1900))
    assert drone._handover_done.wait(3.0)
    text = (tmp_path / "override_drone9.log").read_text()
    assert "pilot_input" in text and "ch1" in text


def test_on_override_callback_runs(drone):
    got = []
    drone.on_override = got.append
    arm_watchdog(drone)
    record_modes(drone)
    drone._on_rc(rc_msg(c1=1900))
    assert drone._handover_done.wait(3.0)
    assert got and "ch1" in got[0]


# ----------------------------------------------------------------------------- landing / run_mission
def test_land_safely_sends_nothing_after_an_override(drone):
    arm_watchdog(drone)
    asked = record_modes(drone)
    drone._on_rc(rc_msg(c6=1555))
    drone._on_rc(rc_msg(c6=1555))
    drone.state_override = None
    assert drone.land_safely() is False
    assert modes(asked) == []
    assert not any(getattr(r, "altitude", None) is not None for r in asked)


def test_run_mission_always_lands_and_closes(monkeypatch):
    log = []

    class Fake:
        def __init__(self, name, **kw):
            self.status = None

        def connect(self):
            log.append("connect")

        def send_event(self, *a):
            log.append("event")

        def land_safely(self):
            log.append("land")

        def close(self):
            log.append("close")

    monkeypatch.setattr(api, "Drone", Fake)

    def boom(d):
        raise ValueError("beginner bug")

    assert api.run_mission(boom) == 1 and log[-2:] == ["land", "close"]

    log.clear()
    assert api.run_mission(lambda d: (_ for _ in ()).throw(MissionAbort("x"))) == 1 and log[-2:] == ["land", "close"]

    log.clear()
    assert api.run_mission(lambda d: (_ for _ in ()).throw(ManualOverride("x"))) == 2 and log[-2:] == ["land", "close"]

    log.clear()
    assert api.run_mission(lambda d: (_ for _ in ()).throw(KeyboardInterrupt())) == 130 and log[-2:] == ["land", "close"]

    log.clear()
    assert api.run_mission(lambda d: None) == 0 and log == ["connect", "event", "land", "close"]


# ----------------------------------------------------------------------------- no mode channel needed
def test_drone_without_a_mode_channel_still_passes_prearm_and_catches_mode_changes(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    d = Drone("drone6", peers=["drone6"], origin=(0.0, 0.0), override=OverrideConfig())
    d.home_z = 0.0
    assert d.mode_channel is None
    now = time.monotonic()
    for i in range(15):
        d._rc_samples.append((now - 1.4 + i * 0.1, tuple(REST)))
    res = d.prearm_report()
    assert res.ok, res.lines
    d.monitor.activate(res.baseline, res.watch, None, "GUIDED", now)
    d._on_state(state_msg())
    d._on_state(state_msg(mode="STABILIZE"))          # the pilot flips the switch: only /state sees it
    assert d.monitor.trigger and d.monitor.trigger.kind == "mode_change"
    d._closing.set()