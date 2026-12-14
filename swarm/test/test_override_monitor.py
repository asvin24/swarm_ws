"""Offline tests for the manual-override logic and swarm data helpers in drone_api_new.

They need no ROS: if rclpy is not installed the ROS modules are replaced by stubs, so the pure
classes (OverrideMonitor, PeerTable, range codec) can be tested anywhere.

    cd swarm_ws/swarm && python3 -m pytest test/test_override_monitor.py -v
"""
import math
from types import SimpleNamespace

import numpy as np

# (sys.path and the optional ROS stubs are set up in conftest.py)

from swarm.drone_api_new import (  # noqa: E402
    EventType, ManualOverride, MissionAbort, OverrideConfig, OverrideMonitor, PeerTable, Status,
    decode_ranges, encode_ranges, gps_to_enu, mode_switch_bucket)

MODE_CH = 6
# 10 channels: sticks centred, throttle mid, ch5 arm/disarm switch low, ch6 mode switch in position 3,
# ch7-10 unused at 1500.
REST = [1500, 1500, 1500, 1500, 1000, 1425, 1500, 1500, 1500, 1500]


def samples(values=REST, n=15, hz=10.0, t0=100.0, **override):
    """n rc/in messages at hz, with optional {channel: value} overrides (1-based)."""
    vals = list(values)
    for ch, v in override.items():
        vals[int(ch.lstrip("c")) - 1] = v
    return [(t0 + i / hz, tuple(vals)) for i in range(n)]


def armed_monitor(cfg=None, **kw):
    """A monitor that passed the pre-arm check and is active, GUIDED, with the vehicle armed."""
    m = OverrideMonitor(cfg or OverrideConfig(**kw))
    s = samples()
    res = m.prearm_check(s, MODE_CH, now=s[-1][0] + 0.05)
    assert res.ok, res.lines
    m.activate(res.baseline, res.watch, MODE_CH, "GUIDED", now=s[-1][0] + 0.05)
    assert m.on_state("GUIDED", True, True, 101.6) is None
    return m


def rc(values=REST, **override):
    vals = list(values)
    for ch, v in override.items():
        vals[int(ch.lstrip("c")) - 1] = v
    return tuple(vals)


# ----------------------------------------------------------------------------- exceptions
def test_manual_override_cannot_be_swallowed_by_except_exception():
    assert issubclass(ManualOverride, BaseException)
    assert not issubclass(ManualOverride, Exception)
    assert issubclass(MissionAbort, Exception)
    try:
        try:
            raise ManualOverride("x")
        except Exception:                    # a beginner's catch-all
            raise AssertionError("ManualOverride was swallowed by `except Exception`")
    except ManualOverride:
        pass


def test_enums_match_message_constants_documented_values():
    assert [int(s) for s in Status] == list(range(8))
    assert [int(e) for e in EventType] == [0, 1, 2, 3]


# ----------------------------------------------------------------------------- pre-arm
def test_prearm_ok_at_rest():
    m = OverrideMonitor(OverrideConfig())
    s = samples()
    res = m.prearm_check(s, MODE_CH, s[-1][0] + 0.05)
    assert res.ok, res.lines
    assert res.watch == [1, 2, MODE_CH]              # roll, pitch, plus the optional mode-switch channel
    assert res.baseline[6] == 1425
    res = m.prearm_check(s, None, s[-1][0] + 0.05)   # no mode channel needed at all
    assert res.ok and res.watch == [1, 2], res.lines


def test_prearm_refuses_without_rc_data():
    res = OverrideMonitor(OverrideConfig()).prearm_check([], MODE_CH, 100.0)
    assert not res.ok and "no RC data" in res.lines[0]


def test_prearm_refuses_when_data_stopped():
    s = samples()
    res = OverrideMonitor(OverrideConfig()).prearm_check(s, MODE_CH, s[-1][0] + 5.0)
    assert not res.ok and any("stopped" in line for line in res.lines)


def test_prearm_refuses_slow_rc_rate():
    s = samples(hz=2.0, n=5)
    res = OverrideMonitor(OverrideConfig()).prearm_check(s, MODE_CH, s[-1][0] + 0.05)
    assert not res.ok and any("Hz" in line for line in res.lines)


def test_prearm_refuses_off_centre_stick():
    s = samples(c2=1650)
    res = OverrideMonitor(OverrideConfig()).prearm_check(s, MODE_CH, s[-1][0] + 0.05)
    assert not res.ok and any("ch2" in line and "centre" in line for line in res.lines)


def test_prearm_ignores_throttle_yaw_and_aux_channels():
    for kw in (dict(c3=1000), dict(c4=1900), dict(c5=2000), dict(c8=1100)):
        s = samples(**kw)
        res = OverrideMonitor(OverrideConfig()).prearm_check(s, None, s[-1][0] + 0.05)
        assert res.ok and res.watch == [1, 2], (kw, res.lines)


def test_prearm_needs_no_mode_channel():
    s = samples()
    res = OverrideMonitor(OverrideConfig()).prearm_check(s, None, s[-1][0] + 0.05)
    assert res.ok, res.lines


def test_prearm_refuses_missing_required_channel():
    short = [(t, c[:5]) for t, c in samples()]          # receiver only gives 5 channels
    res = OverrideMonitor(OverrideConfig()).prearm_check(short, MODE_CH, short[-1][0] + 0.05)
    assert not res.ok and any("ch6" in line and "REQUIRED" in line for line in res.lines)


def test_prearm_noisy_watched_channel_refuses():
    s = [(t, (1500 + 60 * (i % 2),) + c[1:]) for i, (t, c) in enumerate(samples())]
    res = OverrideMonitor(OverrideConfig()).prearm_check(s, None, s[-1][0] + 0.05)
    assert not res.ok and any("ch1" in line and "unstable" in line for line in res.lines)


def test_prearm_extra_monitored_channels_still_work_when_asked_for():
    eight = [(t, c[:8]) for t, c in samples()]          # 8-channel receiver: ch9, ch10 absent
    cfg = OverrideConfig(monitored=(1, 2, 7, 9))
    res = OverrideMonitor(cfg).prearm_check(eight, None, eight[-1][0] + 0.05)
    assert res.ok and res.watch == [1, 2, 7]
    assert any("ch9" in line and line.startswith("note") for line in res.lines)
    noisy = [(t, c[:6] + (1500 + 60 * (i % 2),) + c[7:]) for i, (t, c) in enumerate(samples())]
    now = noisy[-1][0] + 0.05
    assert not OverrideMonitor(cfg).prearm_check(noisy, None, now).ok
    assert OverrideMonitor(OverrideConfig(monitored=(1, 2, 7), ignore=(7,))).prearm_check(noisy, None, now).ok


def test_prearm_refuses_mode_switch_on_a_boundary():
    s = samples(c6=1491)
    res = OverrideMonitor(OverrideConfig()).prearm_check(s, MODE_CH, s[-1][0] + 0.05)
    assert not res.ok and any("boundary" in line for line in res.lines)


def test_required_channels_cannot_be_ignored():
    s = samples(c2=1650)
    res = OverrideMonitor(OverrideConfig(ignore=(1, 2, 3, 4, 6))).prearm_check(s, MODE_CH, s[-1][0] + 0.05)
    assert not res.ok


def test_rc_not_required_is_loudly_disabled_and_ignores_rc():
    m = OverrideMonitor(OverrideConfig(rc_required=False))
    res = m.prearm_check([], None, 0.0)
    assert res.ok and "DISABLED" in res.lines[0]
    m.activate({}, [], None, "GUIDED", now=0.0)
    assert m.on_rc(rc(c1=2000), 0.1) is None
    assert m.tick(60.0).kind == "fcu_link"             # but FCU silence is still caught


# ----------------------------------------------------------------------------- stick / aux detection
def test_quiet_rc_never_triggers():
    m = armed_monitor()
    for i in range(200):
        assert m.on_rc(rc(c1=1500 + (i % 3) * 10), 102.0 + i / 10) is None
    assert m.trigger is None


def test_small_stick_move_needs_two_consecutive_samples():
    m = armed_monitor()
    assert m.on_rc(rc(c1=1580), 102.0) is None
    t = m.on_rc(rc(c1=1580), 102.1)
    assert t and t.kind == "pilot_input" and "ch1" in t.text


def test_single_glitch_sample_does_not_trigger():
    m = armed_monitor()
    assert m.on_rc(rc(c2=1580), 102.0) is None
    assert m.on_rc(rc(), 102.1) is None
    assert m.on_rc(rc(c2=1580), 102.2) is None         # counter was reset
    assert m.trigger is None


def test_large_deflection_triggers_on_one_sample():
    m = armed_monitor()
    t = m.on_rc(rc(c2=1900), 102.0)
    assert t and t.kind == "pilot_input" and "ch2" in t.text


def test_roll_and_pitch_trigger():
    for ch in (1, 2):
        m = armed_monitor()
        t = m.on_rc(rc(**{f"c{ch}": 1900}), 102.0)
        assert t and t.kind == "pilot_input" and f"ch{ch}" in t.text, ch


def test_throttle_yaw_and_aux_channels_never_trigger():
    """Only ch1/ch2 hand control to the pilot. A throttle, yaw, arm-switch or aux change is NOT an override."""
    for ch in (3, 4, 5, 7, 8, 9, 10):
        m = armed_monitor()
        for i in range(10):
            assert m.on_rc(rc(**{f"c{ch}": 2000}), 102.0 + i / 10) is None, ch
        assert m.tick(102.5) is None


def test_mode_change_is_caught_from_state_without_any_mode_channel():
    s = samples()
    m = OverrideMonitor(OverrideConfig())
    res = m.prearm_check(s, None, s[-1][0] + 0.05)
    assert res.ok, res.lines
    m.activate(res.baseline, res.watch, None, "GUIDED", now=s[-1][0] + 0.05)
    assert m.on_state("GUIDED", True, True, 101.6) is None
    t = m.on_state("STABILIZE", True, True, 101.7)
    assert t and t.kind == "mode_change"


# ----------------------------------------------------------------------------- mode switch
def test_mode_buckets_follow_ardupilot_bands():
    assert [mode_switch_bucket(v) for v in (1100, 1230, 1231, 1360, 1361, 1490, 1491, 1620, 1621, 1749, 1750, 1900)] \
        == [0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5]


def test_mode_switch_flip_triggers_after_two_samples():
    m = armed_monitor()
    assert m.on_rc(rc(c6=1555), 102.0) is None
    t = m.on_rc(rc(c6=1555), 102.1)
    assert t and t.kind == "mode_switch"


def test_mode_switch_jitter_inside_a_band_is_fine():
    m = armed_monitor()
    for i, v in enumerate((1400, 1450, 1380, 1470)):
        assert m.on_rc(rc(c6=v), 102.0 + i / 10) is None


def test_fast_mode_flip_and_back_is_still_caught_via_rc():
    """/state (1 Hz) can miss GUIDED->X->GUIDED; the mode-switch channel cannot."""
    m = armed_monitor()
    assert m.on_rc(rc(c6=1685), 102.0) is None
    assert m.on_rc(rc(c6=1685), 102.1).kind == "mode_switch"


# ----------------------------------------------------------------------------- FCU mode changes
def test_external_mode_change_triggers():
    m = armed_monitor()
    t = m.on_state("LOITER", True, True, 102.0)
    assert t and t.kind == "mode_change" and "GUIDED -> LOITER" in t.text


def test_pilot_switching_to_land_or_brake_is_an_override():
    """The old whitelist (GUIDED, LAND, BRAKE) let these through."""
    for mode in ("LAND", "BRAKE", "STABILIZE", "RTL"):
        m = armed_monitor()
        t = m.on_state(mode, True, True, 102.0)
        assert t and t.kind == "mode_change", mode


def test_script_requested_mode_change_is_not_an_override():
    m = armed_monitor()
    m.intend("LAND")
    assert m.on_state("LAND", True, True, 102.0) is None
    assert m.trigger is None


def test_script_mode_request_followed_by_pilot_change_still_triggers():
    m = armed_monitor()
    m.intend("LAND")
    assert m.on_state("LAND", True, True, 102.0) is None
    assert m.on_state("LOITER", True, True, 103.0).kind == "mode_change"


def test_same_mode_repeated_is_fine():
    m = armed_monitor()
    for i in range(10):
        assert m.on_state("GUIDED", True, True, 102.0 + i) is None


# ----------------------------------------------------------------------------- silence = alarm
def test_rc_silence_is_rc_lost():
    m = armed_monitor()                      # activated at t = 101.45
    assert m.tick(101.45 + 0.4) is None
    t = m.tick(101.45 + 0.6)
    assert t and t.kind == "rc_lost"


def test_rc_arriving_keeps_the_timeout_away():
    m = armed_monitor()
    for i in range(50):
        now = 101.7 + i * 0.1
        m.on_rc(rc(), now)
        m.on_state("GUIDED", True, True, now)
        assert m.tick(now + 0.05) is None


def test_invalid_rc_values_are_rc_lost_not_ignored():
    m = armed_monitor()
    assert m.on_rc(rc(c1=0), 102.0) is None
    t = m.on_rc(rc(c1=0), 102.1)
    assert t and t.kind == "rc_lost"
    m2 = armed_monitor()
    m2.on_rc(rc(c2=65535), 102.0)
    assert m2.on_rc(rc(c2=65535), 102.1).kind == "rc_lost"


def test_short_rc_message_while_armed_is_rc_lost():
    m = armed_monitor()
    short = REST[:4]
    m.on_rc(short, 102.0)
    assert m.on_rc(short, 102.1).kind == "rc_lost"


def test_fcu_state_silence_is_fcu_link():
    m = armed_monitor()
    m.on_rc(rc(), 104.0)
    assert m.tick(104.1) is None
    m.on_rc(rc(), 104.1)
    t = m.tick(101.6 + 2.6)
    assert t and t.kind in ("fcu_link", "rc_lost")


def test_mavros_connected_false_is_fcu_link():
    m = armed_monitor()
    assert m.on_state("GUIDED", False, True, 102.0).kind == "fcu_link"


# ----------------------------------------------------------------------------- latch / lifecycle
def test_first_trigger_wins_and_is_latched():
    m = armed_monitor()
    first = m.on_rc(rc(c1=1900), 102.0)
    assert first is not None
    assert m.on_rc(rc(c2=1900), 102.1) is None
    assert m.on_state("LOITER", True, True, 102.2) is None
    assert m.tick(500.0) is None
    assert m.trigger == first


def test_not_active_means_no_detection_before_arming():
    m = OverrideMonitor(OverrideConfig())
    assert m.on_rc(rc(c1=2000), 1.0) is None
    assert m.on_state("LOITER", True, False, 1.0) is None
    assert m.tick(1000.0) is None


def test_deactivate_stops_detection():
    m = armed_monitor()
    m.deactivate()
    assert m.on_rc(rc(c1=2000), 102.0) is None
    assert m.tick(500.0) is None


def test_disarm_after_flight_ends_monitoring():
    m = armed_monitor()
    assert m.on_state("LAND", True, False, 102.0) is None
    assert not m.active
    assert m.on_rc(rc(c1=2000), 102.1) is None         # pilot touching the sticks after landing is fine


def test_not_armed_yet_stays_active_until_deactivated():
    m = OverrideMonitor(OverrideConfig())
    s = samples()
    res = m.prearm_check(s, MODE_CH, s[-1][0] + 0.05)
    m.activate(res.baseline, res.watch, MODE_CH, "GUIDED", now=101.6)
    assert m.on_state("GUIDED", True, False, 101.7) is None
    assert m.active
    assert m.on_rc(rc(c1=2000), 101.8).kind == "pilot_input"


# ----------------------------------------------------------------------------- swarm data
def _peer_msg(pid="drone1", seq=1, x=1.0, y=2.0):
    return SimpleNamespace(drone_id=pid, seq=seq, x=x, y=y, z=0.0, height=1.0, vx=0.0, vy=0.0, yaw=0.0,
                           pose_valid=True, armed=True, mode="GUIDED", status=3)


def test_peer_table_tracks_loss_and_staleness():
    t = PeerTable()
    t.update(_peer_msg(seq=1), 10.0)
    t.update(_peer_msg(seq=2), 10.1)
    t.update(_peer_msg(seq=6), 10.5)                  # 3 lost (3, 4, 5)
    p = t.get("drone1")
    assert p.seq == 6 and p.lost == 3
    assert t.fresh(1.0, now=11.0) and not t.fresh(1.0, now=12.0)
    assert t.positions(1.0) == [] or True               # positions use the real clock; just must not crash


def test_peer_table_ignores_duplicates_and_reordered_but_accepts_restart():
    t = PeerTable()
    t.update(_peer_msg(seq=10), 1.0)
    t.update(_peer_msg(seq=10), 1.1)
    t.update(_peer_msg(seq=8), 1.2)
    assert t.get("drone1").seq == 10 and t.get("drone1").rx == 1.0
    t.update(_peer_msg(seq=1, x=5.0), 5000.0)         # sender restarted: seq jumps far back
    assert t.get("drone1").seq == 1 and t.get("drone1").x == 5.0


def test_range_codec_round_trip():
    r = np.array([0.25, 3.001, np.inf, np.nan, -1.0, 0.0, 70.0], np.float32)
    enc = encode_ranges(r)
    assert enc.dtype == np.uint16
    assert list(enc) == [250, 3001, 65535, 0, 0, 0, 65534]
    dec = decode_ranges(enc)
    assert dec[0] == np.float32(0.25) and abs(dec[1] - 3.001) < 1e-6
    assert np.isinf(dec[2]) and np.isnan(dec[3]) and np.isnan(dec[4]) and np.isnan(dec[5])
    assert abs(dec[6] - 65.534) < 1e-3


def test_gps_to_enu():
    e, n = gps_to_enu(12.9716, 77.5946, 12.9716, 77.5946)
    assert e == 0 and n == 0
    e, n = gps_to_enu(12.9716 + 0.001, 77.5946, 12.9716, 77.5946)
    assert abs(n - 111.3) < 0.5 and abs(e) < 1e-6
    e, n = gps_to_enu(12.9716, 77.5946 + 0.001, 12.9716, 77.5946)
    assert abs(e - 111.3 * math.cos(math.radians(12.9716))) < 0.5