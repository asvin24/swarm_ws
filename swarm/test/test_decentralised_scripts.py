"""Tests of the scripts in mission/decentralised without ROS or hardware: argument handling, the
mission flow against a fake drone, the "scripts never import scripts" rule, and the pure helpers.

    cd swarm_ws/swarm && python3 -m pytest test/test_decentralised_scripts.py -v
"""
import ast
import importlib.util
import os
import py_compile
import sys
from types import SimpleNamespace

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.normpath(os.path.join(HERE, "..", "..", "mission", "decentralised"))

pytestmark = pytest.mark.skipif(not os.path.isdir(SCRIPTS), reason="mission/decentralised not found")


def load(name):
    spec = importlib.util.spec_from_file_location(f"dec_{name}", os.path.join(SCRIPTS, f"{name}.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def script_files():
    return sorted(f for f in os.listdir(SCRIPTS) if f.endswith(".py"))


# ----------------------------------------------------------------------------- structure rules
@pytest.mark.parametrize("fname", script_files())
def test_script_compiles(fname, tmp_path):
    py_compile.compile(os.path.join(SCRIPTS, fname), cfile=str(tmp_path / "x.pyc"), doraise=True)


def test_scripts_never_import_other_scripts():
    stems = {f[:-3] for f in script_files()} - {"explore_lib"}      # shared library, not a script
    legacy = {f[:-3] for f in os.listdir(os.path.join(SCRIPTS, "..")) if f.endswith(".py")}
    for fname in script_files():
        tree = ast.parse(open(os.path.join(SCRIPTS, fname)).read())
        for node in ast.walk(tree):
            mods = []
            if isinstance(node, ast.Import):
                mods = [a.name for a in node.names]
            elif isinstance(node, ast.ImportFrom) and node.module:
                mods = [node.module]
            for m in mods:
                top = m.split(".")[0]
                assert top not in stems | legacy, f"{fname} imports the script/module {m}"
                if top == "swarm":
                    assert m == "swarm.drone_api_new", f"{fname} imports {m}; only swarm.drone_api_new is allowed"


# ----------------------------------------------------------------------------- takeoff_land
class FakeDrone:
    def __init__(self):
        self.calls = []

    def wait_for_peers(self, *a, **k):
        self.calls.append("wait_for_peers")

    def takeoff(self, alt, *a, **k):
        self.calls.append(("takeoff", alt))
        return True

    def wait(self, s):
        self.calls.append(("wait", s))

    def get_pos(self):
        return (1.0, 2.0, 1.5)


def load_mission(monkeypatch, name, argv):
    """Load a mission script as if started with `argv` (missions parse their arguments at import)."""
    monkeypatch.setattr(sys, "argv", [f"{name}.py"] + argv)
    return load(name)


def test_takeoff_land_defaults_and_flow(monkeypatch):
    mod = load_mission(monkeypatch, "takeoff_land", ["--num-drones", "1"])
    assert mod.args.id == 0 and mod.args.no_rc is False
    d = FakeDrone()
    mod.mission(d)
    assert d.calls == ["wait_for_peers", ("takeoff", 1.0), ("wait", 10.0)]


def test_takeoff_land_own_arguments(monkeypatch):
    mod = load_mission(monkeypatch, "takeoff_land",
                       ["--id", "1", "--num-drones", "3", "--alt", "4", "--hover", "3"])
    d = FakeDrone()
    mod.mission(d)
    assert d.calls == ["wait_for_peers", ("takeoff", 4.0), ("wait", 3.0)]


@pytest.mark.parametrize("argv", [[], ["--num-drones", "1", "--alt", "0"], ["--num-drones", "1", "--hover", "-1"]])
def test_takeoff_land_rejects_bad_arguments(monkeypatch, argv):
    with pytest.raises(SystemExit) as e:
        load_mission(monkeypatch, "takeoff_land", argv)
    assert e.value.code not in (0, None)


# ----------------------------------------------------------------------------- run_mission arguments
def captured_drone(monkeypatch, argv):
    """What run_mission(mission, args) passes to Drone(...), without creating one."""
    from swarm import drone_api_new as api
    seen = {}

    class Created(Exception):
        pass

    def fake_drone(name, **kw):
        seen.update(kw, name=name)
        raise Created

    monkeypatch.setattr(api, "Drone", fake_drone)
    with pytest.raises(Created):
        api.run_mission(lambda drone: None, api.mission_parser().parse_args(argv))
    return seen


def test_run_mission_places_a_sim_drone_from_the_launch_layout(monkeypatch, tmp_path):
    from swarm import drone_api_new as api
    layout = tmp_path / "layout.json"
    layout.write_text('{"y_spacing": 2.5, "num_drones": 3}')
    monkeypatch.setattr(api, "SIM_LAYOUT_FILE", str(layout))
    monkeypatch.delenv("SWARM_REAL_HW", raising=False)
    kw = captured_drone(monkeypatch, ["--id", "1", "--num-drones", "3"])
    assert kw["name"] == "drone1" and kw["peers"] == ["drone0", "drone1", "drone2"]
    assert kw["origin"] == (0.0, 2.5)
    assert "override" not in kw                  # RC stays watched by default


def test_run_mission_places_a_real_drone_from_the_gps_datum(monkeypatch):
    from swarm import drone_api_new as api
    monkeypatch.setenv("SWARM_REAL_HW", "1")
    monkeypatch.setattr(api, "_swarm_yaml", lambda: {"real": {"datum": [12.9716, 77.5946]}})
    kw = captured_drone(monkeypatch, ["--num-drones", "2"])
    assert kw["origin"] == "gps" and kw["datum"] == (12.9716, 77.5946)


def test_run_mission_refuses_a_real_drone_without_a_datum(monkeypatch):
    from swarm import drone_api_new as api
    monkeypatch.setenv("SWARM_REAL_HW", "1")
    monkeypatch.setattr(api, "_swarm_yaml", lambda: {"real": {"datum": ["SET_ME_LAT", "SET_ME_LON"]}})
    with pytest.raises(SystemExit):
        api.run_mission(lambda drone: None, api.mission_parser().parse_args(["--num-drones", "1"]))


def test_run_mission_no_rc_option(monkeypatch):
    monkeypatch.delenv("SWARM_REAL_HW", raising=False)
    assert captured_drone(monkeypatch, ["--num-drones", "1", "--no-rc"])["override"].rc_required is False


def test_run_mission_rejects_an_id_outside_the_swarm():
    from swarm import drone_api_new as api
    with pytest.raises(SystemExit):
        api.run_mission(lambda drone: None, api.mission_parser().parse_args(["--id", "2", "--num-drones", "2"]))


# ----------------------------------------------------------------------------- rc_inject
def test_rc_inject_rest_values():
    mod = load("rc_inject")
    v5 = mod.rest_values(5, 3)               # SITL default: ch5 IS the mode switch
    assert v5[:4] == [1500, 1500, 1000, 1500] and v5[4] == 1425 and v5[5:] == [1500] * 5
    v6 = mod.rest_values(6, 3)               # real setup: ch5 arm switch low, ch6 mode switch
    assert v6[4] == 1000 and v6[5] == 1425 and len(v6) == 10


def test_rc_inject_mode_positions_match_the_watchdog_buckets():
    from swarm.drone_api_new import mode_switch_bucket
    mod = load("rc_inject")
    assert [mode_switch_bucket(p) for p in mod.MODE_PWM] == [0, 1, 2, 3, 4, 5]


def test_rc_inject_rest_passes_the_prearm_check():
    """The virtual transmitter at rest must be accepted by the real pre-arm check."""
    from swarm.drone_api_new import OverrideConfig, OverrideMonitor
    mod = load("rc_inject")
    rest = tuple(mod.rest_values(5, 3))
    samples = [(100.0 + i / 10, rest) for i in range(15)]
    res = OverrideMonitor(OverrideConfig()).prearm_check(samples, 5, samples[-1][0] + 0.05)
    assert res.ok, res.lines


# ----------------------------------------------------------------------------- peer_monitor
def test_rate_meter():
    mod = load("peer_monitor")
    m = mod.RateMeter(window=2.0)
    for i in range(20):
        m.tick(10.0 + i * 0.1)               # 10 Hz for 2 s
    assert abs(m.rate(11.95) - 10.0) < 1.0
    assert m.rate(20.0) == 0.0               # nothing in the window any more


def test_render_shows_peers_age_and_staleness(capsys):
    import collections
    from swarm.drone_api_new import PeerTable
    mod = load("peer_monitor")
    table = PeerTable()
    msg = SimpleNamespace(drone_id="drone0", seq=1, x=0.0, y=0.0, z=0.0, height=1.0, vx=0, vy=0, yaw=0,
                          pose_valid=True, armed=True, mode="GUIDED", status=3)
    table.update(msg, 100.0)
    meters = collections.defaultdict(mod.RateMeter)
    mod.render(["drone0", "drone1"], table, meters, {"drone0": (True, 3.0, 4.0)}, ["12:00:00 drone0: READY "], 100.2)
    out = capsys.readouterr().out
    assert "drone0" in out and "FLYING" in out and "(3.0, 4.0)" in out and "never heard" in out and "STALE" not in out
    mod.render(["drone0"], table, meters, {}, [], 105.0)
    assert "STALE" in capsys.readouterr().out