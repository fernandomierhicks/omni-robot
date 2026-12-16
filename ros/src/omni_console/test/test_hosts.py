"""Each computer's load and modules (hosts.py) and SLAM's move to the PC (Dec 5): ROS-free."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from omni_console.hosts import (HostMonitor, cpu_times, fresh_hosts, match_module, proc_jiffies,  # noqa: E402
                                verdict)
from omni_console.missions import Console  # noqa: E402
from omni_console.slam import ROBOT_MAP_TOPIC, pc_slam_request, standby_params  # noqa: E402


def test_modules_are_found_by_their_command_lines():
    assert match_module("/opt/ros/jazzy/lib/slam_toolbox/localization_slam_toolbox_node --ros-args "
                        "-r __ns:=/offload")[0] == "slam_pc"
    assert match_module("/opt/ros/jazzy/lib/slam_toolbox/async_slam_toolbox_node --ros-args")[0] == "slam"
    assert match_module("/home/x/omni_ws/install/omni_cpp/lib/omni_cpp/mode_manager --ros-args")[0] == "mode_manager"
    assert match_module("/opt/ros/jazzy/lib/nav2_controller/controller_server")[0] == "nav2"
    assert match_module("/home/x/ov_ws/install/ov_msckf/lib/ov_msckf/run_subscribe_msckf --ros-args")[0] == "vio"
    assert match_module("/home/x/omni_ws/install/omni_vio/lib/omni_vio/vio_monitor --ros-args")[0] == "vio"
    assert match_module("/home/x/omni_ws/install/omni_vio/lib/omni_vio/vio_view --ros-args")[0] == "vio"
    assert match_module("/opt/ros/jazzy/lib/rclcpp_components/component_container_isolated --ros-args "
                        "-r __node:=nav2_container -r __ns:=/")[0] == "nav2"
    assert match_module("python3 /x/lib/omni_console/mission_node")[0] == "console"
    assert match_module("bash") is None


def test_cpu_from_proc():
    t = cpu_times("cpu  100 0 100 700 100 0 0 0 0 0\ncpu0 50 0 50 350 50 0 0\nintr 1 2\n")
    assert t["cpu"] == (200, 1000) and t["cpu0"] == (100, 500)
    assert proc_jiffies("123 (my (odd) name) S 1 2 3 4 5 6 7 8 9 10 40 2 0 0") == 42


def test_monitor_reports_cores_and_module_cpu(tmp_path):
    (tmp_path / "meminfo").write_text("MemTotal: 1000 kB\nMemAvailable: 250 kB\n")
    p = tmp_path / "42"
    p.mkdir()
    (p / "cmdline").write_bytes(b"/lib/omni_cpp/mode_manager\0--ros-args\0")
    t = [0.0]
    m = HostMonitor("robot", "pi", proc=tmp_path, clock=lambda: t[0])
    m.hz = 100

    def at(time_s, cpu, core0, core1, jiffies):
        t[0] = time_s
        (tmp_path / "stat").write_text(f"cpu {cpu[0]} 0 0 {cpu[1]} 0\ncpu0 {core0[0]} 0 0 {core0[1]} 0\n"
                                       f"cpu1 {core1[0]} 0 0 {core1[1]} 0\n")
        (p / "stat").write_text(f"42 (mode_manager) S 1 2 3 4 5 6 7 8 9 10 {jiffies} 0 0 0")
        return m.report()

    r = at(0.0, (0, 0), (0, 0), (0, 0), 0)
    assert r["cpu_pct"] is None and r["mem_used_pct"] == 75
    r = at(1.0, (120, 80), (95, 5), (25, 75), 30)             # 1 s: core0 95 %, core1 25 %, the node 30 % of a core
    assert r["cpu_pct"] == 60.0 and r["cores"] == [95.0, 25.0]
    assert r["modules"] == [dict(id="mode_manager", label="Mode manager", procs=1, cpu_pct=30.0)]
    v = verdict(r)
    assert v["state"] == "busy" and "core at 95%" in v["text"] and v["slack_pct"] == 40


def test_verdicts_and_freshness():
    assert verdict(dict(cpu_pct=30.0, cores=[40.0, 20.0]))["state"] == "ok"
    assert verdict(dict(cpu_pct=90.0, cores=[90.0, 90.0]))["state"] == "busy"
    assert verdict(dict(cpu_pct=97.0, cores=[99.0, 95.0]))["state"] == "over"
    assert verdict(dict(cpu_pct=None))["state"] == "na"
    reps = {"pi/robot": dict(host="pi", role="robot", cpu_pct=10.0, cores=[10.0]),
            "pc/pc": dict(host="pc", role="pc", cpu_pct=5.0, cores=[5.0])}
    f = fresh_hosts(reps, {"pi/robot": 9.0, "pc/pc": 5.0}, 10.0)
    assert list(f) == ["pi/robot"] and f["pi/robot"]["keeps_up"]["state"] == "ok"


def test_standby_params_keep_matching_without_map_odom():
    yaml = pytest.importorskip("yaml")
    text = ("slam_toolbox:\n  ros__parameters:\n    mode: localization\n    transform_publish_period: 0.05\n"
            "    map_file_name: /m/home\n")
    p = yaml.safe_load(standby_params(text))["slam_toolbox"]["ros__parameters"]
    assert p["transform_publish_period"] == 0.0 and p["map_name"] == ROBOT_MAP_TOPIC
    assert p["mode"] == "localization" and p["map_file_name"] == "/m/home"


def test_pc_request():
    assert pc_slam_request(False) == {"slam": {"on": False}}
    r = pc_slam_request(True, "localization", "home_loc", (1.0, 2.0, 0.123456), True)["slam"]
    assert r == dict(on=True, mode="localization", map="home_loc", pose=[1.0, 2.0, 0.1235], sim_time=True)
    assert pc_slam_request(True, "mapping", "x", None)["slam"]["map"] is None


def pc_console() -> Console:
    c = Console()
    c.on_robot_mode("TELEOP adult")
    c.set_slam(mode="localization", managed=True, map="home_loc", maps=["home_loc"])
    return c


def test_slam_moves_to_the_pc_where_the_robot_is_and_back():
    c = pc_console()
    r = c.command("slam_host", {"host": "pc"})
    assert not r.ok and "pc_agent.sh" in r.message                 # no PC heard from
    c.hosts = {"pc/pc": dict(host="pc", role="pc")}
    c.pose = ("map", 1.0, 2.0, 0.5)
    r = c.command("slam_host", {"host": "pc"})
    assert r.ok, r.message
    assert ("slam_start", "localization", "home_loc", [1.0, 2.0, 0.5], "pc") in r.effects
    assert c.slam["host"] == "pc" and c.slam["busy"]
    assert not c.command("slam_host", {"host": "robot"}).ok              # still starting
    c.set_slam(mode="localization", busy=False)
    r = c.command("slam_host", {"host": "robot"})
    assert r.ok and r.effects[-1][-1] == "robot"
    assert c.command("slam_host", {"host": "robot"}).ok                  # already there: nothing to do
    assert not c.command("slam_host", {"host": "mars"}).ok


def test_a_map_being_made_isnt_lost_by_moving_slam():
    c = pc_console()
    c.hosts = {"pc/pc": dict(host="pc", role="pc")}
    c.set_slam(mode="mapping", map=None)
    r = c.command("slam_host", {"host": "pc"})
    assert not r.ok and "map is being made" in r.message
    r = c.command("slam_host", {"host": "pc", "restart": True})
    assert r.ok and ("slam_start", "mapping", None, None, "pc") in r.effects


# -- Dec 15: the Wi-Fi band (offloading needs both computers on 5 GHz) ------------------------------------------------

IW_5 = """Connected to cc:ab:2c:61:b4:c8 (on wlan0)
	SSID: Minnexico_5ghz
	freq: 5240.0
	signal: -61 dBm
	rx bitrate: 390.0 MBit/s
"""
NETSH_24 = """
There is 1 interface on the system:

    Name                   : Wi-Fi
    State                  : connected
    SSID                   : Minnexico
    BSSID                  : cc:ab:2c:61:b4:c4
    Radio type             : 802.11n
    Band                   : 2.4 GHz
    Channel                : 1
    Signal                 : 89%
"""


def test_wifi_parsers():
    from omni_console.hosts import parse_iw_link, parse_netsh
    assert parse_iw_link(IW_5) == dict(ssid="Minnexico_5ghz", freq_mhz=5240, signal_dbm=-61, band_ghz=5)
    assert parse_iw_link("Not connected.\n") is None
    assert parse_iw_link(IW_5.replace("5240.0", "2412")) ["band_ghz"] == 2.4
    w = parse_netsh(NETSH_24)
    assert w == dict(ssid="Minnexico", channel=1, band_ghz=2.4, signal_pct=89)
    assert parse_netsh(NETSH_24.replace("    Band                   : 2.4 GHz\n", "").replace(": 1\n", ": 48\n"))["band_ghz"] == 5
    assert parse_netsh(NETSH_24.replace("connected", "disconnected")) is None


def test_wifi_warning_reaches_the_status():
    from omni_console.hosts import wifi_warning
    pc = dict(host="FernandoDesktop", role="pc", cpu_pct=1.0, cores=[1.0], modules=[],
              wifi=dict(ssid="Minnexico", band_ghz=2.4))
    assert "main PC is on 2.4 GHz" in wifi_warning(pc)
    assert wifi_warning({**pc, "wifi": dict(ssid="Minnexico_5ghz", band_ghz=5)}) == ""
    assert wifi_warning({**pc, "wifi": None}) == ""                     # wired or unknown: no warning
    out = fresh_hosts({"pc": pc}, {"pc": 0.0}, 1.0)
    assert "2.4 GHz" in out["pc"]["wifi_warn"] and out["pc"]["wifi"]["band_ghz"] == 2.4


def test_monitor_reads_wifi_every_period():
    calls = []
    t = [0.0]
    m = HostMonitor("robot", "pi", proc="/nonexistent", clock=lambda: t[0],
                    wifi=lambda role: calls.append(role) or dict(band_ghz=5))
    for t[0] in (0.0, 1.0, 5.0, 10.5, 11.0):
        r = m.report()
    assert calls == ["robot", "robot"] and r["wifi"] == dict(band_ghz=5)
