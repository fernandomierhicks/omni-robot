"""A Fast DDS profile for the main PC's ROS processes that talk to the robot computer (Dec 15).

    python3 dds_peers.py ROBOT_ADDR [--domain 0] [--ids 60] [--local-ids 30] [--pc-addr auto] > peers.xml
    FASTRTPS_DEFAULT_PROFILES_FILE=peers.xml ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT <ros process>

Two things found on the real robot, Dec 15:

- **Every participant on the robot.** ROS_STATIC_PEERS=<robot> alone reaches only participant ids 0-3 (Fast DDS's UDP
  maxInitialPeersRange, default 4); the robot step starts ~20 processes, so the later ones (mission_node, host_agent,
  the SLAM arbiter) never discovered the PC. This lists each id's discovery port (7400 + 250 * domain + 10 + 2 * id)
  on the robot, and on 127.0.0.1 for the PC's own processes. The robot keeps LOCALHOST discovery: it answers the PC
  that contacted it.
- **Only the PC's LAN address.** In WSL's mirrored networking the PC's participants also advertised 10.255.255.254
  (WSL's loopback0), and the robot sent every message to it as well as to the PC: the same 1.7 MB/s twice over its
  Wi-Fi, one copy to the router's default route. The UDP transport is limited to the PC's address on the robot's
  network (--pc-addr; auto: the source address of the route to the robot) and 127.0.0.1; shared memory stays for the
  PC's own processes.
"""
import argparse
import subprocess


def pc_address(robot: str) -> str:
    """This computer's address on the way to the robot (`ip route get`)."""
    out = subprocess.run(["ip", "-4", "route", "get", robot], capture_output=True, text=True, timeout=3).stdout.split()
    return out[out.index("src") + 1]


def profile(robot: str, domain: int = 0, ids: int = 60, local_ids: int = 30, pc_addr: str | None = None) -> str:
    base = 7400 + 250 * domain + 10
    loc = lambda a, i: f"          <locator><udpv4><address>{a}</address><port>{base + 2 * i}</port></udpv4></locator>"  # noqa: E731
    rows = [loc(robot, i) for i in range(ids)] + [loc("127.0.0.1", i) for i in range(local_ids)]
    transports, use = "", ""
    if pc_addr:
        transports = ('  <transport_descriptors>\n'
                      '    <transport_descriptor>\n      <transport_id>omni_udp</transport_id>\n      <type>UDPv4</type>\n'
                      f'      <interfaceWhiteList><address>{pc_addr}</address><address>127.0.0.1</address></interfaceWhiteList>\n'
                      '    </transport_descriptor>\n'
                      '    <transport_descriptor>\n      <transport_id>omni_shm</transport_id>\n      <type>SHM</type>\n'
                      '    </transport_descriptor>\n  </transport_descriptors>\n')
        use = ('      <userTransports><transport_id>omni_udp</transport_id><transport_id>omni_shm</transport_id></userTransports>\n'
               '      <useBuiltinTransports>false</useBuiltinTransports>\n')
    return ('<?xml version="1.0" encoding="UTF-8"?>\n'
            '<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">\n' + transports +
            '  <participant profile_name="omni_pc_peers" is_default_profile="true">\n'
            '    <rtps>\n' + use + '      <builtin>\n        <initialPeersList>\n'
            + "\n".join(rows) +
            '\n        </initialPeersList>\n      </builtin>\n    </rtps>\n  </participant>\n</profiles>\n')


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("robot")
    ap.add_argument("--domain", type=int, default=0)
    ap.add_argument("--ids", type=int, default=60)
    ap.add_argument("--local-ids", type=int, default=30)
    ap.add_argument("--pc-addr", default="auto", help="this PC's address toward the robot; auto: from the route; "
                                                     "none: every interface (Fast DDS's default)")
    a = ap.parse_args()
    pc = None if a.pc_addr == "none" else pc_address(a.robot) if a.pc_addr == "auto" else a.pc_addr
    print(profile(a.robot, a.domain, a.ids, a.local_ids, pc), end="")
