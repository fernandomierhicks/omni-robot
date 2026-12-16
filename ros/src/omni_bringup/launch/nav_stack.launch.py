"""Nav2 and the D435's height map, as one job a computer runs (Dec 15, Fernando: "Nav2 and a height map run on main PC
button, similar to the SLAM one").

On the robot the console runs it (mission_node's nav_cmd, from hardware.launch.py) instead of the robot step's launch,
so it can be stopped while the main PC runs the same job (omni_console host_agent role pc, pc_nav.py) and started again
when the PC stops or goes quiet. Both build it with omni_bringup.stack exactly as hardware.launch.py did: Nav2 composed
in one process with heading_node and the follower, on /scan_filtered, with the height layer when depth is on, and the
height map at the profile's rate (pi: 2 Hz on every 2nd pixel; full: 5 Hz, every pixel).

    ros2 launch omni_bringup nav_stack.launch.py [profile:=pi|full|lean] [depth:=false] [depth_best_effort:=false]

depth_best_effort: the height map takes the depth best effort (the PC's: the frames cross Wi-Fi).
Only one computer may run it: the two Nav2s would share every node name, and each lifecycle manager would drive the
other's nodes too. omni_console's nav_host.py keeps them apart.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch_ros.actions import Node

NAV_SCAN = "/scan_filtered"          # scan_prep's de-skewed scan (hardware.launch.py)


def build(ctx):
    from omni_bringup import stack
    on = lambda k: ctx.launch_configurations[k].lower() in ("1", "true", "yes")   # noqa: E731
    profile = stack.resolved_profile(ctx.launch_configurations["profile"], "robot")
    depth = on("depth")
    stack.SIM_TIME[0] = False                                     # the robot's nodes run on the system clock
    extras = stack.PROFILE_EXTRAS.get(profile, {})
    stack.BOND_TIMEOUT[0] = extras.get("bond_timeout", 4.0)
    nav_text = stack.nav2_text(NAV_SCAN, profile, "height" if depth else None)
    nav_yaml = stack.tmp_yaml(nav_text, "nav2.yaml")
    acts = [LogInfo(msg=f"nav_stack: Nav2 (profile {profile})" + (", the height map" if depth else "")),
            stack.composed(nav_yaml, stack.nav2_components(nav_yaml))]
    if depth:                                                     # design.md 4.11: the fused height map for Nav2
        acts.append(Node(package="omni_arm", executable="height_map", name="height_map", output="screen",
                         parameters=[stack.robot_params(), {"config": "d435", "vx_max": stack.vx_max(nav_text),
                                                            "scan_topic": NAV_SCAN, **extras.get("height_map", {}),
                                                            "depth_best_effort": on("depth_best_effort"),
                                                            "use_sim_time": False}]))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="default", description="stack.py's Nav2 profile (default: pi "
                              "on a Raspberry Pi, else full)"),
        DeclareLaunchArgument("depth", default_value="false", description="the height layer and the height map (the "
                              "D435's depth must be streaming: hardware.launch.py depth:=true)"),
        DeclareLaunchArgument("depth_best_effort", default_value="false", description="the height map's depth best "
                              "effort (across Wi-Fi)"),
        OpaqueFunction(function=build),
    ])
