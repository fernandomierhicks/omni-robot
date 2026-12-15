"""v7 simulation parameters (design.md 25): v6 round 3, plus wheels, pods, rockers and terrain-aware firmware for home
floors. SimParams() is still the v6 robot; the v7 proposal is house.BASES["v7"] / studies/home_floor.V7.

v5 simulation parameters: the v3b compact robot with its firmware limits removed.

v5 (see README.md):
  - limits "physics" (default): no speed, acceleration, jerk or yaw caps beyond what
    the hardware and the floor allow. The wheel-speed ceiling follows the live bus
    voltage (motor back-EMF), acceleration runs at the measured slip-free traction
    limit in each direction, the yaw rate is motor-limited. limits "firmware" restores
    v3b's caps (1.4 m/s, 85% traction table capped at 4.5 m/s^2, 40 m/s^3, 4 rad/s);
  - n_balls: extra balls in the scene, so the funnel can be loaded as a hopper.

v3 changes from v2:
  - N omni wheels (default 4 in an X), on a smaller base, each with the
    vertical compliance of its rubber rollers (so four wheels share load the way
    real ones do) and an optional rocker beam;
  - the whole catch module (funnel, pocket, gate, J-bend, flywheels) pitches on
    one tilt joint: forward to meet the incoming ball, back to set the launch
    elevation. That allows a shallower funnel;
  - stereo cameras on the fixed base instead of the funnel rim.

Round 2 (v3b, the defaults):
  - deck_mode "axle": the deck sits in the plane of the wheel axles, notched
    for the wheels and motors, with a flat battery pack under it; everything
    above drops ~63 mm ("high" = round 1, deck above the wheels);
  - feed "kicker": no J-bend. The caught ball rests in a corner at the bottom of
    the pocket; the gate servo becomes a paddle that kicks it up a short ramp
    into the flywheels ("j_bend" = round 1, trapdoor + gravity drop).

Feed-dependent defaults (launch angle, tilt range, pivot, frame mass) are filled
in when they are left as None, so to switch feed build a fresh SimParams(feed=...)
rather than using with_() on an existing one.

Change a component by swapping its catalog key, e.g. SimParams(wheel="Nexus-127").
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

from catalog import BALLS, BATTERIES, DRIVE_MOTORS, ESCS, FEED_MOTORS, FLYWHEEL_MOTORS, OMNI_WHEELS, STEER_SERVOS

LAYOUTS = {
    "x4": (45.0, 135.0, 225.0, 315.0),     # X drive, launcher between the two front wheels
    "kiwi3": (60.0, 180.0, 300.0),         # v2 layout
    # v8 (design.md 26): steered modules with plain tired wheels
    "swerve3": (60.0, 180.0, 300.0),       # three modules, two in front either side of the launcher
    "swerve4": (45.0, 135.0, 225.0, 315.0),
}

# Direction-aware acceleration limit for the v3b base (X4 + rocker, deck in the axle plane, mu 0.95), body frame,
# 0 = forward, mirrored left/right: 85% of the slip-free acceleration measured by studies/wheel_count.py (the worse of
# each left/right pair), capped at 4.5 m/s^2. The tip-over limit is 9.9 m/s^2 in the worst direction.
ACCEL_TABLE_V3B = ((0.0, 30.0, 60.0, 90.0, 120.0, 150.0, 180.0),
                   (4.5, 3.24, 3.0, 3.9, 4.3, 3.72, 4.5))

# v5 "physics" limit: 100% of the slip-free acceleration measured by studies/envelope.py on the v3b base (mu 0.95),
# body frame, mirrored left/right (the worse of each pair), no cap. Only ~10% above the v3b firmware table (which
# was 85% of v3's measurement); v3's "9.9 m/s^2 forward" was its test's ceiling (a 1 m/s ramp at 40 m/s^3 can't
# exceed 6.3), not the robot's: forward is 5.0.
ACCEL_TABLE_PHYS = ((0.0, 30.0, 60.0, 90.0, 120.0, 150.0, 180.0),
                    (5.04, 3.58, 3.36, 4.01, 4.52, 4.01, 4.91))

# Base limits per profile. "firmware" = v3b's caps; "physics" = only what the hardware and floor impose
# (speed: back-EMF at the live bus voltage; accel: traction; jerk and yaw acceleration: tuned for the
# fastest settled moves in studies/envelope.py, not for comfort or safety).
LIMIT_PROFILES = {
    "firmware": dict(base_max_speed=1.4, base_max_accel=2.5, accel_table=ACCEL_TABLE_V3B, base_max_jerk=40.0,
                     base_max_yaw_rate=4.0, base_max_yaw_accel=15.0, brake_margin=0.8, wheel_speed_frac=0.95,
                     live_wheel_limit=False),
    # jerk 0 = none: fastest (0.3 m in 0.64 s vs 0.68 at 400 m/s^3, 0.93 s firmware) with no overshoot;
    # yaw accel 100: 180 deg in 0.73 s, beyond it the motors' speed (~16 rad/s) is the limit
    "physics": dict(base_max_speed=math.inf, base_max_accel=3.36, accel_table=ACCEL_TABLE_PHYS, base_max_jerk=0.0,
                    base_max_yaw_rate=math.inf, base_max_yaw_accel=100.0, brake_margin=0.9, wheel_speed_frac=0.92,
                    live_wheel_limit=True),
}

FEED_DEFAULTS = {
    "j_bend": dict(launch_angle_deg=40.0, tilt_range_deg=(-20.0, 35.0), tilt_pivot=(0.01, 0.16), m_launcher_frame=0.42, feed_speed=0.8, feed_clear_travel=0.03),
    "kicker": dict(launch_angle_deg=30.0, tilt_range_deg=(-30.0, 25.0), tilt_pivot=(-0.01, 0.15), m_launcher_frame=0.32, feed_speed=0.8, feed_clear_travel=0.03),
    # v6: two driven feed wheels hold the ball and pass it to the flywheels, so the catch tilt is no longer limited
    # by the pocket floor's back-slope (the kicker's floor tips forward past a 30 deg tilt)
    "roller": dict(launch_angle_deg=30.0, tilt_range_deg=(-30.0, 40.0), tilt_pivot=(-0.01, 0.15), m_launcher_frame=0.34, feed_speed=0.8, feed_clear_travel=0.03),
    # v6 chute: the pocket floor slopes down to the feed wheels at every launch tilt, then a J-bend turns the ball up
    "chute": dict(launch_angle_deg=30.0, tilt_range_deg=(-30.0, 40.0), tilt_pivot=(-0.01, 0.15), m_launcher_frame=0.38, feed_speed=1.6, feed_clear_travel=0.008),
}


@dataclass
class SimParams:
    # --- fitted components (catalog keys) ----------------------------------
    drive_motor: str = "AK40-10"
    wheel: str = "goBILDA-96"
    flywheel_motor: str = "F90-2806.5-1300"
    esc: str = "Lucid-8S-4in1"
    battery: str = "6S1P-OVONIC-5200"   # Fernando, Nov 1; resistance / OCV fit still estimated (catalog.py)
    battery_soc: float = 1.0           # state of charge at start (0.1 = the low-battery case the drive must still meet)
    ball: str = "foam-pickleball"

    # --- wheels --------------------------------------------------------------
    layout: str = "x4"
    wheel_model: str = "sphere"        # "sphere" (fast, default) or "rollers" (explicit rollers)
    wheel_mu: float | None = None      # None = catalog value for the chosen wheel
    roller_friction_torque: float = 0.004   # N m Coulomb roller-bearing drag (est)
    roller_mesh: tuple = (9, 14)       # the barrel roller's collision hull: (points along it, around it). 14 around: each
                                       # flat dips 0.45 mm on an 18 mm roller, so a fast-spinning roller hammers the floor
                                       # (wheel loads 0-120 N at 1 m/s, Nov 1 motor study); finer for the arm robot
    roller_pin_mu: float = 0.0         # plain rollers on a steel pin (no bearings): friction mu_pin * load * r_pin on the
    roller_pin_radius: float = 0.0015  # loaded roller's hinge, set every step (floor.RollingResistance); 0 = off
    roller_damping: float = 2e-4       # N m s/rad roller viscous drag (est)
    roller_stiffness: float = 30e3     # N/m vertical compliance of a loaded 50A roller (est)
    roller_damping_ratio: float = 0.3  # of the base bouncing on its wheels (est)
    wheel_z_offset: tuple = ()         # m per wheel, + = hub sits lower (floor dip / build error elsewhere)
    rocker_deg: float = 3.0            # 0 = rigid; else the two front wheels share a rocker with +/- this travel.
                                       # Rigid X4 loses half its diagonal traction with 1 mm of floor/build error
    allocation: str = "pinv"           # "pinv" (plain speed loops) or "load_aware" (4+ wheels: null-space torque)
    # --- v7: suspension for home floors (design.md 25) -------------------------
    rocker: str = "front"              # "front" (v3-v6: front pair on a beam), "both" (front and rear beams tied by a
                                       # differential link, so the deck rolls at their mean), "none". rocker_deg = travel
    suspension: str = "roller"         # "roller" (v6: only the rubber rollers' 0-6 mm compliance), "pod": each wheel and its
                                       # motor ride a sprung, damped pod (a coil-over in series with the rollers)
    pod_travel: float = 0.015          # m of wheel travel from full droop to the bump stop
    pod_rate: float = 3000.0           # N/m, spring rate at the wheel (studies/home_floor.py tune: 800-3000 all work)
    pod_preload: float = 2.0           # N holding the pod on its droop stop
    pod_damping_ratio: float = 0.6     # of a quarter of the robot bouncing on one pod
    pod_sprung_mass: float | None = None   # kg the pods carry, for the damping ratio (None: 6 kg, the v7-v11 value;
                                       # robot_export.arm_params sets it from the robot's mass, Nov 1 motor study)
    pod_droop: float = 0.0             # m the droop stop sits below the nominal ride height (cad/v10: 3 mm); only with pod_pivot
    pod_pivot: tuple | None = None     # (y, z) m of the fork's pivot shaft from the axle at its nominal height, in the hub frame
                                       # (x inward; y toward the pivot side, + on the unmirrored pods, - on the mirrored
                                       # ones). None: the wheel rides a vertical slide (v7-v11). Set (cad/v10): the wheel,
                                       # motor and fork hang from a hinge on a shaft along the axle, so the axle moves on
                                       # an arc (the spring, damper and preload act at the wheel through the lever arm)
    pod_hands: str = "diagonal"        # with pod_pivot: "diagonal" (cad/v10: the 45 / 225 deg pods are the mirror image, the
                                       # pivot on hub -y) or "same" (every pod pivots on hub +y; Nov 2 question, studies/hands_quick.py)
    swing: str = "none"                # cross-axis compliance: "none"; "pendulum": the pod hangs from a pivot swing_length above
                                       # the axle, the pivot axis along the wheel's rolling direction, so a wheel pushed along
                                       # its axle by an edge swings back and rises (and cambers); "parallel": a parallelogram,
                                       # the same arc without camber. An omni wheel carries no force along its axle (free
                                       # rollers), so this compliance costs no traction
    swing_length: float = 0.05         # m, pivot above the axle
    swing_range_deg: float = 30.0      # +/- swing
    swing_stiffness: float = 2.0       # N m/rad centering spring. The pod must be held centred: the omni wheel slides freely
                                       # along its axle, so the deck rides the pivots like an inverted pendulum (~N L = 0.6
                                       # N m/rad trying to splay the wheels out); at 0.3 all four splayed to their stops
    swing_preload: float = 0.4         # N m: two opposed preloaded springs, so it stays centred until an edge pushes it
    swing_damping: float = 0.03        # N m s/rad
    m_pod_suspension: float = 0.09     # kg per wheel added by a sprung pod: arm, two bearings, coil-over, pins (est)
    m_swing: float = 0.05              # kg per wheel added by the cross-axis pivot or links (est)
    # --- v8: swerve modules (layout "swerve3" / "swerve4", design.md 26) ----------
    # Each module: a vertical steering pivot over the wheel's contact, driven by a serial-bus servo at the top; a
    # plain tired wheel driven by a vertical drive motor beside it (belt or bevel 1:1, est); optionally a sprung pod
    steer_servo: str = "ST3215-HS"     # catalog.STEER_SERVOS key
    steer_gear: float = 1.0            # servo turns per module turn (2 = a printed 2:1 pair: 2x torque, half speed)
    steer_range_deg: float = 180.0     # +/- module rotation (the drive motor's cable twists through a loop, no slip ring)
    steer_kp: float = 30.0             # N m/rad: the servo's position loop at the module (est)
    steer_cos_scale: bool = True       # firmware: drive speed x cos(steer error) while a module turns (no fighting)
    swerve_accel_cap: float = 4.5      # m/s^2: the firmware table's cap (the X4's is 4.5 too)
    swerve_accel_frac: float = 0.85    # firmware table = this x the lower of the tip-over and 0.8 mu g limits (X4: 85% of slip)
    steer_hold_speed: float = 0.0      # m/s: a module slower than this keeps its heading (0 = always point; 0.05 stops the
                                       # hunting as the base settles on a target)
    m_module: float = 0.10             # kg per module: printed fork + turntable bearing + bolts (est)
    module_motor_offset: float = 0.047 # m: steering axis to the far side of the drive motor beside the wheel (sets the sweep)
    # --- v7: terrain-aware firmware --------------------------------------------
    terrain_assist: bool = False       # firmware knows the floor's edges (a map): it caps the speed before an edge and, when
                                       # the path crosses a square edge, turns the base so the edge normal sits at a multiple
                                       # of 90 deg in the body frame (no wheel then meets it along its axle)
    terrain_map: tuple | None = None   # ((x0, y0, x1, y1, height, square), ...) edge segments; None = every floor feature's
                                       # edges, exactly (a perfect map)
    edge_speeds: tuple = ((0.007, 2.5), (0.013, 1.5), (0.02, 1.0))   # (edge height up to, crossing speed m/s)
    edge_align: bool = True            # terrain_assist: also turn the base to cross square edges at 0/90 deg
    edge_align_height: float | None = None   # m: only square edges taller than this (None: 0.7 x the roller radius)

    # --- base geometry -----------------------------------------------------
    wheel_base_radius: float = 0.15    # base center to wheel center (v2: 0.18)
    deck_mode: str = "axle"            # "axle": deck in the wheel-axle plane, notched; "high": above the wheels (round 1)
    deck_radius: float = 0.185         # v2: 0.225
    deck_thickness: float = 0.006
    deck_clearance: float = 0.012      # "high" only: gap from wheel top to deck underside
    deck_cut_radius: float = 0.075     # "axle": the wheel+motor slots start this far out along each wheel's axle
    deck_slot_half_width: float | None = None   # "axle": slot half width (None: wheel radius + 7 mm, at least 55 mm)
    plate_gap: float = 0.065           # deck top to payload-plate underside (lidar + Jetson layer)
    plate_radius: float = 0.12
    # printed-part masses scaled from v2's CAD (cad/out/parts.json) to the smaller deck / 4 pods
    m_deck: float | None = None        # None: 0.40 for "high" (full disc), 0.26 for "axle" (notched, ~half the area)
    m_pod: float = 0.125               # per wheel: pod + adapter
    m_battery_tray: float = 0.03
    m_plate: float = 0.18
    m_jetson: float = 0.30
    m_electronics: float = 0.25        # MCU, power board, relay, DC-DCs
    m_lidar: float = 0.11
    m_bumper: float = 0.17
    bumper_radius: float | None = None # m, the bumper ring's centre line (None: deck_radius + 8 mm; its tube is 14 mm)
    mass_model: str = "sim"            # "sim": the parts' masses above; "cad": the drawn robot's (cad/v7): its wheel,
                                       # no rocker on pods, its bumper ring, and robot_export.drawn_params' point mass
    wheel_mass: float | None = None    # kg per wheel, in place of the catalog's estimate
    lidar_scan_z: float | None = None  # m, the lidar's scan plane over the floor (None: ~26 mm over the wheel tops;
                                       # the drawn robot: 0.150, cad/v7 design.md 12.1)
    bumper_collides: bool = True       # v6 round 3: the bumper ring pushes a ball on the floor, and guards over the wheel
                                       # tops deflect one falling beside the funnel (False = v6: decoration only; a missed
                                       # ball in a wheel slot flipped the robot at 2 m/s)
    m_misc: float = 0.33               # wiring, fasteners

    # --- base limits -----------------------------------------------------------
    limits: str = "physics"            # "physics" (v5: hardware and floor only) or "firmware" (v3b caps)
    # None = the profile's value (LIMIT_PROFILES); set any of them to override
    base_max_accel: float | None = None     # flat limit when there is no table
    accel_table: tuple | str | None = "auto"   # direction-aware limit; "auto" = the profile's table on the base it was
                                       # measured for (X4, rocker, axle deck), else None = base_max_accel everywhere
    base_max_jerk: float | None = None      # m/s^3; 0 = no jerk limit (v2 behavior)
    base_max_speed: float | None = None     # inf = only the motors' back-EMF limits it
    base_max_yaw_rate: float | None = None
    base_max_yaw_accel: float | None = None
    brake_margin: float | None = None       # stops are planned at this fraction of the worst-direction limit
    wheel_speed_frac: float | None = None   # wheel-speed ceiling as a fraction of no-load speed
    live_wheel_limit: bool | None = None    # True: no-load speed at the live bus voltage; False: at 24 V (v3)
    drive_kp: float = 2.0
    drive_ki: float = 40.0

    # --- catch module ---------------------------------------------------------
    funnel: str = "cone55"             # "cone55": v3b/v5's 55 deg cone, net laced taut on a frame (rigid in the sim);
                                       # "net": the same cone shape in slack cloth/mesh: each panel gives way on a
                                       # lumped spring-damper (the cloth's tension, hysteresis and air), so a fast
                                       # ball sinks in and stops instead of glancing off
    net_give: float = 0.035            # m the slack net can bulge outward before it is taut (est)
    net_damping: float = 6.0           # N s/m per panel (est: tuned so a 7 m/s head-on hit rebounds at ~0.1, VERIFY drop test)
    net_stiffness: float = 40.0        # N/m per panel: cloth tension pulling it back (est)
    net_preload: float = 0.3           # N per panel holding it on its frame stop (est)
    net_panel_mass: float = 0.004      # kg moving with each panel (cloth share, est)
    pocket_pad: bool = True            # line the pocket's tube walls with the gate pad foam (v5: bare PETG walls,
                                       # which bounce the ball at its own restitution)
    funnel_rim_radius: float = 0.165
    funnel_throat_radius: float = 0.042
    funnel_wall_angle_deg: float = 55.0     # from the funnel axis (v2: 35): 86 mm deep instead of 176
    funnel_panels: int = 20
    tube_half_width: float = 0.039
    pocket_floor_mu: float = 0.8       # ball on the pocket floor pad
    gate_pad_restitution: float = 0.05 # low-resilience foam on the gate, e.g. 10 mm slow-recovery PU (est; v2: 3 mm EVA,
                                       # 0.15). With the funnel tilted into the ball's path a centered ball reaches the
                                       # gate at ~6 m/s; at 0.15 a few bounced out (fallback: tilt gain 0.3)
    # contacts (v6 round 3): "viscoelastic" = Hunt-Crossley damping on the ball's contacts (it grows with the
    # compression, so restitution falls with impact speed and the force fades to zero at release instead of pulling)
    # and a standard linear solid on the flywheel and feed-wheel squeeze slides (the foam + TPU stiffen and lose
    # energy during the ~10 ms grip); contact_model.py. "elastic" = rounds 1-2 (fixed damping ratios)
    contact_model: str = "viscoelastic"
    pad_e_slow: float = 0.10           # ball on the catch pad foam at 1 m/s (est)
    pad_e_fast: float = 0.04           # ... at 7 m/s (est; elastic model: gate_pad_restitution at every speed)
    squeeze_dyn_ratio: float = 2.0     # squeeze compliance: high-rate / static stiffness (foam ~2x, est)
    squeeze_relax: float = 0.003       # s, its relaxation time: the most loss (tan d ~0.35) near 50 Hz, a ~10 ms grip (est)
    funnel_mu: float = 1.0             # ball on fabric net (est)
    funnel_roll: float = 0.012         # m, rolling resistance of the ball on the soft net (est)
    pocket_depth: float = 0.085        # throat to gate
    throat_flaps: bool = False         # one-way TPU flaps at the throat (rejected: too slow to close before the
                                       # rebound, and they jam the ball; the tilt "dump" does the job instead)
    flap_stiffness: float = 0.001      # N m/rad return spring: nearly constant torque, below the ball's weight torque
    flap_preload: float = 1.5          # rad of spring wind-up holding the flaps on their closed stop
    flap_up_deg: float = 20.0          # closed flaps point inward and this far up (a shallow cone, like a fish trap)
    feed: str = "chute"                # "chute" (v6 round 2: the floor slopes down into the feed wheels' nip, any ball size),
                                       # "roller" (v6 round 1: feed wheels ahead of a back stop), "kicker"
                                       # (v3b/v5: a plunger pushes it from an open pocket) or "j_bend" (round 1)
    drop_gap: float = 0.030            # j_bend: gate to J-center height (v2: 0.057): 118 mm drop, feeds up to 60 deg
    j_radius: float = 0.050
    # kicker: a plunger face perpendicular to the inclined floor, pushed along it by the old gate servo
    # through a horn + link. (A paddle hinged at the corner was tried first: it wedge-jams the ball against
    # the floor, because the wedge half-angle drops below the friction angle as it swings.)
    kick_stroke: float = 0.05          # m of plunger travel (the flywheels take the ball after ~44 mm)
    kick_speed: float = 0.4            # m/s plunger speed (fast servo on a ~25 mm horn) (est)
    kick_force: float = 40.0           # N plunger force limit (25 kg cm servo on a 25 mm horn is ~90 N)
    plunger_height: float = 0.07       # plunger face height, perpendicular to the floor
    kicker_nip_distance: float = 0.05  # kicker: resting ball center to the flywheel nip, along the launch line. The
                                       # plunger must still be pressing when the wheels take the ball: at 0.07 a
                                       # 0.4 m/s plunger lets go first and exit speed scatters 3.6%; at 0.05, 0.0%
    pocket_clearance: float = 0.012    # kicker: resting ball top to throat
    # roller feed (v6): the plunger is replaced by a fixed padded back stop and two TPU feed wheels just ahead of the
    # resting ball, one each side (axes perpendicular to the floor, like small flywheels). Stopped, a worm-geared motor
    # can't be back-driven, so the ball can't reach the flywheels; turning, they pull it in and pass it to the
    # flywheels at their surface speed.
    feed_wheel_diameter: float = 0.040
    feed_wheel_width: float = 0.012
    feed_squeeze: float = 0.008        # m: the ball is squeezed this much (total) between the feed wheels
    # chute feed (v6, round 2): the floor under the resting ball descends toward the feed wheels at chute_angle_deg in the
    # module frame (world slope = this - tilt, so at -40 it still falls 10 deg toward them at the steepest launch
    # tilt). Any ball wider than the feed wheels' gap rolls into their nip and rests there; the wheels then push it
    # through a J-bend (centre-line radius chute_bend_radius) that turns it up the launch line into the flywheels
    chute_angle_deg: float = -40.0
    chute_rest_x: float = 0.004        # m: the nominal ball's resting centre, ahead of the funnel axis (inside the tube)
    chute_bend_radius: float = 0.040   # m, ball-centre radius of the J-bend
    chute_bend_mu: float = 0.25        # ball on the J-bend and launch run (smooth printed PETG, est)
    feed_fit_diameter: float | None = None   # m: the smallest ball the feed wheels must grip at rest (None = the ball's
                                       # nominal diameter: a 2 mm smaller ball then isn't touched and doesn't feed)
    feed_preload: float = 6.0          # N per wheel holding its sprung mount on the inner stop (est)
    feed_spring: float = 800.0         # N/m per wheel mount
    feed_speed: float | None = None    # m/s wheel surface speed when feeding. None: 0.8 roller (N20 worm ~380 rpm, est); 1.6 chute
                                       # (the ball must coast up the J into the flywheels: 0.8 stalls a 72 mm ball at 60 deg launch)
    feed_torque: float = 0.3           # N m per wheel: only the "ideal" feed motor (v6 rounds 1-2's stiff velocity loop)
    feed_motor_reach: float = 0.03    # m: the feed motor's body below each wheel, along its axle (the module clears it at every
                                       # tilt; ~0.03 for a gimbal motor or the MF4005, ~0.07 for a Pololu 25D gearmotor)
    feed_motor: str = "GM3506"         # catalog.FEED_MOTORS key: a real motor + driver model (models.FeedDrive). v6 round 3:
                                       # a direct-drive gimbal motor under FOC, holding with current instead of a worm
                                       # (studies/feed_motor.py). "ideal" = rounds 1-2's stiff velocity loop
    feed_time: float = 0.4             # s: longest the feed wheels turn per trigger (the ball is in the flywheels after ~0.1 s)
    feed_seat_time: float = 0.0        # s: firmware first runs the feed wheels backward this long, pushing the ball onto
                                       # the back stop, so every shot starts from the same place (0 = straight in)
    feed_clear_travel: float | None = None   # m (None: 0.03 roller, 0.008 chute): firmware stops the feed wheels once the ball has gone this much farther after
                                       # the break-beam clears (the flywheels have it ~17 mm after that), so the next
                                       # ball (it drops into the pocket ~0.1 s later) waits for its own trigger
    m_funnel: float = 0.16             # collar, rim, struts, net
    m_launcher_frame: float | None = None   # None: 0.42 j_bend (channel halves with J, flap, servo tower); 0.32 kicker
    m_tilt_frame: float = 0.12         # two pivot yokes + bearings on the payload plate
    m_cameras: float = 0.08

    # --- tilt joint -------------------------------------------------------------
    tilt: bool = True                  # False: module fixed at 0 (v2-style, for comparison)
    tilt_range_deg: tuple | None = None     # - = funnel tips back (higher launch), + = toward the thrower.
                                       # None: (-20, 35) j_bend; (-30, 25) kicker (its launch line sits lower in the module)
    tilt_pivot: tuple | None = None    # (x, z) of the pivot in the module frame (z from the module base). None: the
                                       # per-feed spot with the lowest rim height that clears the plate at all tilts
    tilt_clearance: float = 0.006      # module to payload plate over the whole tilt range
    tilt_torque: float = 3.0           # N m (35 kg cm class servo on the pivot, e.g. DS3235 (est))
    tilt_speed: float = 5.0            # rad/s (0.2 s / 60 deg)
    m_tilt_servo: float = 0.08

    # --- launcher -----------------------------------------------------------
    launch_angle_deg: float | None = None   # in the module frame; world elevation = this - tilt. None: 40 j_bend;
                                       # 30 kicker (shallower than the 35 deg funnel wall, so the ball passes under it)
    flywheel_diameter: float = 0.070
    flywheel_width: float = 0.028
    flywheel_inertia: float = 8.0e-5
    flywheel_mass: float = 0.12
    flywheel_mu: float = 1.1           # TPU tire on foam (est)
    squeeze: float = 0.010
    squeeze_force: float = 15.0        # N per wheel at full squeeze (est)
    nip_distance: float = 0.032
    gate_open_angle: float = 1.66
    gate_torque: float = 2.4
    gate_speed: float = 8.0

    # --- cameras ----------------------------------------------------------------
    camera_mount: str = "plate_front"  # "plate_front" (fixed, low, ~40 cm of FFC to the Jetson), "side_posts"
                                       # (fixed, beside the funnel, ~70 cm), "rim" (v2: moves with the tilt), "nose_pods"
                                       # (the arm robot: two pods either side of the arm's nose bracket, looking down
                                       # at the floor ahead: camera_tilt_deg < 0), "head" (the CAD's camera bar)
    camera_pod_xz: tuple = (0.17, 0.125)   # "nose_pods": (x, z) m of the pods (robot frame)
    # "head": the indexed camera bar at the plate's front edge (cad/v7 head.py, design.md 12.1): the lenses' optical
    # centres (x, z) m, robot frame (catch index: 30 deg up; the arm index puts them at (0.1827, 0.1657), -40 deg)
    camera_head_xz: tuple = (0.192, 0.211)
    camera_baseline: float = 0.19      # m between the stereo pair (plate_front, rim)
    camera_tilt_deg: float = 30.0
    camera_fovy_deg: float = 70.0
    # a depth camera besides the stereo pair (design.md 4.11, Nov 1, proposed): "d435" = Fernando's Intel RealSense D435
    # (on the arm riser's front since Nov 5, robot_export.ARM; the deck's nose before), looking down at the floor ahead (the arm robot's floor camera and
    # a near-field obstacle sensor for Nav2); "none" = none (every earlier result)
    depth_camera: str = "none"
    d435_box: bool = False             # draw the D435's body on the nose without it being the depth camera (the stereo robot)
    d435_pos: tuple = (0.19, 0.0, 0.105)   # m, robot frame: the middle of its 90 x 25 x 25 mm body
    d435_tilt_deg: float = -30.0       # its view below the horizontal (the 58 deg vertical field: 1-59 deg down)
    d435_wh: tuple = (480, 270)        # the depth mode it streams (min-Z ~0.11 m here; 0.195 m at 848 x 480, VERIFY)
    d435_roll_deg: float = 0.0         # about its view axis: 0 landscape; 90 portrait (the wide field tall: a study, Nov 5)
    # design.md 4.12 (Nov 6, proposal): a forward colour camera besides the D435: "imx662" = a generic IMX662 USB 2 module
    # on the nose under the lidar, 20 deg up, 90 x 58 deg (imx662_cam.py: tags, people, the room; the bridge's
    # front_cam:=imx662 renders it for omni_perception's people node); "none" = every earlier result
    front_camera: str = "none"
    # Dec 10 (design.md 4.15, proposal): a forward global-shutter stereo pair for visual-inertial odometry, "ov9782" =
    # two OV9782s on the nose with the camera module's own IMU (vio_cam.py; the bridge's vio:=true, omni_vio running
    # OpenVINS); "none" = every earlier result
    vio_stereo: str = "none"
    # Dec 10: the home's walls, wood, fabric, tile and counters textured (home_textures.py) for the cameras: plain colours
    # starve a feature tracker. False = every earlier result (the D435's colour finds were tuned on the plain home)
    home_textures: bool = False

    # --- payload (design.md 15): what rides on the payload plate ------------------
    payload: str = "catch"             # "catch": the tilting catch / launch module; "arm": an SO-101 arm in its place
                                       # (arm_so101.py: no funnel, feed, launcher or tilt; the cameras stay on the plate)
    arm_mount: tuple = (0.0, 0.0, 0.0)     # (x m, y m, yaw deg) of the arm's base on the plate, robot frame (+x = front)
    arm_mount_z: float | None = None   # m: the arm's adapter on a low nose bracket at this height (robot frame) instead
                                       # of on the plate (None); the plate then has a notch over it (design.md 11)
    arm_riser: float = 0.0             # m: on the plate, a printed riser under the adapter (cad/v7 arm_kit.py)
    arm_riser_pocket: float = 0.0      # m cut off the riser's front (Nov 5, cad/v13): the D435's pocket under the adapter
    arm_display: str = "bin_back"      # "bin_back": Oct 24's 7 in on the bin's back facing the rear; "face": the arm kit
                                       # as drawn (cad/v7 arm_kit.py): the 5 in face over the bin, its uprights and the
                                       # audio box on a shelf above it
    colours: str = "auto"              # Nov 13 (Fernando baselined the filaments, cad/v13 README "Filament colours"): "auto" = the arm
                                       # robot printed in Jade White / Dark Gray / Orange + black TPU treads (robot_model.FILAMENT_MATERIALS:
                                       # grey arm, white bin, riser, decks; orange hubs and bumper), the catch robot in its earlier colours;
                                       # "legacy" = the earlier colours for both (yellow arm, orange bin and riser): pre-Nov 13 renders
    arm_payload_kg: float = 0.0        # held at the arm's tool point
    arm_model: str = "simple"          # the arm's servos: "simple" (arm_so101.ArmServos, every result before Nov 20) or
                                       # "detailed" (arm_detailed.py: motors, gearboxes, backlash, friction, horn and
                                       # link flex, heat, the servos' firmware and sensors as servo_emulator.py; est)
    arm_seed: int = 0                  # "detailed": the seed of its truth (each servo's build, the links' masses)
    arm_datums: tuple = ()             # Nov 20 (proposal, removable): touch blocks on the plate the fingertip zeroes the
                                       # arm against: ((name, x, y, size x, size y, height) m, robot frame, on the
                                       # plate's top); arm_so101.datums_xml
    arm_datum_err: float = 0.0003      # m rms: each block's place off its drawing (print and assembly), from arm_seed
    arm_bin: tuple | None = None       # (x, y, length, width, height) m: an open bin on the plate the arm drops into
    arm_pick: bool = False             # the picking arm (arm_so101.py): finger pads that grasp loose objects, fingertips
                                       # that touch the floor (the gripper's capsule trimmed to the fingers' roots) and
                                       # the wrist camera; False = the Oct 23 reach study's arm
    lidar_mount: str = "front"         # "front" (the deck's front edge, the catch robot), "rear" (the arm's front is low)
    lidar_x: float | None = None       # m, the lidar's distance from the centre toward its edge (None: deck_radius - 45 mm)
    floor_objects: tuple = ()          # ((kind, size xyz m, x, y, yaw deg, rgba, kg), ...) loose things on the floor,
                                       # world frame: kind "box", "cylinder" (lying along x), "sphere" (arm_objects.py)
    extra_masses: tuple = ()           # ((kg, x, y, z), ...) point masses on the base, robot frame: a ballast, or the
                                       # CAD's mass the sim doesn't have yet

    # --- hopper -----------------------------------------------------------------
    n_balls: int = 0                   # extra balls in the scene ("ball_1".. "ball_n"), to load the funnel as a hopper
    hopper: str = "none"               # multi-ball feed: "none" (the bare funnel: two balls arch over the throat),
                                       # "tube" (a single-file magazine tube dropped into the funnel for hopper mode),
                                       # "sweeper" (a wire arm on the net, turned about the funnel axis from the rim),
                                       # "stirrer" (v6: a short arm on the net next to the throat, run only while the
                                       # pocket is empty, so the bare funnel feeds without the tube)
    hopper_tube_height: float = 0.33   # m above the throat: 6 balls fully inside (at 0.30 the 6th stuck out 2 cm and hard turns threw it out)
    # "indexer" (v6, after tennis-ball machines): the funnel's throat becomes a rotating wheel with one-ball pockets
    indexer_pockets: int = 4
    indexer_pitch: float = 0.060       # m, funnel axis to each pocket's center (4 pockets: 94 mm of arc per 74 mm ball)
    indexer_clearance: float = 0.004   # m, ball to hub and to the outer wall
    indexer_height: float = 0.078      # m: pocket depth, a ball diameter + 4 mm, so one ball fits and no more
    indexer_plate: float = 0.004       # m, fixed base plate under the wheel
    indexer_speed: float = 6.0         # rad/s (est: small servo or stepper; 90 deg in ~0.26 s)
    indexer_torque: float = 0.6        # N m (est)
    indexer_kp: float = 6.0            # N m/rad, position loop
    indexer_dwell: float = 0.4         # s to wait over the exit after a step (a ball takes ~0.35 s to drop and settle)
    indexer_jam_time: float = 0.8      # s: a step not finished by then is a jam (back off, retry)
    indexer_mu: float = 0.2            # ball on the indexer's surfaces: padded (low bounce) but with a slick skin (est).
                                       # At the pocket pad's 0.8 a ball dragged along the plate and the outer wall jams
    stirrer_reach: float = 0.07        # m: "stirrer" arm length out from the throat (v6)
    stirrer_gap: float = 0.004         # m: stirrer wire to the net
    sweeper_speed: float = 6.0         # rad/s when sweeping (est: small gearmotor on the rim ring)
    sweeper_torque: float = 0.3        # N m at the arm (est)
    m_hopper: float = 0.10             # tube or sweeper ring + arm + motor
    pocket_detent: float = 0.0         # m: height of a retaining ridge in front of the resting ball (0 = none, v3b).
                                       # The pocket is open toward the nip; in hopper mode the flywheels run, and hard
                                       # turns and braking rolled the waiting ball into them

    # --- environment ----------------------------------------------------------
    area_size: tuple = (5.0, 4.0)
    ceiling_height: float | None = None     # m: v6 indoor tests. A ceiling over the arena that balls bounce off
                                            # (2.44 m = 8 ft, a standard one-storey room; 2.7 m = 9 ft)
    wall_height: float = 2.0
    scene: str = "arena"               # v11 (design.md 31): "arena" (netting, studio lights) or "house" (a furnished
                                       # great room, house_scene.py; decoration only, the same physics)
    person: bool = False               # a person (two legs and a body, mocap: the sim moves them) the lidar sees, for the
                                       # console's Follow / Tag (bridge_core.CoreConfig.person); no collisions
    people: int = 1                    # with person: how many (person, person_2, ...): the live world's people walking
                                       # round the house (sim_people.py, Nov 28 robustness tests)
    thrower_xy: tuple = (-2.0, 0.0)
    home_xy: tuple = (1.0, 0.0)
    floor_mu: float = 0.9             # the ball (and structure) on the floor; the wheels' grip is wheel_mu / the catalog's
    # floor and wheel realism (v6 round 3, floor.py): rolling resistance of the omni wheels (rubber hysteresis), and
    # optionally a varying floor friction, thresholds and carpet
    wheel_crr: float = 0.02            # rolling-resistance coefficient of the rubber rollers on a hard floor (est); 0 = v6
    floor_mu_field: tuple | None = None     # (sigma, correlation length m, seed): wheel friction varies around the mean
    floor_patches: tuple = ()          # ((x0, y0, x1, y1, mu), ...): areas of a different wheel friction
    floor_features: tuple = ()         # floor.Threshold / floor.Carpet objects
    props: bool = False                # the v7 house furnished (house_props.py): furniture, full-height walls, signs,
                                       # pictures, the tags' faces, a person; decoration the cameras and lidar see
    world: str = "house"               # Nov 24: "house" (the v7 house: house.py, floor_features' walls) or "home" (the real
                                       # house from its permit drawings, home.py: walls, doors, windows, fixtures, furniture)
    home_doors: tuple = ()             # home: ((door name, open 0..1), ...) over home.DOORS' defaults (inner doors open as
                                       # drawn, outer doors shut)
    home_furniture: int = 0            # home: 0 = its est furniture as drawn; N > 0 = a seeded rearrangement (home.
                                       # furniture_layout: pieces shifted, taken away, chairs added; Nov 28)
    slow_zones: tuple = ()             # firmware ((x0, y0, x1, y1, v), ...): mapped areas (a threshold) crossed at <= v m/s;
                                       # the speed cap drops before the base's braking distance reaches them
    timestep: float = 0.0005
    fw_variant: str = ""               # SIL: the firmware build to load ("" = robot_export.firmware_variant's choice; a study's
                                       # robot_export.study_firmware tag for a motor / limit variant)
    air_density: float = 1.204
    air_viscosity: float = 1.8e-5
    electronics_power: float = 22.0

    # ------------------------------------------------------------------------
    def __post_init__(self):
        fd = FEED_DEFAULTS[self.feed]
        for k, v in fd.items():
            if getattr(self, k) is None:
                setattr(self, k, v)
        if self.payload not in ("catch", "arm"):
            raise ValueError(f"payload {self.payload!r}: 'catch' or 'arm'")
        if self.payload == "arm" and (self.camera_mount == "rim" or self.hopper != "none"):
            raise ValueError("payload='arm' has no catch module: no rim cameras, no hopper")
        if self.colours not in ("auto", "legacy"):
            raise ValueError(f"colours {self.colours!r}: 'auto' or 'legacy'")
        if self.lidar_mount not in ("front", "rear"):
            raise ValueError(f"lidar_mount {self.lidar_mount!r}: 'front' or 'rear'")
        if self.depth_camera not in ("none", "d435"):
            raise ValueError(f"depth_camera {self.depth_camera!r}: 'none' or 'd435'")
        if self.front_camera not in ("none", "imx662"):
            raise ValueError(f"front_camera {self.front_camera!r}: 'none' or 'imx662'")
        if self.front_camera != "none" and self.depth_camera != "d435" and not self.d435_box:
            raise ValueError("front_camera sits beside the D435: the arm robot (depth_camera='d435' or d435_box)")
        if self.vio_stereo not in ("none", "ov9782"):
            raise ValueError(f"vio_stereo {self.vio_stereo!r}: 'none' or 'ov9782'")
        if self.vio_stereo != "none" and self.depth_camera != "d435" and not self.d435_box:
            raise ValueError("vio_stereo sits beside the D435: the arm robot (depth_camera='d435' or d435_box)")
        if self.pod_pivot is not None and (self.suspension != "pod" or self.swing != "none" or self.is_swerve
                                           or self.n_wheels != 4):
            raise ValueError("pod_pivot needs suspension='pod' on the four-wheel X base (no swing, no swerve)")
        if self.pod_hands not in ("diagonal", "same"):
            raise ValueError(f"pod_hands {self.pod_hands!r}: 'diagonal' or 'same'")
        if self.payload != "arm" and (self.arm_mount_z is not None or self.arm_bin is not None or self.arm_pick):
            raise ValueError("arm_mount_z, arm_bin and arm_pick need payload='arm'")
        if self.hopper == "indexer" and self.feed == "chute":
            raise ValueError("the indexer is modeled on the roller pocket: use feed='roller' with hopper='indexer'")
        if self.hopper == "indexer":
            # the funnel ends on the indexer wheel's rim: one pocket, its wall clearance and the outer wall
            self.funnel_throat_radius = self.indexer_pitch + self.ball_spec.radius + self.indexer_clearance + 0.002
        if self.m_deck is None:
            self.m_deck = 0.26 if self.deck_mode == "axle" else 0.40
        prof = LIMIT_PROFILES[self.limits]
        for k, v in prof.items():
            if k != "accel_table" and getattr(self, k) is None:
                setattr(self, k, v)
        if self.is_swerve:
            self.wheel_model = "tire"
            self.rocker = "none"          # three modules always touch; four use their pods
            sweep = self.module_sweep
            if self.deck_slot_half_width is None:
                self.deck_slot_half_width = sweep + 0.005
            self.deck_cut_radius = self.wheel_base_radius - sweep - 0.005
            # the deck and bumper grow to cover the modules' swept circles (a missed ball must meet the bumper, not a tyre)
            self.deck_radius = max(self.deck_radius, self.wheel_base_radius + sweep - 0.005)
        if self.deck_slot_half_width is None:
            self.deck_slot_half_width = max(0.055, self.wheel_radius + 0.007)
        if self.mass_model == "cad":
            # the robot as cad/v7 draws it (design.md 29, 12.2): the printed wheel weighs 515 g (the sim's estimate
            # ~285 g), no front rocker (the pods do it all), the TPU bumper ring at r 205-217 mm. The rest of the
            # CAD's mass and its CG come as one point mass (robot_export.drawn_params, from cad/v7/out/BOM.md).
            # A rigid base keeps the rocker it asks for (base_trade.py's "X4 rocker"; Oct 28)
            self.wheel_mass = 0.515 if self.wheel_mass is None else self.wheel_mass
            if self.suspension == "pod":
                self.rocker_deg = 0.0
            self.bumper_radius = 0.203 if self.bumper_radius is None else self.bumper_radius
            self.lidar_scan_z = 0.150 if self.lidar_scan_z is None else self.lidar_scan_z
        elif self.mass_model != "sim":
            raise ValueError(f"mass_model: sim or cad, not {self.mass_model!r}")
        if self.rocker_deg <= 0:
            self.rocker = "none"
        if self.accel_table == "auto":
            # v7: the X4 axle-deck table also serves other wheels and suspensions (slip-limited, so it scales with the
            # rollers' grip; bigger wheels raise the CG, but tipping stays far above the slip limit). Nov 1: any X4 base within
            # 1 cm of r 150 mm (cad/v10's is r 146)
            v3b_base = (self.layout == "x4" and self.deck_mode == "axle" and abs(self.wheel_base_radius - 0.15) < 0.01
                        and (self.rocker != "none" or self.suspension == "pod"))
            if self.is_swerve:
                v3b_base = False      # robot.py builds the swerve's table from its own tip-over and tyre limits
            if v3b_base:
                k = min(1.0, self.mu / 0.95)
                dirs, vals = prof["accel_table"]
                self.accel_table = (dirs, tuple(v * k for v in vals))
            else:
                self.accel_table = None

    @property
    def gate_open_target(self) -> float:
        """Gate joint position commanded when the gate 'opens' (j_bend: trapdoor angle; kicker: plunger stroke;
        roller: feed-wheel speed, rad/s)."""
        if self.feed_wheels:
            return self.feed_speed / (self.feed_wheel_diameter / 2)
        return self.kick_stroke if self.feed == "kicker" else -self.gate_open_angle

    @property
    def gate_slew(self) -> float:
        if self.feed_wheels:
            return 1e4                 # rad/s^2-ish: the motor reaches speed in a few ms (the actuator limits torque)
        return self.kick_speed if self.feed == "kicker" else self.gate_speed

    @property
    def feed_wheels(self) -> bool:
        """The trigger is a pair of driven feed wheels (roller or chute pocket)."""
        return self.feed in ("roller", "chute")

    @property
    def feed_pulse(self) -> float:
        """s the trigger stays 'open' for one shot (kicker: out and back; roller: feed wheels turning)."""
        if self.feed_wheels:
            return self.feed_time
        return 0.05 + self.kick_stroke / self.kick_speed if self.feed == "kicker" else 0.6

    @property
    def is_swerve(self) -> bool:
        return self.layout.startswith("swerve")

    @property
    def module_sweep(self) -> float:
        """Radius of the circle a module sweeps when it steers (top view): wheel half-length and the motor beside it."""
        return math.hypot(self.wheel_radius, self.module_motor_offset)

    @property
    def steer_spec(self):
        return STEER_SERVOS[self.steer_servo]

    @property
    def wheel_angles_deg(self) -> tuple:
        return LAYOUTS[self.layout]

    @property
    def n_wheels(self) -> int:
        return len(self.wheel_angles_deg)

    @property
    def motor(self):
        return DRIVE_MOTORS[self.drive_motor]

    @property
    def omni(self):
        w = OMNI_WHEELS[self.wheel]
        return w if self.wheel_mass is None else replace(w, mass=self.wheel_mass)

    @property
    def fly_motor(self):
        return FLYWHEEL_MOTORS[self.flywheel_motor]

    @property
    def feed_spec(self):
        return FEED_MOTORS[self.feed_motor]

    @property
    def esc_spec(self):
        return ESCS[self.esc]

    @property
    def pack(self):
        return BATTERIES[self.battery]

    @property
    def ball_spec(self):
        return BALLS[self.ball]

    @property
    def mu(self) -> float:
        return self.omni.mu if self.wheel_mu is None else self.wheel_mu

    @property
    def wheel_radius(self) -> float:
        return self.omni.radius

    @property
    def deck_height(self) -> float:
        """Deck underside."""
        if self.deck_mode == "axle":
            return self.wheel_radius - self.deck_thickness / 2
        return 2 * self.wheel_radius + self.deck_clearance

    @property
    def plate_height(self) -> float:
        return self.deck_height + 0.006 + self.plate_gap + 0.006

    @property
    def funnel_depth(self) -> float:
        a = math.radians(self.funnel_wall_angle_deg)
        return (self.funnel_rim_radius - self.funnel_throat_radius) / math.tan(a)

    @property
    def funnel_catch_radius(self) -> float:
        """Radius of the opening the ball must enter (the rim)."""
        return self.funnel_rim_radius

    @property
    def tilt_limits(self) -> tuple:
        lo, hi = self.tilt_range_deg
        return (math.radians(lo), math.radians(hi)) if self.tilt else (0.0, 0.0)

    @property
    def home_yaw(self) -> float:
        return math.atan2(self.thrower_xy[1] - self.home_xy[1], self.thrower_xy[0] - self.home_xy[0])

    def with_(self, **kw) -> "SimParams":
        return replace(self, **kw)
