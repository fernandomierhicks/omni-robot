// The drive guard (Nov 23): the lidar's last word on every twist the base is asked for, below SLAM and Nav2.
// mode_manager runs it on whoever drives (RC, the flight stick, the console, Nav2, the AI); ROS-free here.
//
// Points: every return of the last scan, plus each run of empty bins narrower than max_gap filled with virtual points
// at the nearer flank's range x cos(half the run): the blind wedges behind the robot's own posts (the lidar can't
// see a wall squarely behind it), a dropped return, glass. Wider runs are open space. The lidar sits inside the
// robot's outline, so every ray to the robot's way stays inside the way: an empty bin is the only way the way can
// hide something, and these fills cover it (a thing narrower than the wedge, in the wedge, stays unseen).
//
// The robot is a circle (radius, its outline) kept clearance off everything (Dec 14, Fernando: "the guard should not
// allow contact at all ... always at least 1 cm away", the RC included): the guard's circle is radius + clearance. For
// the asked translation it finds the free distance: how far that circle travels before it touches a point (points
// inside the outline less self_margin are the robot itself; points behind the way never count, so moving away is
// never limited). A turn while translating sweeps the way's heading over the stopping time;
// the fan's shortest way counts. Then the speed is capped to what can still stop `buffer` short after `latency` at
// `decel` (Dec 2: or the robot's braking in the way's direction, decel_dirs / decel_vals x decel_scale):
//     v = -a tau + sqrt((a tau)^2 + 2 a (free - buffer)),
// and never below touch_speed * free / buffer, so the robot creeps the last centimetres up to the clearance, never
// into it.
// The turn rate is kept. Slide (Nov 24, the default): over the cap, the part of the translation along what it would
// hit is kept and only the part into it is cut, as little as the law allows: pushed diagonally at a wall, the robot
// glides along it; square on, or past a post's edge, it slows as before; a corner takes a second pass. The normal is
// the contact's (centre to point where the circle stops, averaged over the points within 1 cm of the first: a wall's
// own normal). Whatever it sends obeys the same law along its own way (with its own turn fan), and anything still over
// is capped along its way. slide false: the whole translation is scaled, the direction kept (before Nov 24).
#pragma once

#include <cstdint>
#include <vector>

namespace omni {

struct GuardConfig {
    double radius = 0.217;        // m: the robot's outline as a circle round base_link
    double clearance = 0.0;       // m: kept between the outline and anything seen (the guard's circle: radius + this)
    double buffer = 0.10;         // m: where a full-speed stop ends, short of the obstacle
    double decel = 2.5;           // m/s^2: the braking the speed law assumes (the firmware brakes harder)
    double latency = 0.10;        // s: from a lower limit to the wheels braking (tick, link, jerk ramp, motors)
    double touch_speed = 0.05;    // m/s: the creep at the buffer, falling to 0 at the clearance
    double self_margin = 0.01;    // m: points this far inside the outline (radius) are the robot's own structure
    double max_fan_deg = 90.0;    // deg: the most a turn sweeps the way's heading
    double moving_margin = 0.10;  // m/s: limit_moving acts when the measured motion is this far over the law (<0: off)
    bool slide = true;            // cut only the part into what it would hit (false: scale it all)
    // s a turn sweeps the way over; < 0: the whole stop (latency + v / decel), for a driver holding a body-fixed twist
    // (a stick held while turning). A closed-loop driver that resends its world-fixed way every cycle (Nav2) turns
    // the body under a fixed way: only the latency's turn sweeps it (mode_manager guard_world_fan, Nov 27)
    double fan_time = -1.0;
    // Dec 2: the robot's own braking by direction (body frame, deg from forward 0..180, mirrored left/right; the
    // firmware's table, fw_params ACCEL_DIRS / ACCEL_VALS, which it brakes at in every profile since Dec 2) x
    // decel_scale; empty: `decel` in every direction. The way's direction picks the braking the law assumes
    std::vector<double> decel_dirs, decel_vals;
    double decel_scale = 0.8;
    double decel_max = 1e9;       // m/s^2: no braking assumed above this (the arm-out cap: the firmware brakes at it)
    double decel_at(double ux, double uy) const;
};

struct GuardPoint {
    double x, y;                  // m
};

struct GuardResult {
    double vx = 0.0, vy = 0.0, wz = 0.0;   // the twist to send
    double asked = 0.0;                    // m/s: the asked translation's speed
    double limit = 1e9;                    // m/s: the cap for the asked way (1e9: none; a slide may beat it)
    double free = 1e9;                     // m: the asked way's free distance (1e9: past the look-ahead)
    bool limited = false;                  // the translation was cut (slowed or slid)
};

// A scan's points in its own frame (angles from angle_min by angle_inc, ranges outside [range_min, range_max] or not
// finite are empty), with each run of empty bins narrower than max_gap (rad) filled as above. full_turn: the bins
// wrap round (a 360 deg scan), so a run may cross the array's ends.
std::vector<GuardPoint> guard_scan_points(const std::vector<float>& ranges, double angle_min, double angle_inc,
                                          double range_min, double range_max, double max_gap, bool full_turn,
                                          int* n_filled = nullptr);

class DriveGuard {
public:
    GuardConfig cfg;

    void set_points(std::vector<GuardPoint> p) { pts_ = std::move(p); }   // base_link, now
    const std::vector<GuardPoint>& points() const { return pts_; }

    // m the guard's circle (radius + clearance) can travel along the unit direction (ux, uy) before it touches a point
    // (1e9: never); nx, ny: the
    // contact's unit normal, toward the obstacle (the direction itself when nothing is met)
    double free_distance(double ux, double uy, double* nx = nullptr, double* ny = nullptr) const;
    // the speed law: the most speed that still stops buffer short of `free` m, braking at `decel` (or at a)
    double allowed_speed(double free) const { return allowed_speed(free, cfg.decel); }
    double allowed_speed(double free, double a) const;
    // the translation (vx, vy) with turn wz obeys the law along its way
    bool safe(double vx, double vy, double wz) const;
    // the asked body twist, capped
    GuardResult limit(double vx, double vy, double wz) const;
    // Dec 4 (v13 final, a head-on person: the follower's command swung round them, each new way read clear, and the
    // robot's own motion, still 0.5 m/s into them, never braked): limit() as above, then, if the robot's measured
    // translation (mvx, mvy) can't stop buffer short along its own way, no part of the command into that obstacle is
    // kept (and the rest capped along its way), so the firmware brakes the motion into it at its full rate
    GuardResult limit_moving(double vx, double vy, double wz, double mvx, double mvy) const;

private:
    struct Way {
        double free = 1e9, nx = 0.0, ny = 0.0;   // the turn fan's shortest way and its contact normal
    };
    Way way(double vx, double vy, double wz) const;
    std::vector<GuardPoint> pts_;
};

}  // namespace omni
