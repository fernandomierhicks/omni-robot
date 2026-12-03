// Traction control (Dec 1): when the wheels slip while the base speeds up, ask the MCU for a gentler acceleration
// (the CMD's a_cap, which the firmware already honours) and let it rise back once the floor holds. ROS-free; mcu_link
// runs it between the MCU's STATE / IMU and the CMDs it sends (design.md 2, "Safety and limits").
//
// Why the robot computer and not the firmware: the AK40-10s run in speed mode, so a spinning wheel still turns at its
// commanded speed and the wheels' own odometry says the start went fine. Two signals see it, both already sent up:
//   slip       STATE.slip, the four wheels' disagreement with any rigid motion (an X4 has one redundant wheel): one or
//              two wheels spinning, the usual case when a hard start moves the load between them. Blind to all four
//              slipping alike
//   shortfall  how far the wheels have run ahead of the body, m/s: the commanded acceleration (the firmware's ramped
//              v_cmd, differentiated, lagged by `lag` for the speed loop) less what the BNO085 measures (gravity
//              taken out by its game rotation vector, the IMU's offset from the spin centre corrected for the turn),
//              integrated, leaking away over `leak` s: all four slipping alike. A speed, not an acceleration: on a
//              hard start the body's acceleration rings +-5 m/s^2 at ~12 Hz (rollers, springs; the sim, Dec 1),
//              which integrates to little, while a real slip builds a lead that lasts
// Each counts only while the command speeds the base up (its acceleration along its velocity, > min_accel) and only
// after it has held over its trigger for `persist`: a rug edge or a threshold is a short bump (the Nov 9 bump study:
// floor edges up to 3.25 m/s^2 at 1.5 m/s).
//
// The cap: a trigger cuts it to `cut` x the acceleration being asked, and with the IMU in use to no more than `margin`
// x what the body really reached over the last ~0.1 s (the floor's grip, so one cut lands under it: the wheels stop
// running further ahead), never under `a_min`; at most once per `hold`, and again only while the lead still grows;
// `hold` after the last cut it rises at `recover` (m/s^2 per s) until it passes `a_free`, then there is no cap. Only a
// request that speeds the base up gets it (a_cap_for): stopping and slowing are never limited, because the lidar
// guard's stopping law and every ramped stop count on the full braking. Thresholds are estimates (sim), VERIFY on the
// robot's floors.
#pragma once

#include <cmath>
#include <string>

namespace omni {

struct TractionConfig {
    bool enable = true;
    double slip_trigger = 0.08;       // m/s: STATE.slip over this while accelerating is a wheel slipping
    double shortfall_trigger = 0.2;   // m/s: the wheels this far ahead of the body by the IMU (0 = IMU unused)
    double leak = 0.5;                // s: the lead's memory (drift and the IMU's bias leak away)
    double grip_tau = 0.1;            // s: the window the grip (the body's acceleration) is measured over
    double min_accel = 0.6;           // m/s^2: the triggers count only while the command asks at least this much
    double persist = 0.02;            // s: a trigger must hold this long (a bump doesn't)
    double cut = 0.7;                 // the cap becomes this x the acceleration being asked
    double margin = 0.9;              // ... and (IMU in use) at most this x the acceleration the body reaches
    double a_min = 0.8;               // m/s^2: the cap never goes under this
    double hold = 0.3;                // s: the cap holds this long after a cut (and cuts are at least this apart)
    double recover = 2.0;             // m/s^2 per s: then rises this fast
    double a_free = 4.5;              // m/s^2: a cap above this is no cap (the firmware's own limit: 2.8-4.3 adult)
    double filter_tau = 0.02;         // s: low-pass of both accelerations (the 200 Hz STATE's steps, the IMU's noise)
    double lag = 0.02;                // s: the command leads the body by this (the speed loop; bump study fit 20 ms)
    double imu_timeout = 0.1;         // s: older IMU data is none (shortfall off)
};

struct TractionStatus {
    bool enabled = false;
    bool active = false;              // a cap is in force
    double cap = 0.0;                 // m/s^2, 0 = none
    double slip = 0.0;                // m/s: STATE.slip
    double a_cmd = 0.0;               // m/s^2: the command's acceleration (filtered, lagged)
    double a_meas = 0.0;              // m/s^2: the IMU's, along the command, over the grip window
    double shortfall = 0.0;           // m/s: the wheels' lead over the body (the IMU), along the way it goes
    bool imu = false;                 // IMU data fresh and its mount known
    int events = 0;                   // cuts since start
    std::string last;                 // the last cut's cause ("slip 0.12 m/s", "shortfall 2.1 m/s^2")
    double t_last = -1.0;             // ... when (MCU s)
};

class Traction {
public:
    TractionConfig cfg;

    // the IMU's pose on base_link: position (m) and orientation (quaternion x y z w: imu_link in base_link)
    void set_imu_mount(double x, double y, double qx, double qy, double qz, double qw);
    bool has_mount() const { return mount_; }

    // every STATE: MCU time (s), the firmware's commanded velocity (odom frame), the odometry's yaw, STATE.slip and
    // whether the base controller is driving (VEL_BODY in AUTO); updates the cap
    void on_state(double t, double v_cmd_x, double v_cmd_y, double yaw, double slip, bool driving);
    // every IMU sample: MCU time (s), game rotation vector (w x y z), gyro (rad/s) and accelerometer with gravity
    // (m/s^2), both in the IMU's frame
    void on_imu(double t, const double q_wxyz[4], const double gyro[3], const double acc[3]);

    // the a_cap to send with a VEL_BODY request for (vx, vy) body m/s that asked a_cap_req (0 = none): the cap only
    // when the request would speed the base up
    double a_cap_for(double vx_body, double vy_body, double a_cap_req) const;
    double cap() const { return cap_; }          // m/s^2, +inf = none
    TractionStatus status() const;
    void reset();

private:
    void cut_to(double t, double a_asked, const std::string& why);
    double lagged_cmd(double t, double out[2]) const;

    // the command (odom frame velocity -> body frame acceleration, filtered) and its recent history for the lag
    bool have_state_ = false;
    double t_state_ = 0.0, vcx_ = 0.0, vcy_ = 0.0, yaw_ = 0.0, slip_ = 0.0;
    bool driving_ = false;
    double acmd_[2] = {0.0, 0.0};                // body frame, filtered
    static constexpr int HIST = 64;              // 0.32 s of STATE at 200 Hz
    double hist_t_[HIST]{}, hist_a_[HIST][2]{};
    int hist_n_ = 0, hist_i_ = 0;
    // the IMU (body frame at the spin centre, filtered, less its at-rest offset)
    bool mount_ = false;
    double mr_[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};   // imu_link -> base_link
    double rx_ = 0.0, ry_ = 0.0;
    bool have_imu_ = false;
    double t_imu_ = -1e9, wz_ = 0.0, alpha_ = 0.0;
    double ameas_[2] = {0.0, 0.0}, bias_[2] = {0.0, 0.0};
    double agrip_[2] = {0.0, 0.0};               // the same over grip_tau
    double lead_[2] = {0.0, 0.0};                // m/s, body frame: the command's velocity gain less the body's
    // the triggers and the cap
    double t_slip_ = -1.0, t_short_ = -1.0;      // since when each has held over its trigger (-1: not)
    double a_asked_ = 0.0, a_along_ = 0.0, short_ = 0.0, short_at_cut_ = 0.0;
    double cap_ = INFINITY;
    double t_cut_ = -1e9;
    int events_ = 0;
    std::string last_;
};

}  // namespace omni
