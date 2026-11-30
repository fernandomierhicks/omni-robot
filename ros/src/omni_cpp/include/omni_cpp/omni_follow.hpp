// omni_follow: a holonomic path follower for the omni base (Nov 27; the core of the Nav2 controller plugin
// omni::OmniFollower, src/omni_follower_node.cpp). ROS-free.
//
// Why: MPPI chose 0.3-1 m/s in the home's rooms and doorways whatever its critics, and Regulated Pure Pursuit (a car's
// follower: it turns to steer) cut corners into doorway jambs and stopped (world:=course / home, Nov 27). The omni base
// can move in any direction, so this follower only picks a velocity vector:
//   direction  toward a look-ahead point on the plan, la_time x the speed ahead (la_min..la_max): it rejoins the plan
//              from wherever it is and rounds corners within the look-ahead
//   speed      the lowest of v_max (and Nav2's speed limit); for every point of the plan ahead, the speed that still
//              slows in time (a_brake) to what its bend allows sideways (sqrt(a_lat / curvature)) and to its clearance
//              cap (the plugin's costmap: tight spots); the goal's sqrt(2 a_brake d) and goal_kp x d
//   a line     (racing_line.hpp, Nov 27) set_path with each point's own speed limit: the speed also stays under
//              those, and the direction is the line's own (its tangent a lead_time ahead, plus track_kp x the
//              offset back onto it): the optimised line keeps its way clear for the lidar guard, a look-ahead chord
//              would cut inside it toward the jamb
//   turn       none of its own (heading_node faces the way it goes, then the goal's heading); within goal_turn_dist
//              of the goal a P turn onto the goal's heading, for an agnostic heading_node
#pragma once

#include <functional>
#include <string>
#include <vector>

namespace omni {

struct FollowConfig {
    double v_max = 3.5;           // m/s
    double a_brake = 2.0;         // m/s^2: slowing for bends, tight spots and the goal
    double a_lat = 2.5;           // m/s^2: sideways in a bend
    double a_acc = 0.0;           // m/s^2: the speed rises at most this fast (0: no limit of its own; Nov 27, the
    double period = 0.05;         // smooth profile: with a_brake low too it peaks lower between close tight spots
                                  // instead of sprinting and braking); s between steps (the controller's rate)
    double la_time = 0.5;         // s of the speed: the look-ahead
    double la_min = 0.3, la_max = 1.5;   // m
    double curve_span = 0.3;      // m each side over which a bend's curvature is measured
    double goal_kp = 2.0;         // 1/s: the last bit to the goal
    double goal_turn_dist = 1.0;  // m: the P turn onto the goal's heading within this
    double turn_kp = 2.5, turn_max = 2.5;   // 1/s, rad/s
    double lead_time = 0.1;       // s of the speed: a line's tangent this far ahead
    double track_kp = 2.0;        // 1/s: back onto a line (its sideways part at most track_max x the speed)
    double track_max = 0.6;
};

struct FollowCmd {
    double vx = 0, vy = 0, wz = 0;   // m/s in the world (the plan's frame), rad/s
    double speed = 0;                // m/s
    std::string why;                 // what set the speed
    double goal_dist = 0;            // m of path left
    double s = 0, off = 0;           // m: the nearest point's arc length, the robot's distance from it
    double vlim = -1;                // m/s: a line's own limit at the nearest point (-1: a plan)
};

struct P2 { double x, y; };

class OmniFollow {
public:
    explicit OmniFollow(FollowConfig c = {}) : cfg(c) {}
    // the plan (its frame: the robot's pose's), the goal's heading in it
    void set_path(std::vector<P2> pts, double goal_yaw);
    // a line: the points and each one's own speed limit (m/s)
    void set_line(std::vector<P2> pts, std::vector<double> vlim, double goal_yaw);
    bool is_line() const { return !vlim_.empty(); }
    const std::vector<P2>& points() const { return pts_; }
    size_t nearest() const { return near_; }       // the point nearest the robot at the last step
    // the command for the robot at (x, y, yaw); clear_cap(x, y): the top speed the clearance there allows (m/s)
    FollowCmd step(double x, double y, double yaw, double speed_limit,
                   const std::function<double(double, double)>& clear_cap) ;
    bool has_path() const { return pts_.size() >= 2; }

    FollowConfig cfg;

private:
    P2 at(double s) const;                 // the point at arc length s
    double curvature(size_t k) const;
    std::vector<P2> pts_;
    std::vector<double> s_;                // arc length at each point
    std::vector<double> vlim_;             // a line's own limits (empty: a plan)
    double goal_yaw_ = 0;
    size_t near_ = 0;                      // the nearest point last time
    double v_prev_ = 0;                    // the speed last asked (a_acc)
};

}  // namespace omni
