// racing_line: the fastest line through a known map for the omni base (Nov 27; omni::OmniFollower's, Fast mode on a
// full map). ROS-free.
//
// NavFn's plan is the shortest cheap way on the grid: it picks the route (which doors, which side of the table) but not
// the line. It hugs the inflation's edge round corners, staircases on the grid, and nothing in it knows how fast the
// robot can drive it. Here the route is kept and the line within it is chosen for time:
//   corridor  the plan resampled every ds, smoothed, and each point free to move along its normal while its clearance
//             (the distance to the nearest obstacle cell of the map) stays >= clear_min, up to max_shift
//   speed     at each point the lowest of v_max, a bend's sqrt(a_lat / curvature), the clearance's caps (clear_caps:
//             tight spots, as the follower's costmap caps) and the lidar guard's own stopping law along the line's
//             direction, and the map's speed zones (zone: the console's floor-edge bands, so it brakes before a
//             ramp's lip rather than meeting the limit there) (mode_manager's drive_guard: the free distance a circle of guard_radius travels straight
//             ahead before it meets an obstacle, minus guard_buffer, at guard_decel after guard_latency): a line
//             heading into a jamb is slow however gentle it is; then accelerating at most a_acc from the start's
//             speed and braking a_brake to rest at the goal
//   time      the sum over the line of ds / v, plus smooth x the line's summed squared second differences; minimised by moving smooth bumps of points along their normals (three
//             widths, halving steps), a move kept if the time drops; within budget_ms
// The holonomic base needs no heading along the line (heading_node turns the face as it likes), so a line is points
// only. Obstacles are the map's lethal and unknown cells (ClearGrid): the saved map, its no-go zones (the keepout
// filter writes them lethal) and what the lidar marks live.
#pragma once

#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

#include "omni_cpp/omni_follow.hpp"

namespace omni {

// the distance (m) from every cell of a grid to the nearest obstacle cell (exact Euclidean distance transform)
class ClearGrid {
public:
    ClearGrid() = default;
    // occ: row-major (row = y), true where an obstacle is; res m; (ox, oy) the corner of cell (0, 0)
    ClearGrid(const std::vector<uint8_t>& occ, int w, int h, double res, double ox, double oy);
    bool empty() const { return d_.empty(); }
    // m to the nearest obstacle cell's centre less half a cell (0 off the grid)
    double at(double x, double y) const;
    // m a circle of radius r centred at (x, y) travels along the unit (ux, uy) before it touches an obstacle (max: none
    // within max)
    double free_along(double x, double y, double ux, double uy, double r, double max) const;
    int w = 0, h = 0;
    double res = 0.05, ox = 0, oy = 0;

private:
    std::vector<float> d_;
};

struct LineConfig {
    double ds = 0.10;             // m between the line's points
    double clear_min = 0.30;      // m: a point may move only where its clearance stays this (or its plan point's)
    double max_shift = 1.2;       // m off the plan
    double v_max = 3.5;           // m/s
    double a_acc = 2.5, a_brake = 2.0, a_lat = 2.5;   // m/s^2
    double curve_span = 0.3;      // m each side over which a bend's curvature is measured (as the follower's)
    double guard_radius = 0.24, guard_buffer = 0.15, guard_decel = 2.5, guard_latency = 0.10;   // the lidar guard's law
    std::vector<std::pair<double, double>> clear_caps{{0.317, 1.0}, {0.256, 0.5}};   // clearance under d: speed cap v
    double budget_ms = 80.0;      // the optimisation's time budget
    // s per m^2 of the summed squared second differences of the points: a line that wiggles costs time though no bend
    // limit sees it; a smooth 1 m radius bend costs ~0.3 s over 3 m (Nov 27: without it the line zig-zagged, each
    // tangent aimed at open space for the guard's law, 40 reversals in 15 m; the home's line, 0 / 10 / 30 / 100: 33 /
    // 26 / 20 / 8 reversals over 0.05 rad, 9.07 / 9.00 / 8.99 / 8.95 s by the model)
    double smooth = 100.0;
    // m/s: the guard's law never plans the line below this (Nov 27): the global costmap's transient marks (a pitched
    // lidar's ramp hits, fresh obstacle-layer marks) put points at the 0.05 floor and the robot crawled ~2 s where the
    // live lidar saw nothing (rebuilt lines at the home's ramps); the live guard enforces the real law itself
    double guard_floor = 0.5;
};

struct Line {
    std::vector<P2> pts;
    std::vector<double> vlim;     // m/s: each point's own limit (no accelerating or braking: the follower brakes)
    std::vector<double> v;        // m/s: the profile (accelerating from the start's speed, braking to the goal)
    double time = 0;              // s: the line's time
    double time_plan = 0;         // s: the plan's own (resampled, unsmoothed) time by the same model (no smoothness)
    int moves = 0;                // moves kept
    bool folded = false;          // the line folded back or jumped: the resampled plan was returned instead
};

// the plan (map frame, from the robot to the goal), the robot's velocity now (map frame); zone(x, y): the map's speed
// limit there (m/s, <= 0: none)
Line racing_line(const std::vector<P2>& plan, P2 vel0, const ClearGrid& grid, const LineConfig& cfg,
                 const std::function<double(double, double)>& zone = {});

// the speed the guard's law allows with `free` m clear ahead (drive_guard.hpp's, without its creep)
double guard_speed(double free, const LineConfig& cfg);

}  // namespace omni
