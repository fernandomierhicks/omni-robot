#include "omni_cpp/omni_follow.hpp"

#include <algorithm>
#include <cmath>

namespace omni {

namespace {
constexpr double kPiF = 3.14159265358979323846;
double wrapf(double a) {
    double m = std::fmod(a + kPiF, 2.0 * kPiF);
    if (m < 0) m += 2.0 * kPiF;
    return m - kPiF;
}
}  // namespace

void OmniFollow::set_path(std::vector<P2> pts, double goal_yaw) {
    pts_ = std::move(pts);
    goal_yaw_ = goal_yaw;
    s_.assign(pts_.size(), 0.0);
    for (size_t k = 1; k < pts_.size(); ++k)
        s_[k] = s_[k - 1] + std::hypot(pts_[k].x - pts_[k - 1].x, pts_[k].y - pts_[k - 1].y);
    near_ = 0;
    vlim_.clear();
}

void OmniFollow::set_line(std::vector<P2> pts, std::vector<double> vlim, double goal_yaw) {
    set_path(std::move(pts), goal_yaw);
    vlim_ = std::move(vlim);
    if (vlim_.size() != pts_.size()) vlim_.clear();
}

P2 OmniFollow::at(double s) const {
    if (s <= 0.0) return pts_.front();
    if (s >= s_.back()) return pts_.back();
    size_t k = std::upper_bound(s_.begin(), s_.end(), s) - s_.begin();
    double seg = s_[k] - s_[k - 1], u = seg > 1e-9 ? (s - s_[k - 1]) / seg : 0.0;
    return {pts_[k - 1].x + u * (pts_[k].x - pts_[k - 1].x), pts_[k - 1].y + u * (pts_[k].y - pts_[k - 1].y)};
}

double OmniFollow::curvature(size_t k) const {
    P2 a = at(s_[k] - cfg.curve_span), b = pts_[k], c = at(s_[k] + cfg.curve_span);
    double h1 = std::atan2(b.y - a.y, b.x - a.x), h2 = std::atan2(c.y - b.y, c.x - b.x);
    double len = std::hypot(b.x - a.x, b.y - a.y) + std::hypot(c.x - b.x, c.y - b.y);
    return len > 1e-6 ? std::fabs(wrapf(h2 - h1)) / (0.5 * len) : 0.0;
}

FollowCmd OmniFollow::step(double x, double y, double yaw, double speed_limit,
                           const std::function<double(double, double)>& clear_cap) {
    FollowCmd out;
    if (pts_.size() < 2) return out;
    // the nearest point: searched on from last time (a 3 m window), or everywhere when far from it
    size_t best = near_;
    double bd = 1e18;
    size_t k_end = pts_.size();
    for (size_t k = near_; k < k_end && s_[k] <= s_[near_] + 3.0; ++k) {
        double d = std::hypot(pts_[k].x - x, pts_[k].y - y);
        if (d < bd) bd = d, best = k;
    }
    if (bd > 0.5)
        for (size_t k = 0; k < k_end; ++k) {
            double d = std::hypot(pts_[k].x - x, pts_[k].y - y);
            if (d < bd) bd = d, best = k;
        }
    near_ = best;
    double s0 = s_[best];
    out.s = s0, out.off = bd;
    if (!vlim_.empty()) out.vlim = vlim_[best];
    double left = s_.back() - s0 + 0.0;
    P2 goal = pts_.back();
    double d_goal = std::max(left, std::hypot(goal.x - x, goal.y - y) * (left < 0.3 ? 1.0 : 0.0));
    out.goal_dist = d_goal;

    double v = cfg.v_max;
    out.why = "top speed";
    if (speed_limit > 0.0 && speed_limit < v) v = speed_limit, out.why = "speed limit";
    // every point ahead: slow in time for its bend and its clearance
    double reach = v * v / (2.0 * cfg.a_brake) + cfg.curve_span;
    for (size_t k = best; k < pts_.size() && s_[k] - s0 <= reach; ++k) {
        double ds = s_[k] - s0;
        double kap = curvature(k);
        double vb = kap > 1e-3 ? std::sqrt(cfg.a_lat / kap) : cfg.v_max;
        double vc = clear_cap ? clear_cap(pts_[k].x, pts_[k].y) : cfg.v_max;
        double vk = std::min(vb, vc);
        if (!vlim_.empty()) vk = std::min(vk, vlim_[k]);
        double allow = std::sqrt(vk * vk + 2.0 * cfg.a_brake * ds);
        if (allow < v)
            v = allow, out.why = !vlim_.empty() && vlim_[k] < std::min(vb, vc) ? "the line ahead"
                                 : vb < vc ? "a bend ahead" : "a tight spot ahead";
    }
    double vg = std::min(std::sqrt(2.0 * cfg.a_brake * d_goal), cfg.goal_kp * d_goal);
    if (vg < v) v = vg, out.why = "the goal";
    if (cfg.a_acc > 0.0 && v > v_prev_ + cfg.a_acc * cfg.period) v = v_prev_ + cfg.a_acc * cfg.period, out.why = "accelerating";
    v_prev_ = v;
    double la = std::clamp(v * cfg.la_time, cfg.la_min, cfg.la_max);
    double n = 0.0;
    if (!vlim_.empty() && left > cfg.la_min) {
        // along the line: its tangent a little ahead, plus the way back onto it
        size_t a = best > 0 ? best - 1 : 0, b = std::min(best + 1, pts_.size() - 1);
        P2 foot = pts_[best];
        double fd = 1e18;
        for (size_t j = a; j < b; ++j) {               // the nearest point on the segments round the nearest point
            double ex = pts_[j + 1].x - pts_[j].x, ey = pts_[j + 1].y - pts_[j].y, L2 = ex * ex + ey * ey;
            double u = L2 > 1e-12 ? std::clamp(((x - pts_[j].x) * ex + (y - pts_[j].y) * ey) / L2, 0.0, 1.0) : 0.0;
            P2 f{pts_[j].x + u * ex, pts_[j].y + u * ey};
            double d = std::hypot(f.x - x, f.y - y);
            if (d < fd) fd = d, foot = f;
        }
        double sl = s0 + std::max(v * cfg.lead_time, 0.05);
        P2 t0 = at(sl), t1 = at(sl + 0.1);
        double tx = t1.x - t0.x, ty = t1.y - t0.y, tn = std::hypot(tx, ty);
        if (tn > 1e-9) tx /= tn, ty /= tn;
        double cx = cfg.track_kp * (foot.x - x), cy = cfg.track_kp * (foot.y - y), cn = std::hypot(cx, cy);
        double cmax = cfg.track_max * std::max(v, 0.2);
        if (cn > cmax) cx *= cmax / cn, cy *= cmax / cn;
        double wx = v * tx + cx, wy = v * ty + cy;
        n = std::hypot(wx, wy);
        if (n > 1e-6) out.vx = v * wx / n, out.vy = v * wy / n;
    } else {
        // toward the look-ahead point (the goal itself at the end)
        P2 c = left <= la ? goal : at(s0 + la);
        double dx = c.x - x, dy = c.y - y;
        n = std::hypot(dx, dy);
        if (n > 1e-6) out.vx = v * dx / n, out.vy = v * dy / n;
    }
    out.speed = n > 1e-6 ? v : 0.0;
    if (d_goal < cfg.goal_turn_dist)
        out.wz = std::clamp(cfg.turn_kp * wrapf(goal_yaw_ - yaw), -cfg.turn_max, cfg.turn_max);
    return out;
}

}  // namespace omni
