#include "omni_cpp/heading.hpp"

#include <algorithm>

namespace omni {

namespace {

double wrap(double a) {                        // Python's (a + pi) % (2 pi) - pi
    double m = std::fmod(a + kPi, 2.0 * kPi);
    if (m < 0) m += 2.0 * kPi;
    return m - kPi;
}

double ramp(double x, double lo, double hi) { return std::min(1.0, std::max(0.0, (x - lo) / (hi - lo))); }

}  // namespace

bool heading_mode_ok(const std::string& m) {
    return m == "agnostic" || m == "forward" || m == "axis" || m == "spinning";
}

void HeadingShaper::on_odom(double t, double x, double y, double yaw, double wz) {
    if (has_xy_) travelled_ += std::hypot(x - x_, y - y_);
    x_ = x, y_ = y, has_xy_ = true;
    odom_t_ = t, odom_yaw_ = yaw, odom_wz_ = wz, has_odom_ = true;
}

void HeadingShaper::on_plan(double t, double length, std::optional<double> goal_yaw) {
    plan_t_ = t, plan_len_ = length, plan_travelled_ = travelled_, has_plan_ = true;
    goal_yaw_ = goal_yaw;
}

Cmd3 HeadingShaper::on_cmd(double t, double vx, double vy, double wz) {
    if (cfg.mode == "agnostic" || !has_odom_) {
        has_cmd_ = false;
        double k = goal_scale(t, std::hypot(vx, vy));
        return {vx * k, vy * k, wz};
    }
    bool fresh = !active(t);
    if (fresh) w_out_ = wz, t_out = t, axis_q_ = NAN;   // a new drive: take over from Nav2's rate, then ramp
    double yaw = yaw_at(t), c = std::cos(yaw), s = std::sin(yaw);
    vox_ = c * vx - s * vy, voy_ = s * vx + c * vy;
    if (fresh || !has_course_ || cfg.course_tau <= 0.0) {
        vcx_ = vox_, vcy_ = voy_, has_course_ = true;
    } else {
        double a = std::min(1.0, std::max(0.0, t - t_cmd_) / cfg.course_tau);
        vcx_ += a * (vox_ - vcx_), vcy_ += a * (voy_ - vcy_);
    }
    w_nav_ = wz;
    t_cmd_ = t, has_cmd_ = true;
    return *step(t);
}

double HeadingShaper::yaw_at(double t) const { return odom_yaw_ + odom_wz_ * (t - odom_t_); }

std::optional<double> HeadingShaper::path_course() const {
    if (path_.size() < 2 || !has_xy_) return std::nullopt;
    size_t seg = 0;
    double best = 1e18, fu = 0.0;
    for (size_t j = 0; j + 1 < path_.size(); ++j) {      // the nearest point on the path's segments
        double ax = path_[j].first, ay = path_[j].second;
        double ex = path_[j + 1].first - ax, ey = path_[j + 1].second - ay, l2 = ex * ex + ey * ey;
        double u = l2 > 1e-12 ? std::min(1.0, std::max(0.0, ((x_ - ax) * ex + (y_ - ay) * ey) / l2)) : 0.0;
        double d = std::hypot(ax + u * ex - x_, ay + u * ey - y_);
        if (d < best) best = d, seg = j, fu = u;
    }
    if (best > cfg.path_reach) return std::nullopt;
    double fx = path_[seg].first + fu * (path_[seg + 1].first - path_[seg].first);
    double fy = path_[seg].second + fu * (path_[seg + 1].second - path_[seg].second);
    double look = std::max(cfg.course_look, std::hypot(vox_, voy_) * cfg.course_look_time), left = look;
    double px = fx, py = fy;
    for (size_t j = seg + 1; j < path_.size() && left > 0.0; ++j) {   // look m on along the path
        double dx = path_[j].first - px, dy = path_[j].second - py, l = std::hypot(dx, dy);
        if (l >= left) {
            px += dx * left / l, py += dy * left / l, left = 0.0;
        } else {
            px = path_[j].first, py = path_[j].second, left -= l;
        }
    }
    if (std::hypot(px - fx, py - fy) < 0.15) return std::nullopt;   // the path's end: nothing ahead to face
    return std::atan2(py - fy, px - fx);
}

double HeadingShaper::course(double t) const {
    auto pc = path_course();
    double c = pc ? *pc : std::atan2(vcy_, vcx_);
    if (cfg.mode != "axis") return c;
    double yaw = yaw_at(t);
    if (std::isnan(axis_q_) || std::fabs(wrap(yaw - (c + axis_q_ * kPi / 2.0))) > kPi / 4.0 + cfg.axis_hold)
        axis_q_ = std::floor(wrap(yaw - c) / (kPi / 2.0) + 0.5);     // the nearest axis
    return wrap(c + axis_q_ * kPi / 2.0);
}

std::optional<double> HeadingShaper::goal_distance(double t) const {
    if (!has_plan_ || t - plan_t_ > cfg.plan_stale) return std::nullopt;
    return std::max(0.0, plan_len_ - (travelled_ - plan_travelled_));
}

double HeadingShaper::goal_scale(double t, double v) const {
    auto d = goal_distance(t);
    if (cfg.goal_brake <= 0.0 || !d || v <= 1e-9) return 1.0;
    double cap = std::max(cfg.goal_v_min, std::sqrt(2.0 * cfg.goal_brake * std::max(0.0, *d - cfg.goal_margin)));
    return std::min(1.0, cap / v);
}

bool HeadingShaper::active(double t) const {
    return cfg.mode != "agnostic" && has_cmd_ && t - t_cmd_ <= cfg.stale;
}

namespace {
double seg_dist(double px, double py, const Edge& e) {
    double dx = e.bx - e.ax, dy = e.by - e.ay, l2 = dx * dx + dy * dy;
    double u = l2 > 1e-12 ? std::min(1.0, std::max(0.0, ((px - e.ax) * dx + (py - e.ay) * dy) / l2)) : 0.0;
    return std::hypot(px - e.ax - u * dx, py - e.ay - u * dy);
}
}  // namespace

std::optional<double> HeadingShaper::crossing_yaw(double t, double ref) const {
    if (!cfg.cross || edges_.empty() || !has_xy_) return std::nullopt;
    double v = std::hypot(vox_, voy_);
    double look = v > 0.05 ? std::max(cfg.cross_min, v * cfg.cross_time) : 0.0;
    int n = (int)std::ceil(look / 0.05);
    double best = 1e18;
    std::optional<double> want;
    for (const auto& e : edges_) {
        if (e.height < cfg.cross_height) continue;
        bool near = seg_dist(x_, y_, e) < cfg.cross_reach;
        for (int i = 1; !near && i <= n; ++i) {
            double s = look * i / n;
            near = seg_dist(x_ + vox_ / v * s, y_ + voy_ / v * s, e) < cfg.cross_reach;
        }
        double d = seg_dist(x_, y_, e);
        if (!near || d >= best) continue;
        best = d;
        double n_ang = std::atan2(e.by - e.ay, e.bx - e.ax) + kPi / 2.0;
        double q = std::floor(wrap(ref - n_ang) / (kPi / 2.0) + 0.5);
        want = wrap(n_ang + q * kPi / 2.0);
    }
    (void)t;
    return want;
}

std::optional<double> HeadingShaper::crossing_target(double t) const {
    if (cfg.mode == "agnostic" || !has_odom_) return std::nullopt;
    double ref = yaw_at(t);
    if ((cfg.mode == "forward" || cfg.mode == "axis") && std::hypot(vox_, voy_) > cfg.slow_lo) ref = course(t);
    return crossing_yaw(t, ref);
}

double HeadingShaper::target_rate(double t) const {
    auto d = goal_distance(t);
    if (cfg.mode != "agnostic") {                      // a square crossing comes before every other wish
        double yaw = yaw_at(t);
        auto cy = crossing_target(t);
        if (cy) {
            double e = wrap(*cy - yaw);
            double w = std::min({cfg.turn_max, cfg.gain * std::fabs(e), std::sqrt(2.0 * cfg.yaw_accel * std::fabs(e))});
            return std::copysign(w, e);
        }
    }
    bool fwd = cfg.mode == "forward" || cfg.mode == "axis";
    if (fwd && d && goal_yaw_) {   // the face onto the goal's heading over the last of the path
        double kg = 1.0 - ramp(*d, cfg.settle_lo, cfg.settle_hi);
        double kv = ramp(std::hypot(vox_, voy_), cfg.slow_lo, cfg.slow_hi);
        if (kv <= 0.0 && kg <= 0.0) return w_nav_;
        double yaw = yaw_at(t);
        double e_goal = wrap(*goal_yaw_ - yaw);
        double e = kv > 0.0 ? wrap(course(t) - yaw) : e_goal;
        e = wrap(e + kg * wrap(e_goal - e));
        double w = std::min({cfg.turn_max, cfg.gain * std::fabs(e), std::sqrt(2.0 * cfg.yaw_accel * std::fabs(e))});
        return w_nav_ + std::max(kv, kg) * (std::copysign(w, e) - w_nav_);
    }
    double k = d ? ramp(*d, cfg.handback_lo, cfg.handback_hi) : 0.0;
    double mine;
    if (fwd) {
        k *= ramp(std::hypot(vox_, voy_), cfg.slow_lo, cfg.slow_hi);
        if (k <= 0.0) return w_nav_;
        double e = wrap(course(t) - yaw_at(t));
        // proportional, and never faster than it can stop at the heading with yaw_accel
        double w = std::min({cfg.turn_max, cfg.gain * std::fabs(e), std::sqrt(2.0 * cfg.yaw_accel * std::fabs(e))});
        mine = std::copysign(w, e);
    } else {
        mine = cfg.spin_rate;
    }
    return w_nav_ + k * (mine - w_nav_);
}

std::optional<Cmd3> HeadingShaper::step(double t) {
    if (!active(t)) return std::nullopt;
    double w_t = target_rate(t);
    double a = cfg.yaw_accel * std::min(0.1, std::max(0.0, t - t_out));
    w_out_ += std::min(a, std::max(-a, w_t - w_out_));
    t_out = t;
    double yaw = yaw_at(t) + w_out_ * (cfg.lead + 0.5 * cfg.period), c = std::cos(yaw), s = std::sin(yaw);
    double k = goal_scale(t, std::hypot(vox_, voy_));
    return Cmd3{k * (c * vox_ + s * voy_), k * (-s * vox_ + c * voy_), w_out_};
}

}  // namespace omni
