// Traction control: see traction.hpp.
#include "omni_cpp/traction.hpp"

#include <algorithm>
#include <cstdio>

namespace omni {

namespace {
constexpr double G = 9.80665;
}

void Traction::reset() {
    TractionConfig c = cfg;
    bool m = mount_;
    double mr[3][3], rx = rx_, ry = ry_;
    std::copy(&mr_[0][0], &mr_[0][0] + 9, &mr[0][0]);
    *this = Traction();
    cfg = c, mount_ = m, rx_ = rx, ry_ = ry;
    std::copy(&mr[0][0], &mr[0][0] + 9, &mr_[0][0]);
}

void Traction::set_imu_mount(double x, double y, double qx, double qy, double qz, double qw) {
    double n = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (!(n > 1e-9) || !std::isfinite(x) || !std::isfinite(y)) return;
    qx /= n, qy /= n, qz /= n, qw /= n;
    mr_[0][0] = 1 - 2 * (qy * qy + qz * qz), mr_[0][1] = 2 * (qx * qy - qz * qw), mr_[0][2] = 2 * (qx * qz + qy * qw);
    mr_[1][0] = 2 * (qx * qy + qz * qw), mr_[1][1] = 1 - 2 * (qx * qx + qz * qz), mr_[1][2] = 2 * (qy * qz - qx * qw);
    mr_[2][0] = 2 * (qx * qz - qy * qw), mr_[2][1] = 2 * (qy * qz + qx * qw), mr_[2][2] = 1 - 2 * (qx * qx + qy * qy);
    rx_ = x, ry_ = y;
    mount_ = true;
}

double Traction::lagged_cmd(double t, double out[2]) const {
    // the newest sample at or before t (the oldest kept if the history is shorter than the lag)
    out[0] = acmd_[0], out[1] = acmd_[1];
    for (int k = 0; k < hist_n_; ++k) {
        int i = (hist_i_ - 1 - k + HIST) % HIST;
        out[0] = hist_a_[i][0], out[1] = hist_a_[i][1];
        if (hist_t_[i] <= t + 1e-9) break;
    }
    return std::hypot(out[0], out[1]);
}

void Traction::cut_to(double t, double a_asked, const std::string& why) {
    if (t - t_cut_ < cfg.hold) return;
    double c = cfg.cut * std::min(cap_, a_asked);
    bool imu_ok = mount_ && have_imu_ && t - t_imu_ < cfg.imu_timeout && cfg.shortfall_trigger > 0.0;
    if (imu_ok) c = std::min(c, cfg.margin * std::max(a_along_, 0.0));     // the grip the floor gives
    cap_ = std::max(cfg.a_min, c);
    t_cut_ = t;
    ++events_;
    last_ = why;
}

void Traction::on_state(double t, double vx, double vy, double yaw, double slip, bool driving) {
    slip_ = std::isfinite(slip) ? slip : 0.0;
    driving_ = driving;
    if (!have_state_ || !(t > t_state_) || t - t_state_ > 0.1) {      // the first, or after a gap: start the filters over
        have_state_ = true;
        t_state_ = t, vcx_ = vx, vcy_ = vy, yaw_ = yaw;
        acmd_[0] = acmd_[1] = 0.0;
        hist_n_ = 0;
        t_slip_ = t_short_ = -1.0;
        return;
    }
    double dt = t - t_state_;
    double ax = (vx - vcx_) / dt, ay = (vy - vcy_) / dt;              // odom frame
    double c = std::cos(yaw), s = std::sin(yaw);
    double k = dt / (cfg.filter_tau + dt);
    acmd_[0] += k * ((c * ax + s * ay) - acmd_[0]);                    // body frame, as the IMU measures it
    acmd_[1] += k * ((-s * ax + c * ay) - acmd_[1]);
    hist_t_[hist_i_] = t, hist_a_[hist_i_][0] = acmd_[0], hist_a_[hist_i_][1] = acmd_[1];
    hist_i_ = (hist_i_ + 1) % HIST;
    hist_n_ = std::min(hist_n_ + 1, HIST);
    t_state_ = t, vcx_ = vx, vcy_ = vy, yaw_ = yaw;

    double a_now = std::hypot(acmd_[0], acmd_[1]);
    double lag[2];
    double a_ref = lagged_cmd(t - cfg.lag, lag);
    a_asked_ = a_now;
    // speeding up: the command's acceleration along its own velocity (from rest: any)
    double vbx = c * vx + s * vy, vby = -s * vx + c * vy, sp = std::hypot(vbx, vby);
    double a_up = sp > 0.05 ? (acmd_[0] * vbx + acmd_[1] * vby) / sp : a_now;
    bool speeding = driving && a_up > cfg.min_accel;
    bool imu_ok = mount_ && have_imu_ && t - t_imu_ < cfg.imu_timeout;
    // the wheels' lead over the body: what the command gained less what the body did, leaking away
    bool rest = sp < 0.01 && a_now < 0.05;
    if (!imu_ok || !driving || rest) {
        lead_[0] = lead_[1] = 0.0;
    } else {
        double keep = 1.0 - dt / (cfg.leak + dt);
        lead_[0] = (lead_[0] + (lag[0] - ameas_[0]) * dt) * keep;
        lead_[1] = (lead_[1] + (lag[1] - ameas_[1]) * dt) * keep;
    }
    a_along_ = short_ = 0.0;
    if (imu_ok) {
        double ux = 0.0, uy = 0.0;                                     // the way it goes (else the way it's pushed)
        if (sp > 0.05) ux = vbx / sp, uy = vby / sp;
        else if (a_ref > 1e-6) ux = lag[0] / a_ref, uy = lag[1] / a_ref;
        short_ = std::max(0.0, lead_[0] * ux + lead_[1] * uy);
        if (a_ref > 1e-6) a_along_ = (agrip_[0] * lag[0] + agrip_[1] * lag[1]) / a_ref;
    }
    bool slip_on = speeding && slip_ > cfg.slip_trigger;
    bool short_on = speeding && cfg.shortfall_trigger > 0.0 && short_ > cfg.shortfall_trigger;
    if (cfg.shortfall_trigger <= 0.0 || short_ < cfg.shortfall_trigger) short_at_cut_ = 0.0;
    t_slip_ = slip_on ? (t_slip_ < 0.0 ? t : t_slip_) : -1.0;
    t_short_ = short_on ? (t_short_ < 0.0 ? t : t_short_) : -1.0;
    if (!cfg.enable) {
        cap_ = INFINITY;
        return;
    }
    char why[64];
    if (t_slip_ >= 0.0 && t - t_slip_ >= cfg.persist - 1e-9) {
        std::snprintf(why, sizeof why, "slip %.2f m/s", slip_);
        cut_to(t, a_now, why);
    } else if (t_short_ >= 0.0 && t - t_short_ >= cfg.persist - 1e-9 && short_ > short_at_cut_ + 0.05) {
        // the wheels ahead and (after a cut) still pulling further ahead: under the last cap the lead shrinks
        std::snprintf(why, sizeof why, "wheels %.2f m/s ahead", short_);
        if (t - t_cut_ >= cfg.hold) short_at_cut_ = short_;
        cut_to(t, std::max(a_now, a_ref), why);
    }
    // the cap comes back only once neither trigger holds (the wheels have caught up)
    if (std::isfinite(cap_) && t - t_cut_ >= cfg.hold && t_slip_ < 0.0 && t_short_ < 0.0) {
        cap_ += cfg.recover * dt;
        if (cap_ >= cfg.a_free) cap_ = INFINITY;
    }
}

void Traction::on_imu(double t, const double q[4], const double gyro[3], const double acc[3]) {
    if (!mount_) return;
    double w = q[0], x = q[1], y = q[2], z = q[3];
    double n = std::sqrt(w * w + x * x + y * y + z * z);
    if (!(n > 1e-9)) return;
    w /= n, x /= n, y /= n, z /= n;
    // gravity in the IMU's frame: the world's up (the game rotation vector's z) is R's third row
    double up[3] = {2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)};
    double a[3] = {acc[0] - G * up[0], acc[1] - G * up[1], acc[2] - G * up[2]};
    double ab[3], wb[3];
    for (int r = 0; r < 3; ++r) {
        ab[r] = mr_[r][0] * a[0] + mr_[r][1] * a[1] + mr_[r][2] * a[2];
        wb[r] = mr_[r][0] * gyro[0] + mr_[r][1] * gyro[1] + mr_[r][2] * gyro[2];
    }
    double dt = t - t_imu_;
    bool cont = have_imu_ && dt > 0.0 && dt < 0.1;
    double wz = wb[2];
    if (cont) {
        double k = dt / (cfg.filter_tau + dt);
        alpha_ += k * ((wz - wz_) / dt - alpha_);
    } else {
        alpha_ = 0.0;
    }
    // the spin centre's acceleration: the IMU's less the turn's (alpha x r + w x (w x r))
    double cx = ab[0] - (-alpha_ * ry_ - wz * wz * rx_);
    double cy = ab[1] - (alpha_ * rx_ - wz * wz * ry_);
    // at rest (nothing commanded, not turning) whatever it reads is its offset: a tilted mount, the accelerometer's
    // bias, the game vector's tilt error
    bool rest = have_state_ && std::hypot(vcx_, vcy_) < 0.01 && std::hypot(acmd_[0], acmd_[1]) < 0.05 &&
                std::fabs(wz) < 0.05;
    if (cont && rest) {
        double kb = dt / (1.0 + dt);
        bias_[0] += kb * (cx - bias_[0]);
        bias_[1] += kb * (cy - bias_[1]);
    }
    if (cont) {
        double k = dt / (cfg.filter_tau + dt), kg = dt / (cfg.grip_tau + dt);
        ameas_[0] += k * ((cx - bias_[0]) - ameas_[0]);
        ameas_[1] += k * ((cy - bias_[1]) - ameas_[1]);
        agrip_[0] += kg * ((cx - bias_[0]) - agrip_[0]);
        agrip_[1] += kg * ((cy - bias_[1]) - agrip_[1]);
    } else {
        ameas_[0] = agrip_[0] = cx - bias_[0], ameas_[1] = agrip_[1] = cy - bias_[1];
    }
    wz_ = wz;
    t_imu_ = t;
    have_imu_ = true;
}

double Traction::a_cap_for(double vx, double vy, double req) const {
    if (!cfg.enable || !std::isfinite(cap_) || !have_state_) return req;
    double c = std::cos(yaw_), s = std::sin(yaw_);
    double dx = c * vx - s * vy - vcx_, dy = s * vx + c * vy - vcy_;    // the change asked, odom frame
    double sp = std::hypot(vcx_, vcy_);
    // speeding up (or setting off): not reducing the speed it has. Slowing or stopping keeps the full braking
    bool speeding = sp < 0.05 ? std::hypot(dx, dy) > 1e-6 : dx * vcx_ + dy * vcy_ >= 0.0;
    if (!speeding) return req;
    return req > 0.0 ? std::min(req, cap_) : cap_;
}

TractionStatus Traction::status() const {
    TractionStatus s;
    s.enabled = cfg.enable;
    s.active = cfg.enable && std::isfinite(cap_);
    s.cap = s.active ? cap_ : 0.0;
    s.slip = slip_;
    double lag[2];
    s.a_cmd = lagged_cmd(t_state_ - cfg.lag, lag);
    s.a_meas = a_along_;
    s.shortfall = short_;
    s.imu = mount_ && have_imu_ && t_state_ - t_imu_ < cfg.imu_timeout;
    s.events = events_;
    s.last = last_;
    s.t_last = events_ ? t_cut_ : -1.0;
    return s;
}

}  // namespace omni
