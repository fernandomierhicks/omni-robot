#include "firmware.h"

#include <string.h>

#include <cmath>

// the build id the INFO message reports: a hash of this folder (firmware/fw_build_id.py), set by the PlatformIO and SIL
// builds, so the robot computer can tell when the MCU runs other firmware than its own copy
#ifndef FW_BUILD
#define FW_BUILD "dev"
#endif

namespace fw {

static constexpr uint64_t MS = 1000;

// an RC channel (-1..1) as INFO and STATE carry it: x 1000, rounded
static int16_t rc_permille(float x) {
    float v = std::isfinite(x) ? (x < -1.0f ? -1.0f : (x > 1.0f ? 1.0f : x)) : 0.0f;
    return (int16_t)(v * 1000.0f + (v >= 0.0f ? 0.5f : -0.5f));
}

Limits Firmware::limits() const {
    const float* p = profile_ == PROFILE_KID ? prm::KID_LIMITS : prm::ADULT_LIMITS;
    return Limits{p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]};
}

void Firmware::init() {
    *this = Firmware();
    mode_ = MODE_DISARMED;
    ctl_.reset();
    odom_.reset();
    ctl_.set_limits(limits(), 0.0f);
    for (auto& f : fly_) f.reset();
    feed_.reset();
}

// -- link -----------------------------------------------------------------------------------------------------------

// A CMD the firmware acts on: this protocol's version, known enums, finite numbers of a sane size. Anything else is
// dropped (and counted) before it can reach the controller: a NaN would pass every clamp and reach the wheels.
bool Firmware::cmd_ok(const CmdBody& c) {
    if (c.protocol != PROTOCOL_VERSION) return false;
    if (c.req_mode > REQ_AUTO || c.profile > PROFILE_KID) return false;
    if (c.drive_mode > DRIVE_GOTO && c.drive_mode != DRIVE_WHEELS) return false;
    const float f[] = {c.a, c.b, c.c, c.v_end, c.a_cap, c.speed_cap, c.coast_s, c.a_brake, c.tilt, c.tilt_after,
                       c.fly_rpm};
    for (float x : f)
        if (!std::isfinite(x) || fabsf(x) > 1e5f) return false;      // m, m/s, rad, rpm: nothing real comes near 1e5
    return c.coast_s >= 0.0f;
}

void Firmware::rx(const uint8_t* data, size_t n, uint64_t t_rx_us) {
    uint8_t body[256];
    for (size_t i = 0; i < n; ++i) {
        uint8_t type;
        size_t len;
        if (!dec_.push(data[i], type, body, sizeof(body), len)) continue;
        if (type == MSG_CMD && len == sizeof(CmdBody)) {
            CmdBody c;
            memcpy(&c, body, sizeof(CmdBody));
            if (!cmd_ok(c)) {
                ++cmd_rejected_;
                continue;
            }
            bool first = !have_cmd_;
            cmd_ = c;
            have_cmd_ = true;
            cmd_new_ = true;
            t_cmd_rx_us_ = t_rx_us;
            ++cmd_count_;
            if (first) {
                fire_seq_done_ = cmd_.fire_seq;      // a stale fire_seq at connect must not fire
                fire_init_ = true;
            }
        } else if (type == MSG_LOG_CMD && len == sizeof(LogCmdBody)) {   // protocol 12: the SD logger (sd_log.h)
            LogCmdBody c;
            memcpy(&c, body, sizeof c);
            log_.command(c);
        } else {
            ++dec_.errors;
        }
    }
}

// -- the SD log (sd_log.h, Dec 2) --------------------------------------------------------------------------------------------

void Firmware::attach_log(LogCard* card, uint8_t* ring, size_t cap) {
    log_.attach(card, ring, cap);
    LogStart& s = log_.info;
    s.n_wheels = (uint8_t)prm::N_WHEELS;
    s.damiao = prm::DRIVE_DAMIAO ? 1 : 0;
    for (int i = 0; i < prm::N_WHEELS && i < 4; ++i) {
        s.wheel_id[i] = prm::DM_IDS[i];
        s.wheel_dir[i] = (int8_t)(prm::DM_DIR[i] < 0 ? -1 : 1);
    }
    s.ak_gear = (float)prm::AK_GEAR;
    s.ak_pole_pairs = (float)prm::AK_POLE_PAIRS;
    s.ak_kt = (float)prm::AK_KT;
    s.wheel_radius = (float)prm::WHEEL_RADIUS;
}

size_t Firmware::room() {
    size_t used = (tx_head_ + sizeof(txbuf_) - tx_tail_) % sizeof(txbuf_);
    return sizeof(txbuf_) - 1 - used;
}

void Firmware::send(uint8_t type, const void* body, size_t n) {
    uint8_t buf[300];
    size_t m = frame_encode(type, seq_log_++, body, n, buf, sizeof(buf));
    if (m && m <= room()) push_tx(buf, m);           // whole frames only (a cut one would waste the link)
}

// The tick's records (only while recording: each a memcpy into the logger's ring) and its decisions
void Firmware::log_tick(const FwHwInputs& in, float speed_cap, bool enabled, bool link_ok, uint64_t gap_us) {
    if (!log_.recording()) return;
    uint32_t t = (uint32_t)t_us_;
    if (link_ok != prev_link_ok_) {
        LogEvent e{(uint8_t)(link_ok ? EV_LINK_UP : EV_LINK_LOST), 0, 0, cmd_count_};
        log_.rec(LR_EVENT, t, &e, sizeof e);
    }
    if (fault_stop_ != prev_fault_stop_) {
        LogEvent e{(uint8_t)(fault_stop_ ? EV_FAULT_STOP : EV_FAULT_CLEAR), 0, stop_cause_,
                   (uint32_t)stop_err_[0] | (uint32_t)stop_err_[1] << 8 | (uint32_t)stop_err_[2] << 16 |
                       (uint32_t)stop_err_[3] << 24};
        log_.rec(LR_EVENT, t, &e, sizeof e);
    }
    if (mode_ != prev_mode_) {
        LogEvent e{EV_MODE, mode_, prev_mode_, 0};
        log_.rec(LR_EVENT, t, &e, sizeof e);
    }
    LogTick k{};
    for (int i = 0; i < prm::N_WHEELS && i < 4; ++i) k.wheel_cmd[i] = wheel_cmd_[i];
    k.v_cmd[0] = ctl_.v_cmd.x;
    k.v_cmd[1] = ctl_.v_cmd.y;
    k.w_cmd = ctl_.w_cmd;
    k.a_cap = have_cmd_ ? cmd_.a_cap : 0.0f;
    k.speed_cap = speed_cap;
    k.faults = faults_;
    uint16_t f = 0;
    if (link_ok) f |= TF_LINK_OK;
    if (have_cmd_) f |= TF_HAVE_CMD;
    if (in.rc_ok) f |= TF_RC_OK;
    if (rc_raw_ && mode_ == MODE_MANUAL) f |= TF_RC_RAW;
    if (wheel_test_on_) f |= TF_WHEEL_TEST;
    if (ramp_out_) f |= TF_RAMP_OUT;
    if (fault_stop_) f |= TF_FAULT_STOP;
    if (enabled) f |= TF_ENABLED;
    if (bumper_) f |= TF_BUMPER;
    if (in.estop) f |= TF_ESTOP;
    if (t_us_ - t_moving_us_ >= LOG_QUIET_US) f |= TF_QUIET;
    if (log_blocked_) f |= TF_BLOCKED;
    k.flags = f;
    k.mode = mode_;
    k.drive_mode = have_cmd_ ? cmd_.drive_mode : 0;
    k.profile = profile_;
    k.phase = phase_;
    uint64_t age = have_cmd_ ? (t_us_ - t_cmd_us_) / 1000 : 0xFFFF;
    k.cmd_age_ms = (uint16_t)(age > 0xFFFF ? 0xFFFF : age);
    k.gap_us = (uint16_t)(gap_us > 0xFFFF ? 0xFFFF : gap_us);
    k.loop_us = (uint16_t)(in.loop_us > 0xFFFF ? 0xFFFF : in.loop_us);
    log_.rec(LR_TICK, t, &k, sizeof k);
    if (log_tick_n_++ % 10 == 0 || (uint8_t)(in.rc_ok ? 1 : 0) != prev_rc_ok_) {
        LogRc r{};
        r.ok = in.rc_ok ? 1 : 0;
        r.direct = mode_ == MODE_MANUAL ? (rc_raw_ ? 2 : 1) : 0;
        for (int i = 0; i < 8; ++i) r.rc[i] = rc_permille(in.rc[i]);
        log_.rec(LR_RC, t, &r, sizeof r);
    }
}

void Firmware::push_tx(const uint8_t* d, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        size_t next = (tx_head_ + 1) % sizeof(txbuf_);
        if (next == tx_tail_) return;            // full: drop the rest (the robot computer stopped reading)
        txbuf_[tx_head_] = d[i];
        tx_head_ = next;
    }
}

size_t Firmware::tx(uint8_t* out, size_t cap) {
    size_t n = 0;
    while (n < cap && tx_tail_ != tx_head_) {
        out[n++] = txbuf_[tx_tail_];
        tx_tail_ = (tx_tail_ + 1) % sizeof(txbuf_);
    }
    return n;
}

void Firmware::send_imu(const FwImuSample& s) {
    ImuBody b{};
    b.t_mcu_us = (s.t_us && s.t_us <= t_us_) ? s.t_us : t_us_;     // the sample's own time (design.md 10)
    memcpy(b.quat, s.quat, sizeof(b.quat));
    memcpy(b.gyro, s.gyro, sizeof(b.gyro));
    memcpy(b.accel, s.accel, sizeof(b.accel));
    uint8_t buf[128];
    size_t n = frame_encode(MSG_IMU, seq_imu_++, &b, sizeof(b), buf, sizeof(buf));
    push_tx(buf, n);
}

void Firmware::send_time(uint64_t t, uint8_t kind, uint32_t seq, uint32_t value) {
    TimeBody b{};
    b.t_mcu_us = t;
    b.kind = kind;
    b.seq = seq;
    b.value = value;
    uint8_t buf[64];
    size_t n = frame_encode(MSG_TIME, seq_time_++, &b, sizeof(b), buf, sizeof(buf));
    push_tx(buf, n);
}

// The time references (design.md 10). The core schedules the edges and the board's hardware timers make them, so
// each edge is exact in the MCU clock and reported as such:
//   SYNC_OUT  rises on every whole SYNC_PERIOD_US of MCU time; the robot computer stamps it on a GPIO (clock_sync.py)
//   CAM_TRIG  pulses both cameras' FSIN at CAM_TRIGGER_HZ from the first whole second (one trigger = one stereo pair)
//   STROBE    the left camera's exposure, captured: when it started and how long it lasted
void Firmware::time_refs(const FwHwInputs& in, FwHwOutputs& out) {
    if (!sync_next_) {
        sync_next_ = (t_us_ / prm::SYNC_PERIOD_US + 1) * prm::SYNC_PERIOD_US;
        cam_first_ = cam_next_ = (t_us_ / 1000000 + 1) * 1000000;
    }
    // an edge more than a second from now is a bad stamp from the board, never an edge: ignored, so no loop below can
    // run away toward it (Dec 1: one ~2^64 stamp held the tick until the watchdog reset the MCU)
    auto sane = [this](uint64_t t) { return t + 1000000 >= t_us_ && t <= t_us_ + 1000000; };
    if (in.sync_fired_us && sane(in.sync_fired_us)) {
        send_time(in.sync_fired_us, TE_SYNC, sync_seq_++, 0);
        if (sync_next_ <= in.sync_fired_us)
            sync_next_ = (in.sync_fired_us / prm::SYNC_PERIOD_US + 1) * prm::SYNC_PERIOD_US;
    }
    if (in.cam_fired_us && sane(in.cam_fired_us)) {
        cam_last_fired_ = in.cam_fired_us;
        send_time(in.cam_fired_us, TE_CAM_TRIGGER, cam_seq_++, 0);
        // the k-th trigger at first + k / rate, rounded: no drift from rounding the period (at most a second's worth)
        for (int n = 0; cam_next_ <= in.cam_fired_us && n < 1000; ++n) {
            ++cam_k_;
            cam_next_ = cam_first_ + (uint64_t)((double)cam_k_ * 1e6 / prm::CAM_TRIGGER_HZ + 0.5);
        }
    }
    if (in.strobe_rise_us && cam_seq_) {
        uint32_t s = in.strobe_rise_us >= cam_last_fired_ ? cam_seq_ - 1 : (cam_seq_ >= 2 ? cam_seq_ - 2 : 0);
        send_time(in.strobe_rise_us, TE_CAM_STROBE, s, in.strobe_width_us);
    }
    out.sync_next_us = sync_next_;
    out.cam_next_us = cam_next_;
}

void Firmware::send_state(const FwHwInputs& in) {
    StateBody s{};
    s.t_mcu_us = t_us_;
    s.echo_t_host_ns = echo_host_;
    s.echo_rx_us = echo_rx_us_;
    s.mode = mode_;
    s.profile = profile_;
    s.drive_mode = (have_cmd_ && cmd_.drive_mode == DRIVE_GOTO && phase_ != PH_TRACK) ? (uint8_t)3
                   : (uint8_t)(have_cmd_ ? cmd_.drive_mode : 0);
    s.feed_state = feed_.state;
    s.faults = faults_;
    for (int i = 0; i < prm::N_WHEELS && i < 4; ++i) {
        uint8_t now = wheel_silent(i) ? DM_NO_REPLY : fb_[i].err;
        // while the fault stop holds, the motor that latched it keeps showing its code (stop_err_)
        s.dm_err[i] = fault_stop_ && stop_err_[i] && now < DM_OVERVOLT ? stop_err_[i] : now;
    }
    s.x = odom_.pose.x;
    s.y = odom_.pose.y;
    s.yaw = odom_.pose.yaw;
    s.vx = odom_.vx;
    s.vy = odom_.vy;
    s.wz = odom_.wz;
    s.slip = odom_.slip;
    s.roll = odom_.roll;
    s.pitch = odom_.pitch;
    s.v_cmd_x = ctl_.v_cmd.x;
    s.v_cmd_y = ctl_.v_cmd.y;
    s.w_cmd = ctl_.w_cmd;
    for (int k = 0; k < 2; ++k) s.fly_rpm[k] = fly_[k].w_meas * 60.0f / (2.0f * PI_F);
    s.fly_target_rpm = fly_target_ * 60.0f / (2.0f * PI_F);
    s.tilt = tilt_meas_;
    s.tilt_cmd = tilt_cmd_;
    s.beams = (uint8_t)((in.beam_catch ? 1 : 0) | (in.beam_feed_exit ? 2 : 0));
    s.fly_ready = fly_ready_ ? 1 : 0;
    s.fire_seq_done = fire_seq_done_;
    s.fire_rejected = fire_rejected_;
    s.v_bus = last_v_bus_;
    s.cmd_count = cmd_count_;
    s.rx_errors = (uint16_t)dec_.errors;
    s.cmd_rejected = cmd_rejected_;
    s.tick_late = tick_late_;
    s.tick_max_us = (uint16_t)(tick_max_us_ < 65535 ? tick_max_us_ : 65535);
    tick_max_us_ = 0;
    for (int i = 0; i < prm::N_WHEELS && i < 4; ++i) {
        s.wheel_cmd[i] = wheel_cmd_[i];
        s.wheel_vel[i] = fb_[i].vel;
        s.wheel_cur[i] = wheel_cur_[i];
    }
    s.rc_ok = in.rc_ok ? 1 : 0;                   // protocol 10: the sticks, for the robot computer's guarded driving
    s.rc_direct = mode_ == MODE_MANUAL ? (rc_raw_ ? 2 : 1) : 0;     // Dec 2: 2 = RAW (SA down)
    for (int i = 0; i < 8; ++i) s.rc[i] = rc_permille(in.rc[i]);
    uint8_t buf[256];
    size_t n = frame_encode(MSG_STATE, seq_state_++, &s, sizeof(s), buf, sizeof(buf));
    push_tx(buf, n);
}

// -- drive motors ---------------------------------------------------------------------------------------------------

// CubeMars status errors as the Damiao codes the rest of the firmware and the STATE's dm_err use (>= 8: a fault)
static uint8_t ak_as_dm_err(uint8_t e) {
    switch (e) {
        case AK_OK: return DM_ENABLED;
        case AK_MOTOR_HOT: return DM_COIL_HOT;
        case AK_OVERCURRENT: return DM_OVERCURRENT;
        case AK_OVERVOLT: return DM_OVERVOLT;
        case AK_UNDERVOLT: return DM_UNDERVOLT;
        case AK_MOS_HOT: return DM_MOS_HOT;
        default: return DM_OVERLOAD;                       // encoder fault, stall, anything newer
    }
}

void Firmware::handle_can(const FwHwInputs& in, float dt) {
    bool valid[prm::N_WHEELS] = {};
    float pos[prm::N_WHEELS] = {};
    float vel[prm::N_WHEELS] = {};
    uint64_t t_pos[prm::N_WHEELS] = {};
    uint32_t n = in.n_can_rx < FW_CAN_MAX ? in.n_can_rx : FW_CAN_MAX;
    if constexpr (prm::DRIVE_DAMIAO) {
        static const DmRange rng{prm::DM_PMAX, prm::DM_VMAX, prm::DM_TMAX};
        for (uint32_t k = 0; k < n; ++k) {
            const FwCanFrame& f = in.can_rx[k];
            if (f.ext || f.id < prm::DM_MASTER_BASE || f.id >= prm::DM_MASTER_BASE + 16) continue;
            DmFeedback fb;
            if (!dm_decode_feedback(f, rng, fb)) continue;
            for (int i = 0; i < prm::N_WHEELS; ++i) {
                if (prm::DM_IDS[i] != fb.id) continue;
                fb.pos *= prm::DM_DIR[i];
                fb.vel *= prm::DM_DIR[i];
                fb.torque *= prm::DM_DIR[i];
                fb_[i] = fb;
                valid[i] = true;
                pos[i] = fb.pos;
                // when the motor measured it: the reply's interrupt less the reply itself on the wire and the motor's
                // turnaround (DM_SAMPLE_TO_RX_US, est; VERIFY with a scope on CAN H)
                t_pos[i] = f.t_rx_us > prm::DM_SAMPLE_TO_RX_US ? f.t_rx_us - prm::DM_SAMPLE_TO_RX_US : t_us_;
                t_fb_us_[i] = t_us_;
                diag_frame(i);
            }
        }
        for (int i = 0; i < prm::N_WHEELS; ++i) fb_valid_[i] = valid[i];
        odom_.on_wheels(dt, pos, valid, prm::DM_PMAX, t_pos);
    } else {
        // CubeMars servo mode (ak_motor.h): each motor broadcasts its status at its own rate; position in 0.1 deg
        // steps (wrapping at the int16's +/-3276.8 deg), speed in 10 ERPM steps: the odometry takes the speed
        for (uint32_t k = 0; k < n; ++k) {
            AkStatus st;
            bool matched = false;
            if (!ak_decode_status(in.can_rx[k], st)) {
                ++dg_rx_other_;
                continue;
            }
            for (int i = 0; i < prm::N_WHEELS; ++i) {
                if (prm::DM_IDS[i] != st.id) continue;
                float d = prm::DM_DIR[i];
                DmFeedback& fb = fb_[i];
                ak_err_[i] = st.err;
                fb.id = st.id;
                fb.err = st.err != AK_OK ? ak_as_dm_err(st.err) : (uint8_t)(wheel_enabled_ ? DM_ENABLED : DM_DISABLED);
                fb.pos = d * st.pos_deg * 0.017453293f;
                fb.vel = d * ak_rad_s(st.erpm, prm::AK_GEAR, prm::AK_POLE_PAIRS);
                fb.torque = d * st.current * prm::AK_KT;
                wheel_cur_[i] = d * st.current;
                fb.t_mos = fb.t_rotor = st.temp_c < 0 ? 0 : (uint8_t)st.temp_c;
                valid[i] = true;
                pos[i] = fb.pos;
                vel[i] = fb.vel;
                t_pos[i] = in.can_rx[k].t_rx_us > prm::AK_SAMPLE_TO_RX_US ? in.can_rx[k].t_rx_us - prm::AK_SAMPLE_TO_RX_US
                                                                          : t_us_;
                t_fb_us_[i] = t_us_;
                diag_frame(i);
                matched = true;
            }
            if (!matched) ++dg_rx_other_;
        }
        for (int i = 0; i < prm::N_WHEELS; ++i) fb_valid_[i] = valid[i];
        odom_.on_wheels(dt, pos, valid, AK_POS_WRAP_DEG * 0.017453293f, t_pos, vel);
    }
}

void Firmware::drive_motors(bool enable, const float* wheel_cmd, FwHwOutputs& out) {
    if constexpr (prm::DRIVE_DAMIAO) {
        for (int i = 0; i < prm::N_WHEELS; ++i) {
            uint8_t id = prm::DM_IDS[i];
            uint8_t e = fb_[i].err;
            bool retry = t_us_ - t_enable_us_[i] > 50 * MS;
            if (out.n_can_tx + 2 > FW_CAN_MAX) break;
            if (enable && e != DM_ENABLED && retry) {
                if (e >= DM_OVERVOLT) out.can_tx[out.n_can_tx++] = dm_clear(id);     // clear a latched error first
                out.can_tx[out.n_can_tx++] = dm_enable(id);
                t_enable_us_[i] = t_us_;
            } else if (!enable && e == DM_ENABLED && retry) {
                out.can_tx[out.n_can_tx++] = dm_disable(id);
                t_enable_us_[i] = t_us_;
            } else {
                // the speed frame is also the poll: each one gets a feedback reply, so the wheels are read every tick
                // even when disarmed (a disabled motor ignores the setpoint)
                float w = enable ? wheel_cmd[i] : 0.0f;
                out.can_tx[out.n_can_tx++] = dm_speed_cmd(id, w * prm::DM_DIR[i]);
            }
            wheel_cmd_[i] = enable ? wheel_cmd[i] : 0.0f;
        }
    } else {
        // CubeMars servo mode: one frame a tick, the motors in turn (each commanded every N_WHEELS ms). The wheeled-leg
        // robot found an AK motor misses a frame that follows another on the bus too closely (500 us apart was
        // needed); a tick apart is ~840 us of silence between frames. No enable: armed is a velocity command (the
        // motor's speed loop, clamped to its ERPM limit), disarmed a zero current (it coasts, as a disabled DM-2325)
        // Dec 1: one frame every AK_CMD_EVERY_TICKS ticks (fw_params; the motors stopped broadcasting now and then while
        // commanded every tick: components/ak40-10 README), and the Teensy's main.cpp sends it on its own motor's
        // clock (can_phase.h)
        wheel_enabled_ = enable;
        for (int i = 0; i < prm::N_WHEELS; ++i) wheel_cmd_[i] = enable ? wheel_cmd[i] : 0.0f;
        if (ak_tick_++ % prm::AK_CMD_EVERY_TICKS != 0) return;
        if (out.n_can_tx >= FW_CAN_MAX) return;
        int i = (int)(ak_next_++ % (uint32_t)prm::N_WHEELS);
        uint8_t id = prm::DM_IDS[i];
        if (enable && ak_err_[i] == AK_OK) {
            float erpm = ak_erpm(wheel_cmd[i] * prm::DM_DIR[i], prm::AK_GEAR, prm::AK_POLE_PAIRS);
            if (erpm > prm::AK_MAX_ERPM) erpm = prm::AK_MAX_ERPM;
            if (erpm < -prm::AK_MAX_ERPM) erpm = -prm::AK_MAX_ERPM;
            out.can_tx[out.n_can_tx++] = ak_velocity_cmd(id, erpm);
        } else {
            out.can_tx[out.n_can_tx++] = ak_current_cmd(id, 0.0f);
        }
    }
}

// -- the base ---------------------------------------------------------------------------------------------------------

void Firmware::wheel_test_reset() {
    wheel_test_on_ = false;
    for (float& w : wheel_test_) w = 0.0f;
}

bool Firmware::wheel_silent(int i) const {
    return t_us_ - t_fb_us_[i] > (uint64_t)(prm::DM_FEEDBACK_TIMEOUT * 1e6f);
}

bool Firmware::silent_matters(int i) const {
    if (!have_cmd_) return true;
    if (cmd_.drive_mode == DRIVE_VEL_BODY || cmd_.drive_mode == DRIVE_GOTO) return true;   // the base controller drives
    if (fabsf(wheel_cmd_[i]) > 1e-3f || fabsf(wheel_test_[i]) > 1e-3f) return true;        // it's being turned
    if (cmd_.drive_mode == DRIVE_WHEELS && i < 4) {                                       // the motor test asks it to
        const float ask[4] = {cmd_.a, cmd_.b, cmd_.c, cmd_.v_end};
        return ask[i] != 0.0f;
    }
    return false;                                  // armed at rest (DRIVE_IDLE: the motor test between pushes)
}

void Firmware::run_base(float dt, bool auto_ok, const FwHwInputs& in, float* wheel_cmd) {
    ctl_.set_limits(limits(), auto_ok ? cmd_.speed_cap : 0.0f);
    // the motor test (DRIVE_WHEELS): each wheel ramped to its own capped speed. It starts from the wheels' present
    // command (no step) and, once it is no longer asked for (another mode, link lost, disarm, a bumper), ramps every
    // wheel to rest before the base controller, held at rest meanwhile, takes over again
    bool wheels = auto_ok && !bumper_ && cmd_.drive_mode == DRIVE_WHEELS;
    if (wheels || wheel_test_on_) {
        if (!wheel_test_on_) {
            for (int i = 0; i < prm::N_WHEELS; ++i) wheel_test_[i] = wheel_cmd_[i];
            wheel_test_on_ = true;
        }
        float cap = WHEEL_TEST_MAX;
        if (wheels && cmd_.speed_cap > 0.0f) cap = fminf(cap, cmd_.speed_cap / prm::WHEEL_RADIUS);
        const float ask[4] = {cmd_.a, cmd_.b, cmd_.c, cmd_.v_end};
        // protocol 9: the ramp the host asks for (a_brake), else the default; leaving the test always the default
        float ramp = wheels && cmd_.a_brake > 0.0f ? fminf(cmd_.a_brake, WHEEL_TEST_ACCEL_MAX) : WHEEL_TEST_ACCEL;
        float step = ramp * dt;
        bool rest = true;
        for (int i = 0; i < prm::N_WHEELS; ++i) {
            float tgt = wheels && i < 4 ? clampf(ask[i], -cap, cap) : 0.0f;
            wheel_test_[i] += clampf(tgt - wheel_test_[i], -step, step);
            wheel_cmd[i] = wheel_test_[i];
            if (fabsf(wheel_test_[i]) > 1e-3f) rest = false;
        }
        ctl_.reset();
        phase_ = PH_TRACK;
        hold_yaw_set_ = false;
        if (!wheels && rest) wheel_test_reset();
        return;
    }
    Pose pose = odom_.pose;
    if (!auto_ok || bumper_) {
        // link lost, disarm requested or a bumper: a ramped stop, never a step to zero (design.md 3)
        phase_ = PH_TRACK;
        hold_yaw_set_ = false;
        ctl_.velocity_step(dt, Vec2(), 0.0f, pose.yaw, 0.0f, wheel_cmd);
        return;
    }
    switch (cmd_.drive_mode) {
        case DRIVE_VEL_BODY: {
            phase_ = PH_TRACK;
            brake_key_ = 0;
            Vec2 v = body_to_world(Vec2(cmd_.a, cmd_.b), pose.yaw);
            float w = cmd_.c;
            if ((cmd_.flags & CMD_HOLD_YAW) && fabsf(w) < 1e-3f) {
                if (!hold_yaw_set_) {
                    hold_yaw_ = pose.yaw;
                    hold_yaw_set_ = true;
                }
                w = clampf(6.0f * wrap_angle(hold_yaw_ - pose.yaw), -ctl_.max_yaw_rate, ctl_.max_yaw_rate);
            } else {
                hold_yaw_set_ = false;
            }
            ctl_.velocity_step(dt, v, w, pose.yaw, cmd_.a_cap, wheel_cmd);
            break;
        }
        case DRIVE_GOTO: {
            hold_yaw_set_ = false;
            if (cmd_.t_brake_us != brake_key_) {         // a new catch schedule (or none)
                brake_key_ = cmd_.t_brake_us;
                phase_ = PH_TRACK;
            }
            if (phase_ == PH_TRACK && brake_key_ && t_us_ >= brake_key_) phase_ = PH_COAST;
            if (phase_ == PH_COAST && t_us_ >= brake_key_ + (uint64_t)(cmd_.coast_s * 1e6f)) phase_ = PH_BRAKE;
            if (phase_ == PH_BRAKE && ctl_.v_cmd.norm() <= 0.02f) {
                phase_ = PH_HOLD;                        // at rest with the ball: hold wherever the base stopped
                hold_pose_ = pose;
            }
            switch (phase_) {
                case PH_TRACK: {
                    Pose tgt;
                    tgt.x = cmd_.a;
                    tgt.y = cmd_.b;
                    tgt.yaw = cmd_.c;
                    ctl_.goto_step(dt, pose, tgt, Vec2(), cmd_.v_end, wheel_cmd);
                    break;
                }
                case PH_COAST:      // hold the commanded velocity while the dump tips the ball into the pocket
                    ctl_.velocity_step(dt, ctl_.v_cmd, 0.0f, pose.yaw, 0.0f, wheel_cmd);
                    break;
                case PH_BRAKE:      // then brake gently with the ball aboard
                    ctl_.velocity_step(dt, Vec2(), 0.0f, pose.yaw, cmd_.a_brake, wheel_cmd);
                    break;
                case PH_HOLD:
                    ctl_.goto_step(dt, pose, hold_pose_, Vec2(), 0.0f, wheel_cmd);
                    break;
            }
            break;
        }
        case DRIVE_IDLE:
        default:
            phase_ = PH_TRACK;
            brake_key_ = 0;
            hold_yaw_set_ = false;
            ctl_.velocity_step(dt, Vec2(), 0.0f, pose.yaw, 0.0f, wheel_cmd);
            break;
    }
}

// -- the module -------------------------------------------------------------------------------------------------------

void Firmware::run_module(float dt, bool auto_ok, const FwHwInputs& in, FwHwOutputs& out) {
    float v_bus = in.v_bus > 5.0f ? in.v_bus : 5.0f;
    out.fly_brake = prm::FLY_BRAKE ? 1 : 0;
    out.tilt_enable = in.estop ? 0 : 1;
    if (!auto_ok) {
        fly_target_ = 0.0f;
        fly_ready_ = false;
        for (auto& f : fly_) f.step(dt, 0.0f, v_bus);
        feed_.reset();
        out.tilt_cmd = tilt_cmd_;                 // the servo holds where it is
        return;
    }
    float tilt = (cmd_.t_tilt_us && t_us_ >= cmd_.t_tilt_us) ? cmd_.tilt_after : cmd_.tilt;
    tilt_cmd_ = clampf(tilt, prm::TILT_MIN, prm::TILT_MAX);
    out.tilt_cmd = tilt_cmd_;
    Limits L = limits();
    float rpm = cmd_.fly_rpm < L.fly_rpm_max ? cmd_.fly_rpm : L.fly_rpm_max;
    fly_target_ = (rpm > 0.0f ? rpm : 0.0f) * 2.0f * PI_F / 60.0f;
    bool ready = fly_target_ > 0.0f;
    for (int k = 0; k < 2; ++k) {
        fly_[k].step(dt, fly_target_, v_bus);
        out.fly_throttle[k] = fly_[k].throttle;
        ready = ready && fabsf(fly_[k].w_meas - fly_target_) < prm::FLY_READY_TOL * fly_target_;
    }
    fly_ready_ = ready;
    if (fire_init_ && cmd_.fire_seq != fire_seq_done_) {
        fire_seq_done_ = cmd_.fire_seq;
        if (fly_ready_ && !bumper_ && tilt_meas_ <= prm::FIRE_TILT_MAX) {   // tilt: the face (design.md 12.2)
            feed_.trigger();
        } else {
            ++fire_rejected_;                     // interlock: the robot computer sees the count and may ask again
        }
    }
    float f = feed_.step(dt, in.beam_feed_exit != 0, in.beam_catch != 0);
    out.feed_speed_cmd[0] = f;
    out.feed_speed_cmd[1] = f;
}

// -- diagnostics (DIAG, protocol 11) ----------------------------------------------------------------------------------
// Dec 1 (Fernando: motors fault-stopped as silent now and then, driving on the floor, not with the wheels up): which
// motor stopped answering and for how long, whether the others kept answering, what the CAN controller saw (bus errors,
// error counters, bus off, lost frames), and that the loop and the link to the robot computer were alive

// a motor counts as gone silent after this long without a frame (DIAG silent_events): fixed, so the counts compare
// across fault timeouts (DM_FEEDBACK_TIMEOUT was 50 ms, the AK40-10s' 150 ms from Dec 1)
static constexpr uint64_t DIAG_SILENT_US = 50000;

void Firmware::diag_frame(int i) {
    if (i < 0 || i >= 4) return;
    if (t_last_rx_us_[i]) {
        uint64_t gap = t_us_ - t_last_rx_us_[i];
        if (gap > dg_max_gap_us_[i]) dg_max_gap_us_[i] = gap;
    }
    t_last_rx_us_[i] = t_us_;
    if (dg_rx_[i] < 0xFFFF) ++dg_rx_[i];
}

void Firmware::diag_tick(const FwHwInputs& in, uint64_t) {
    reset_cause_ = in.reset_cause;
    dg_rx_total_ += in.n_can_rx;
    for (int b = 0; b < 6; ++b)
        if ((in.can_err_flags & (1u << b)) && dg_err_ticks_[b] < 0xFFFF) ++dg_err_ticks_[b];
    if (in.can_tec > dg_tec_) dg_tec_ = (uint8_t)(in.can_tec > 255 ? 255 : in.can_tec);
    if (in.can_rec > dg_rec_) dg_rec_ = (uint8_t)(in.can_rec > 255 ? 255 : in.can_rec);
    uint8_t fc = (uint8_t)(in.can_fltconf > 2 ? 2 : in.can_fltconf);
    if (fc > dg_fltconf_) dg_fltconf_ = fc;
    if (fc == 2 && last_fltconf_ != 2 && dg_bus_off_ < 0xFFFF) ++dg_bus_off_;
    last_fltconf_ = fc;
    dg_rx_overrun_ = (uint16_t)(dg_rx_overrun_ + in.can_rx_overrun > 0xFFFF ? 0xFFFF : dg_rx_overrun_ + in.can_rx_overrun);
    dg_tx_full_ = (uint16_t)(dg_tx_full_ + in.can_tx_full > 0xFFFF ? 0xFFFF : dg_tx_full_ + in.can_tx_full);
    for (int i = 0; i < prm::N_WHEELS && i < 4; ++i) {
        // silent: no frame for DIAG_SILENT_US, whatever the fault stop's own (longer) timeout; before its first frame
        // it isn't "gone"
        bool s = t_fb_us_[i] != 0 && t_us_ - t_fb_us_[i] > DIAG_SILENT_US;
        if (s && !was_silent_[i] && dg_silent_[i] < 0xFFFF) ++dg_silent_[i];
        was_silent_[i] = s;
    }
}

void Firmware::send_diag() {
    DiagBody b{};
    b.t_mcu_us = t_us_;
    b.n_wheels = (uint8_t)prm::N_WHEELS;
    auto ms16 = [](uint64_t us) { uint64_t ms = us / 1000; return (uint16_t)(ms > 0xFFFE ? 0xFFFE : ms); };
    for (int i = 0; i < prm::N_WHEELS && i < 4; ++i) {
        uint64_t open = t_last_rx_us_[i] ? t_us_ - t_last_rx_us_[i] : 0;
        b.rx_frames[i] = dg_rx_[i];
        b.max_gap_ms[i] = ms16(open > dg_max_gap_us_[i] ? open : dg_max_gap_us_[i]);
        b.gap_now_ms[i] = t_last_rx_us_[i] ? ms16(open) : 0xFFFF;
        b.silent_events[i] = dg_silent_[i];
        dg_rx_[i] = 0;
        dg_max_gap_us_[i] = 0;
    }
    for (int k = 0; k < 6; ++k) {
        b.can_err_ticks[k] = dg_err_ticks_[k];
        dg_err_ticks_[k] = 0;
    }
    b.tec = dg_tec_, b.rec = dg_rec_, b.fltconf = dg_fltconf_;
    b.bus_off = dg_bus_off_;
    b.rx_overrun = dg_rx_overrun_, b.tx_full = dg_tx_full_, b.rx_other = dg_rx_other_;
    b.rx_total = dg_rx_total_;
    b.tick_max_us = (uint16_t)(dg_tick_max_us_ > 0xFFFF ? 0xFFFF : dg_tick_max_us_);
    b.cmd_age_ms = have_cmd_ ? ms16(t_us_ - t_cmd_us_) : 0xFFFF;
    b.reset_cause = reset_cause_;
    dg_tec_ = dg_rec_ = dg_fltconf_ = 0;
    dg_rx_overrun_ = dg_tx_full_ = dg_rx_other_ = 0;
    dg_tick_max_us_ = 0;
    uint8_t buf[120];
    size_t n = frame_encode(MSG_DIAG, seq_diag_++, &b, sizeof(b), buf, sizeof(buf));
    push_tx(buf, n);
}

void Firmware::send_info(const FwHwInputs& in) {
    InfoBody b{};
    b.t_mcu_us = t_us_;
    b.protocol = PROTOCOL_VERSION;
    const char* id = FW_BUILD;
    for (size_t i = 0; i < sizeof(b.build) && id[i]; ++i) b.build[i] = id[i];
    b.rc_ok = in.rc_ok ? 1 : 0;
    // the direct switch (SA) asks for MANUAL: 1 middle, 2 down (RAW, Dec 2)
    b.rc_manual = !in.rc_ok || in.rc[RC_DIRECT_CH] <= -0.5f ? 0 : (in.rc[RC_DIRECT_CH] > 0.5f ? 2 : 1);
    for (int i = 0; i < 8; ++i) b.rc[i] = rc_permille(in.rc[i]);
    b.i_bus = in.i_bus;
    b.v_12 = in.v_12, b.i_12 = in.i_12;
    b.v_19 = in.v_19, b.i_19 = in.i_19;
    for (int i = 0; i < prm::N_WHEELS && i < 4; ++i) {
        b.dm_t_rotor[i] = fb_[i].t_rotor;
        b.dm_t_mos[i] = fb_[i].t_mos;
    }
    uint8_t buf[96];
    size_t n = frame_encode(MSG_INFO, seq_info_++, &b, sizeof(b), buf, sizeof(buf));
    push_tx(buf, n);
}

// -- the tick -----------------------------------------------------------------------------------------------------------

void Firmware::tick(const FwHwInputs& in, FwHwOutputs& out) {
    memset(&out, 0, sizeof(out));
    uint64_t gap = (!first_ && in.t_us > t_us_) ? in.t_us - t_us_ : 0;
    if (!first_ && log_blocked_) {
        // the tick before did a blocking SD step (only while the base is quiet: sd_log.h): its gap is the logger's,
        // counted there (STATUS block_ms), not as a late tick (the wheeled-leg robot's "forgiven" stall)
        log_.note_block(gap);
    } else if (!first_) {                           // the loop's health: late ticks and the longest gap (STATE)
        if (gap > (uint64_t)(1.5f * prm::TICK_S * 1e6f)) ++tick_late_;
        if (gap > tick_max_us_) tick_max_us_ = (uint32_t)(gap < 0xFFFFFFFFu ? gap : 0xFFFFFFFFu);
        if (gap > dg_tick_max_us_) dg_tick_max_us_ = (uint32_t)(gap < 0xFFFFFFFFu ? gap : 0xFFFFFFFFu);
    }
    bumper_ = prm::HAS_BUMPERS && in.bumper;
    float dt = first_ ? prm::TICK_S : (float)(in.t_us - t_us_) * 1e-6f;
    if (dt <= 0.0f) dt = prm::TICK_S;
    if (dt > 0.05f) dt = 0.05f;
    first_ = false;
    t_us_ = in.t_us;
    if (cmd_new_) {
        cmd_new_ = false;
        t_cmd_us_ = t_us_;
        // the echo's t2: when the CMD's bytes were read, if the board stamped them (the tick is up to 1 ms later)
        echo_rx_us_ = (t_cmd_rx_us_ && t_cmd_rx_us_ <= t_us_) ? t_cmd_rx_us_ : t_us_;
        echo_host_ = cmd_.t_host_ns;
        log_.rec(LR_CMD, (uint32_t)echo_rx_us_, &cmd_, sizeof cmd_);    // the SD log: the CMD as it came
    }
    log_.info.reset_cause = in.reset_cause;         // each file's START says why the MCU last reset
    if (log_.recording()) {
        // the SD log: every CAN1 frame as received (the AK40-10s' status: angle, speed, current, temperature, error)
        // and every BNO085 report, each at its own time
        uint32_t nc = in.n_can_rx < FW_CAN_MAX ? in.n_can_rx : FW_CAN_MAX;
        for (uint32_t k = 0; k < nc; ++k) {
            const FwCanFrame& f = in.can_rx[k];
            LogCanRx r{};
            r.id = f.id | (f.ext ? 0x80000000u : 0u);
            r.len = f.len;
            memcpy(r.data, f.data, sizeof r.data);
            log_.rec(LR_CAN_RX, (uint32_t)(f.t_rx_us ? f.t_rx_us : t_us_), &r, sizeof r);
        }
        uint32_t nr = in.imu_raw_n < FW_IMU_RAW_MAX ? in.imu_raw_n : FW_IMU_RAW_MAX;
        for (uint32_t k = 0; k < nr; ++k) {
            const FwImuRaw& r = in.imu_raw[k];
            uint32_t t = (uint32_t)(r.t_us ? r.t_us : t_us_);
            if (r.kind == FW_IMU_RV) log_.rec(LR_RV, t, r.v, 16);
            else if (r.kind == FW_IMU_ACCEL) log_.rec(LR_ACCEL, t, r.v, 12);
            else if (r.kind == FW_IMU_GYRO) log_.rec(LR_GYRO, t, r.v, 12);
        }
    }

    handle_can(in, dt);
    diag_tick(in, 0);
    uint32_t n_imu = in.imu_n < FW_IMU_MAX ? in.imu_n : FW_IMU_MAX;
    for (uint32_t k = 0; k < n_imu; ++k) {          // every sample, oldest first, each with its own time
        odom_.on_imu(in.imu[k].quat, in.imu[k].gyro);
        t_imu_us_ = t_us_;
        send_imu(in.imu[k]);
    }
    time_refs(in, out);
    odom_.integrate(dt);
    for (int k = 0; k < 2; ++k) {
        if (in.fly_new[k]) {
            fly_[k].on_telemetry(in.fly_erpm[k]);
            t_fly_telem_us_ = t_us_;
        }
    }
    if (in.tilt_new) tilt_meas_ = in.tilt_pos;
    if (in.feed_new) {
        feed_speed_meas_[0] = in.feed_speed[0];
        feed_speed_meas_[1] = in.feed_speed[1];
    }
    last_v_bus_ = in.v_bus;

    // faults (recomputed every tick; the robot computer logs the edges)
    bool link_ok = have_cmd_ && t_us_ - t_cmd_us_ < (uint64_t)(prm::CMD_TIMEOUT * 1e6f);
    faults_ = 0;
    if (!link_ok) faults_ |= F_LINK_LOST;
    if (in.estop) faults_ |= F_ESTOP;
    if (bumper_) faults_ |= F_BUMPER;
    bool silent_counts = false;                   // a silent motor the base needs now (silent_matters)
    for (int i = 0; i < prm::N_WHEELS; ++i) {
        if (fb_[i].err >= DM_OVERVOLT) faults_ |= F_MOTOR_ERR;
        if (wheel_silent(i)) {
            faults_ |= F_MOTOR_SILENT;
            if (silent_matters(i)) silent_counts = true;
        }
    }
    if (in.v_bus < prm::BATT_LOW) faults_ |= F_LOW_BATT;
    if (t_us_ - t_imu_us_ > 50 * MS) faults_ |= F_IMU_SILENT;
    if (fly_target_ > 0.0f && t_us_ - t_fly_telem_us_ > 20 * MS) faults_ |= F_FLY_TELEM;

    // the fault stop (firmware.h): latched in AUTO, cleared by a DISARM request with the pack recovered
    if (in.v_bus < prm::BATT_LOW) {
        if (!t_batt_low_us_) t_batt_low_us_ = t_us_ ? t_us_ : 1;
    } else {
        t_batt_low_us_ = 0;
    }
    bool batt_low = t_batt_low_us_ && t_us_ - t_batt_low_us_ >= BATT_LOW_HOLD_US;
    bool motor_bad = ((faults_ & F_MOTOR_ERR) || silent_counts) && t_us_ - t_armed_us_ > ARM_GRACE_US;
    if (mode_ == MODE_AUTO && (batt_low || motor_bad) && !fault_stop_) {
        // what latched it, held until it clears (Dec 1: a motor's error or silence is often gone the next tick, so
        // the robot computer saw FAULT_STOP alone and couldn't say why)
        fault_stop_ = true;
        stop_cause_ = batt_low ? F_LOW_BATT : 0;
        for (int i = 0; i < prm::N_WHEELS && i < 4; ++i) {
            stop_err_[i] = 0;
            if (!motor_bad) continue;
            if (fb_[i].err >= DM_OVERVOLT) {
                stop_err_[i] = fb_[i].err;
                stop_cause_ |= F_MOTOR_ERR;
            } else if (wheel_silent(i) && silent_matters(i)) {
                stop_err_[i] = DM_NO_REPLY;
                stop_cause_ |= F_MOTOR_SILENT;
            }
        }
    }
    if (fault_stop_ && link_ok && cmd_.req_mode != REQ_AUTO && in.v_bus >= prm::BATT_LOW + BATT_RESUME) {
        fault_stop_ = false;
        stop_cause_ = 0;
        for (uint8_t& e : stop_err_) e = 0;
    }
    if (fault_stop_) faults_ |= F_FAULT_STOP | stop_cause_;

    // mode. The RC's drive switch (SD) always drives through the robot computer (protocol 10: STATE carries the sticks;
    // its lidar guard shapes them and they come back as CMDs). MANUAL, the sticks straight to the base, only on the
    // direct switch (SA, Dec 1: never by itself, whatever the computer is doing), and only on a flip: the switch seen
    // off by the receiver since the last MANUAL. No RC link (boot, failsafe) is not "off", so a radio switched on with
    // SA already on, or a link that drops and returns mid-MANUAL, never starts it. It stays until SA goes off or the
    // link goes. Dec 2 (Fernando): SA is 3-position: up off, middle MANUAL (the controller's ramp: acceleration and
    // braking limits), down MANUAL RAW (the sticks' speeds straight to the wheels, no ramp, for grip tests); moving
    // between middle and down is no new flip
    float sa = in.rc[RC_DIRECT_CH];
    bool rc_direct = in.rc_ok && sa > -0.5f;
    rc_raw_ = in.rc_ok && sa > 0.5f;
    if (in.rc_ok && !rc_direct) rc_rearm_ = true;
    bool manual = rc_direct && (mode_ == MODE_MANUAL || rc_rearm_);
    if (manual) rc_rearm_ = false;
    bool want_auto = link_ok && cmd_.req_mode == REQ_AUTO && !fault_stop_;
    if (in.estop) {
        if (mode_ != MODE_ESTOP) {
            ctl_.reset();
            feed_.reset();
            for (auto& f : fly_) f.reset();
        }
        mode_ = MODE_ESTOP;
        ramp_out_ = false;                        // motor power is already off in hardware
    } else if (mode_ == MODE_ESTOP) {
        mode_ = MODE_DISARMED;                    // released: the robot computer must ask for AUTO again
        t_stopped_us_ = t_us_;
    } else if (manual) {
        mode_ = MODE_MANUAL;
        ramp_out_ = false;
    } else if (mode_ == MODE_MANUAL) {
        mode_ = MODE_DISARMED;                    // the switch or the RC link went: ramp to rest first (below)
        ramp_out_ = true;
        t_stopped_us_ = t_us_;
    } else if (mode_ == MODE_DISARMED || mode_ == MODE_BOOT) {
        // re-arm only on a fresh request: a CMD that arrived after the stop, and once a ramp out of MANUAL is done
        if (want_auto && !ramp_out_ && t_cmd_us_ >= t_stopped_us_) {
            mode_ = MODE_AUTO;
            t_armed_us_ = t_us_;
            ctl_.reset();
            wheel_test_reset();
        }
    } else if (mode_ == MODE_AUTO && !want_auto) {
        // ramp to a stop first (the motor test's wheels too); disarm once the base has been at rest for 0.5 s
        bool still = ctl_.v_cmd.norm() < 0.01f && fabsf(ctl_.w_cmd) < 0.01f && !wheel_test_on_;
        if (!still) {
            t_stopped_us_ = t_us_;
        } else if (t_us_ - t_stopped_us_ > 500 * MS) {
            mode_ = MODE_DISARMED;
            t_stopped_us_ = t_us_;
        }
    }

    // the profile in force: kid turns on at once, off only with the base at rest (never a jump in limits mid-drive)
    if (have_cmd_ && link_ok) {
        bool at_rest = ctl_.v_cmd.norm() < 0.01f && fabsf(ctl_.w_cmd) < 0.01f && !wheel_test_on_;
        if (cmd_.profile == PROFILE_KID) profile_ = PROFILE_KID;
        else if (at_rest) profile_ = PROFILE_ADULT;
    }

    float wheel_cmd[prm::N_WHEELS] = {};
    bool enable = false;
    if (mode_ == MODE_AUTO) {
        run_base(dt, want_auto, in, wheel_cmd);
        enable = true;
    } else if (mode_ == MODE_MANUAL) {
        wheel_test_reset();                       // the RC took over: its sticks drive (the controller's own ramp)
        // the speed switch (SC) picks the top speed, turn rate and limits (slow: the kid profile's), computer or not
        float sc = in.rc[RC_SPEED_CH];
        int sm = sc < -0.33f ? 0 : (sc > 0.33f ? 2 : 1);
        const float* p = sm == 0 ? prm::KID_LIMITS : prm::ADULT_LIMITS;
        Limits L{p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7]};
        float vmax = MANUAL_SPEEDS[sm] < L.max_speed ? MANUAL_SPEEDS[sm] : L.max_speed, wmax = MANUAL_TURNS[sm] < L.max_yaw_rate ? MANUAL_TURNS[sm] : L.max_yaw_rate;
        ctl_.set_limits(L, vmax);
        Vec2 vb(in.rc[1] * vmax, -in.rc[0] * vmax);
        float w = -in.rc[3] * wmax;
        float yaw = odom_.pose.yaw;
        if (bumper_) vb = Vec2(), w = 0.0f;
        if (rc_raw_) {
            // RAW (SA down): the sticks' twist straight to the wheels, no ramp (the motors' own speed loops are the
            // only limit); the controller follows it, so leaving RAW ramps from what the wheels are doing
            wheel_speeds(vb.x, vb.y, w, wheel_cmd);
            float peak = 0.0f;
            for (int i = 0; i < prm::N_WHEELS; ++i) peak = fabsf(wheel_cmd[i]) > peak ? fabsf(wheel_cmd[i]) : peak;
            float k = peak > prm::MAX_WHEEL_SPEED ? prm::MAX_WHEEL_SPEED / peak : 1.0f;
            for (int i = 0; i < prm::N_WHEELS; ++i) wheel_cmd[i] *= k;
            ctl_.v_cmd = body_to_world(vb * k, yaw);
            ctl_.a_cmd = Vec2();
            ctl_.w_cmd = w * k;
        } else {
            ctl_.velocity_step(dt, body_to_world(vb, yaw), w, yaw, 0.0f, wheel_cmd);
        }
        enable = true;
    } else if (ramp_out_) {
        // MANUAL ended: a ramped stop with the motors still enabled, then disarmed (never a cut at speed)
        ctl_.set_limits(limits(), 0.0f);
        ctl_.velocity_step(dt, Vec2(), 0.0f, odom_.pose.yaw, 0.0f, wheel_cmd);
        enable = true;
        if (ctl_.v_cmd.norm() < 0.01f && fabsf(ctl_.w_cmd) < 0.01f) {
            ramp_out_ = false;
            t_stopped_us_ = t_us_;
            ctl_.reset();
        }
    } else {
        ctl_.reset();
        wheel_test_reset();
    }
    drive_motors(enable, wheel_cmd, out);
    run_module(dt, mode_ == MODE_AUTO && want_auto, in, out);
    out.buzzer = 0;
    out.led = mode_;

    // the SD log: the base at rest (commanded and measured) and not MANUAL; quiet LOG_QUIET_US after the last motion
    bool at_rest = mode_ != MODE_MANUAL && !ramp_out_ && !wheel_test_on_ && ctl_.v_cmd.norm() < 0.01f &&
                   fabsf(ctl_.w_cmd) < 0.01f;
    for (int i = 0; i < prm::N_WHEELS && at_rest; ++i)
        if (fabsf(wheel_cmd_[i]) > 1e-3f || fabsf(fb_[i].vel) > 0.5f) at_rest = false;
    if (!at_rest || first_log_) t_moving_us_ = t_us_;
    first_log_ = false;
    log_tick(in, ctl_.max_speed, enable, link_ok, gap);
    prev_link_ok_ = link_ok;
    prev_fault_stop_ = fault_stop_;
    prev_mode_ = mode_;
    prev_rc_ok_ = in.rc_ok ? 1 : 0;

    if (t_us_ >= t_state_next_) {
        t_state_next_ = t_us_ + prm::STATE_PERIOD_US;
        send_state(in);
        if (log_.recording()) {
            LogOdom o{odom_.pose.x, odom_.pose.y, odom_.pose.yaw, odom_.vx, odom_.vy, odom_.wz, odom_.slip, odom_.roll,
                      odom_.pitch, last_v_bus_};
            log_.rec(LR_ODOM, (uint32_t)t_us_, &o, sizeof o);
        }
    }
    if (t_us_ >= t_info_next_) {
        t_info_next_ = t_us_ + INFO_PERIOD_US;
        send_info(in);
    }
    if (t_us_ >= t_diag_next_) {
        t_diag_next_ = t_us_ + DIAG_PERIOD_US;
        send_diag();
    }
    // the SD logger: the card's writes, the host's commands, a transfer; its blocking steps only while quiet
    bool quiet = t_us_ - t_moving_us_ >= LOG_QUIET_US;
    bool disarmed = quiet && (mode_ == MODE_DISARMED || mode_ == MODE_BOOT || mode_ == MODE_ESTOP);
    log_blocked_ = log_.service(LogCtx{t_us_, quiet, disarmed}, *this);
    out.dbg_v_cmd[0] = ctl_.v_cmd.x;
    out.dbg_v_cmd[1] = ctl_.v_cmd.y;
    out.dbg_w_cmd = ctl_.w_cmd;
    for (int i = 0; i < prm::N_WHEELS && i < 4; ++i) out.dbg_wheel_cmd[i] = wheel_cmd_[i];
}

}  // namespace fw
