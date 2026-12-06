// The MCU firmware's top level (design.md 4, 14, 30): the safety authority under the robot computer.
//
// Every 1 ms tick: read the hardware (HwInputs), update odometry, decide the mode, run the base controller and the
// module, and write the hardware (HwOutputs). Between ticks, bytes from the robot computer arrive (rx) and leave (tx).
//
// Modes
//   DISARMED   drive motors disabled, flywheels off, feed holding. Boot state; also after the link has been lost and
//              the base has stopped, and after the e-stop is released (the robot computer must ask for AUTO again)
//   AUTO       the robot computer's CMDs drive the base and the module, inside this firmware's limits (the profile's caps;
//              the robot computer can only ask for less)
//   MANUAL     the sticks drive the base directly, without the robot computer's lidar guard, at MANUAL_SPEED (Dec 2:
//              SA middle through the controller's ramp; SA down RAW, the sticks' speeds straight to the wheels). Only
//              on the RC's direct switch (Dec 1, Fernando: SA on ch 8, RC_DIRECT_CH), never by itself: the RC's drive
//              switch (SD on ch 5, RC_DRIVE_CH) always drives through the robot computer (STATE carries the sticks,
//              mode_manager's lidar guard shapes them, they come back as CMDs), and with no computer it drives
//              nothing. MANUAL starts only on a flip: the direct switch seen off on a live RC link since the last
//              MANUAL (a radio switched on with SA already on, or a link that drops and returns, never starts it).
//              Leaving it (the switch, or the RC link lost) reports DISARMED at once but ramps the base to rest with
//              the motors still enabled, then disables them: never a cut at speed
//   ESTOP      the e-stop chain is open: motor power is already off in hardware; everything is reset
// Rules (design.md 14): every stop is ramped; no CMD for CMD_TIMEOUT -> ramped stop, flywheels off; a bumper ->
// ramped stop (only with HAS_BUMPERS: the arm robot has no switches yet); firing needs AUTO, the flywheels at speed and
// no bumper. A CMD must pass cmd_ok() (this protocol version, known enums, finite numbers in range) or it is dropped
// and counted (cmd_rejected): a dropped CMD is no heartbeat. The kid profile turns on at once and off only with the
// base at rest.
// The motor test (DRIVE_WHEELS, AUTO only): each wheel at the speed asked, capped (WHEEL_TEST_MAX) and ramped per
// wheel (at the CMD's a_brake up to WHEEL_TEST_ACCEL_MAX, else WHEEL_TEST_ACCEL); a lost link, a disarm or another drive mode ramps the wheels to rest first, then the base controller resumes.
// The fault stop: in AUTO, a low pack (under BATT_LOW for BATT_LOW_HOLD_US), a motor error or a silent motor -> a
// ramped stop, then DISARMED. A silent motor counts only when the base needs it: while the base controller drives
// (VEL_BODY, GOTO) or while that wheel is being turned (the motor test asking for it, a ramp): armed at rest
// (DRIVE_IDLE, the motor test between pushes) or turning the other wheels, a robot with motors missing tests the ones
// it has, and drives nothing else (STATE reports each silent motor as DM_NO_REPLY). It latches (FAULT_STOP) until the robot computer asks for DISARM (its mode ended) with the pack at
// BATT_LOW + BATT_RESUME or more; only then does a request for AUTO re-arm (which clears the motors' errors). MANUAL is
// not stopped: the RC operator (the direct switch) keeps the sticks to move the robot off.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "base.h"
#include "ak_motor.h"
#include "dm_motor.h"
#include "fw_params_select.h"
#include "hw_io.h"
#include "module.h"
#include "protocol.h"
#include "sd_log.h"

namespace fw {

enum McuMode : uint8_t { MODE_BOOT = 0, MODE_DISARMED = 1, MODE_AUTO = 2, MODE_MANUAL = 3, MODE_ESTOP = 4 };

// the RC's switches (0-based channels, radio/README.md): > 0.5 is on (both 3-position switches only fully down)
constexpr int RC_DRIVE_CH = 4;   // ch 5, SD: drive, through the robot computer and its lidar guard
constexpr int RC_DIRECT_CH = 7;  // ch 8, SA: MANUAL, the sticks straight to the base (no lidar guard)
constexpr int RC_SPEED_CH = 6;   // ch 7, SC: the speed mode, up slow, middle medium, down fast (as mode_manager reads it)
// MANUAL / RAW by SC (Dec 2, Fernando: the speed modes' tops, not 1 m/s): full stick's speed (m/s) and turn (rad/s),
// as mode_manager's speed_slow / medium / fast and turn_slow / medium / fast; slow drives on the kid profile's limits.
// Dec 5 (Fernando): nothing drives above 2 m/s for now, RC direct included
constexpr float MANUAL_SPEEDS[3] = {prm::KID_LIMITS[0], 1.4f, 2.0f};
constexpr float MANUAL_TURNS[3] = {2.0f, 2.5f, 3.0f};

enum Fault : uint16_t {
    F_LINK_LOST = 1 << 0,        // no CMD for CMD_TIMEOUT
    F_ESTOP = 1 << 1,
    F_BUMPER = 1 << 2,
    F_MOTOR_ERR = 1 << 3,        // a drive motor reports an error code (over-current, temperature, ...)
    F_MOTOR_SILENT = 1 << 4,     // a drive motor stopped replying
    F_LOW_BATT = 1 << 5,
    F_IMU_SILENT = 1 << 6,
    F_FLY_TELEM = 1 << 7,        // no eRPM telemetry while the flywheels run
    F_FAULT_STOP = 1 << 8,       // the fault stop is latched (LOW_BATT, MOTOR_ERR or MOTOR_SILENT in AUTO). While it
                                 // holds, the cause's bit stays set and the motor that caused it keeps its code in
                                 // STATE dm_err (Dec 1: the robot computer can say which motor and why)
};

constexpr float BATT_RESUME = 1.2f;              // V over BATT_LOW to re-arm (0.2 V a cell on 6S): a resting low pack
                                                 // recovers less (est)
constexpr uint64_t BATT_LOW_HOLD_US = 1000000;   // under BATT_LOW this long: a low pack, not a current spike's sag (est)
constexpr uint64_t ARM_GRACE_US = 200000;        // after arming, the motors' enable and error clear before they count
// the motor test (DRIVE_WHEELS): each wheel's own speed, for a person at the console with the wheels up. Capped here
// whatever the host asks (and by CMD speed_cap / WHEEL_RADIUS), ramped per wheel; leaving it ramps every wheel to rest
// before the base controller takes over again
constexpr float WHEEL_TEST_MAX = prm::MAX_WHEEL_SPEED;  // rad/s: the motor's own limit, so it is tested at full speed
                                                        // (the arm robot's AK40-10: 37.2 rad/s, 355 rpm: 0.95 of
                                                        // its no-load speed at 24 V, measured Nov 13)
constexpr float WHEEL_TEST_ACCEL = 20.0f;        // rad/s^2 per wheel (est): rest to the arm robot's top in 2.2 s;
                                                 // the default, and every ramp to rest on leaving the test
// protocol 9: the host may ask for another ramp (CMD a_brake), up to this: a step for a bare wheel (its motor's
// current limit sets the real rate: ~3000 rad/s^2 on an AK40-10 with a 140 mm wheel, est), to load the wheel's
// inertia on the bench and compare with the sim
constexpr float WHEEL_TEST_ACCEL_MAX = 2000.0f;

enum BasePhase : uint8_t { PH_TRACK = 0, PH_COAST = 1, PH_BRAKE = 2, PH_HOLD = 3 };

class Firmware : private LogTx {
public:
    void init();
    void tick(const FwHwInputs& in, FwHwOutputs& out);
    // the SD flight logger (sd_log.h, Dec 2): the board's card (null: none) and the RAM ring (a multiple of 512 bytes);
    // log_boot() in the board's setup, before its watchdog (trims a file a reset cut, creates the next one)
    void attach_log(LogCard* card, uint8_t* ring, size_t cap);
    void log_boot(uint64_t t_us) { log_.boot(t_us); }
    const SdLog& log() const { return log_; }
    // bytes from the robot computer; t_rx_us = when they were read (MCU clock), the CMD's arrival for the time sync's echo
    // (0 = unknown: the next tick's time)
    void rx(const uint8_t* data, size_t n, uint64_t t_rx_us = 0);
    size_t tx(uint8_t* out, size_t cap);

    // read-only views for tests and the sim's logs
    McuMode mode() const { return mode_; }
    uint16_t faults() const { return faults_; }
    const Odometry& odom() const { return odom_; }
    const BaseController& ctl() const { return ctl_; }
    const CmdBody& cmd() const { return cmd_; }

private:
    void handle_can(const FwHwInputs& in, float dt);
    void run_base(float dt, bool auto_ok, const FwHwInputs& in, float* wheel_cmd);
    void run_module(float dt, bool auto_ok, const FwHwInputs& in, FwHwOutputs& out);
    void drive_motors(bool enable, const float* wheel_cmd, FwHwOutputs& out);
    void send_state(const FwHwInputs& in);
    void send_imu(const FwImuSample& s);
    void send_info(const FwHwInputs& in);
    void send_diag();
    void diag_frame(int i);
    void diag_tick(const FwHwInputs& in, uint64_t gap_us);
    void send_time(uint64_t t, uint8_t kind, uint32_t seq, uint32_t value);
    void time_refs(const FwHwInputs& in, FwHwOutputs& out);
    void push_tx(const uint8_t* d, size_t n);
    Limits limits() const;
    static bool cmd_ok(const CmdBody& c);
    // LogTx: the logger's frames into the link's buffer
    size_t room() override;
    void send(uint8_t type, const void* body, size_t n) override;
    void log_tick(const FwHwInputs& in, float speed_cap, bool enabled, bool link_ok, uint64_t gap_us);

    // the SD log
    SdLog log_;
    bool log_blocked_ = false;              // the last tick did a blocking card step: this tick's gap is forgiven
    uint64_t t_moving_us_ = 0;              // the last tick the base wasn't at rest (LOG_QUIET_US after it: quiet)
    bool prev_link_ok_ = false;
    bool prev_fault_stop_ = false;
    uint8_t prev_mode_ = MODE_BOOT;
    uint32_t log_tick_n_ = 0;
    uint8_t prev_rc_ok_ = 0;
    uint8_t seq_log_ = 0;
    bool first_log_ = true;

    McuMode mode_ = MODE_BOOT;
    uint16_t faults_ = 0;
    uint64_t t_us_ = 0;
    bool first_ = true;

    // link
    FrameDecoder dec_;
    CmdBody cmd_{};
    bool have_cmd_ = false;
    bool cmd_new_ = false;
    uint64_t t_cmd_us_ = 0;
    uint64_t t_cmd_rx_us_ = 0;   // when the last CMD's bytes were read (0: not stamped)
    uint64_t echo_host_ = 0, echo_rx_us_ = 0;
    uint16_t cmd_count_ = 0;
    uint8_t seq_state_ = 0, seq_imu_ = 0, seq_info_ = 0, seq_time_ = 0;
    uint16_t cmd_rejected_ = 0;             // CMDs dropped by cmd_ok()
    uint16_t tick_late_ = 0;                // ticks more than 1.5 ms after the last
    uint32_t tick_max_us_ = 0;              // the longest gap between ticks since the last STATE
    uint8_t profile_ = PROFILE_ADULT;       // the profile in force (kid on at once, off only at rest)

    // time references (design.md 10): the next scheduled edges and their counters
    uint64_t sync_next_ = 0, cam_next_ = 0, cam_first_ = 0;
    uint32_t sync_seq_ = 0, cam_seq_ = 0, cam_k_ = 0;
    uint64_t cam_last_fired_ = 0;
    uint64_t t_state_next_ = 0, t_info_next_ = 0, t_diag_next_ = 0;

    // diagnostics (DIAG, protocol 11, Dec 1): the drive motors' and CAN1's health, counted per DIAG period
    uint8_t seq_diag_ = 0;
    uint16_t dg_rx_[4]{};                    // each motor's frames this period
    uint64_t dg_max_gap_us_[4]{};            // ... its longest silence between frames this period
    uint64_t t_last_rx_us_[4]{};             // ... when its last frame came (0: none yet)
    uint16_t dg_silent_[4]{};                // since boot: times it went silent
    bool was_silent_[4]{};
    uint16_t dg_err_ticks_[6]{};
    uint8_t dg_tec_ = 0, dg_rec_ = 0, dg_fltconf_ = 0, last_fltconf_ = 0;
    uint16_t dg_bus_off_ = 0, dg_rx_overrun_ = 0, dg_tx_full_ = 0, dg_rx_other_ = 0;
    uint32_t dg_rx_total_ = 0;
    uint32_t dg_tick_max_us_ = 0;
    uint32_t reset_cause_ = 0;
    uint8_t txbuf_[8192];                    // (Dec 2: 4096; a log transfer's chunks share it, behind a reserve)
    size_t tx_head_ = 0, tx_tail_ = 0;

    // drive motors
    DmFeedback fb_[prm::N_WHEELS]{};
    bool fb_valid_[prm::N_WHEELS]{};
    uint64_t t_fb_us_[prm::N_WHEELS]{};      // the tick that got each motor's last reply (the silent-motor fault)
    uint64_t t_enable_us_[prm::N_WHEELS]{};
    float wheel_cmd_[prm::N_WHEELS]{};
    bool wheel_enabled_ = false;               // CubeMars: armed (velocity commands) or coasting
    uint32_t ak_next_ = 0;                     // CubeMars: the motor whose turn it is (one frame per AK_CMD_EVERY_TICKS)
    uint32_t ak_tick_ = 0;                     // ... ticks counted for that
    uint8_t ak_err_[prm::N_WHEELS]{};          // ... each one's last status error (AkErr)
    float wheel_test_[prm::N_WHEELS]{};        // the motor test's ramped wheel speeds (DRIVE_WHEELS), rad/s
    float wheel_cur_[prm::N_WHEELS]{};         // each motor's reported current, A (AK40-10 status; STATE wheel_cur)
    bool wheel_test_on_ = false;               // ... running, or ramping its wheels down after it ended
    void wheel_test_reset();
    bool wheel_silent(int i) const;            // no reply from wheel i's motor for DM_FEEDBACK_TIMEOUT
    bool silent_matters(int i) const;          // wheel i silent would stop the base: driving, or turning that wheel

    // base
    BaseController ctl_;
    Odometry odom_;
    float hold_yaw_ = 0.0f;
    bool hold_yaw_set_ = false;
    BasePhase phase_ = PH_TRACK;
    uint64_t brake_key_ = 0;
    Pose hold_pose_;
    uint64_t t_stopped_us_ = 0;
    uint64_t t_armed_us_ = 0;
    uint64_t t_batt_low_us_ = 0;     // since when the pack reads under BATT_LOW (0: it doesn't)
    bool fault_stop_ = false;
    uint16_t stop_cause_ = 0;           // the fault bits that latched the fault stop (held until it clears)
    uint8_t stop_err_[4] = {};          // each motor's code when it latched it (0: not this one; DM_NO_REPLY: silent)
    bool ramp_out_ = false;          // MANUAL just ended: ramping the base to rest before the motors are disabled
    bool rc_rearm_ = false;
    bool rc_raw_ = false;            // SA fully down: MANUAL's RAW drive (no ramp, Dec 2)          // the direct switch was seen off on a live link since the last MANUAL (it may start)
    bool bumper_ = false;            // a bumper is pressed (always false without HAS_BUMPERS)

    // module
    FlywheelLoop fly_[2];
    uint64_t t_fly_telem_us_ = 0;
    Feed feed_;
    uint16_t fire_seq_done_ = 0;
    uint16_t fire_rejected_ = 0;
    bool fire_init_ = false;
    float fly_target_ = 0.0f;    // rad/s
    bool fly_ready_ = false;
    float tilt_cmd_ = 0.0f;
    float tilt_meas_ = 0.0f;
    float feed_speed_meas_[2]{};
    uint64_t t_imu_us_ = 0;
    float last_v_bus_ = 0.0f;
};

}  // namespace fw
