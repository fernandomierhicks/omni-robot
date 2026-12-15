// The hardware boundary of the firmware core (design.md 30). Every millisecond the board layer (src/main.cpp on the
// Teensy, sil/sil_api.cpp in the sim) fills HwInputs from the peripherals, calls Firmware::tick(), and drives the
// peripherals from HwOutputs. Nothing else crosses: the core never touches a register, so the same core runs on the
// Teensy and inside the MuJoCo sim (SIL).
//
// Plain C structs with fixed sizes: sil/omni_fw_sil.py mirrors them with ctypes (and checks sizeof at load).
#pragma once

#include <stdint.h>

#define FW_CAN_MAX 16
#define FW_IMU_MAX 4
#define FW_IMU_RAW_MAX 24

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t id;        // 11-bit standard id, or 29-bit when ext (CubeMars servo mode answers extended frames only)
    uint8_t len;
    uint8_t data[8];
    uint8_t ext;        // 1: extended (29-bit) id
    uint8_t _pad[2];
    // design.md 10: when the frame finished arriving, MCU clock (the board stamps it in the CAN RX interrupt);
    // 0 = not stamped (the core uses the tick's time). Unused on frames to send
    uint64_t t_rx_us;
} FwCanFrame;

// one BNO085 sample: its own time, not the tick's (design.md 10). The board stamps the INT line's falling edge in its
// interrupt and turns each SH-2 report's delay into a sample time (sh2.h); a FIFO read with several samples keeps
// each one's time
typedef struct {
    uint64_t t_us;                 // when the BNO085 sampled it, MCU clock (0 = unknown: the tick's time)
    float quat[4];                 // game rotation vector, w x y z (yaw starts at 0)
    float gyro[3];                 // rad/s, calibrated
    float accel[3];                // m/s^2, with gravity
} FwImuSample;

// one BNO085 report as it came (Dec 2, the SD log: the accelerometer at 500 Hz, the gyro at 400 Hz, the game rotation
// vector at 100 Hz), at its own sample time. The 100 Hz FwImuSample the host gets is built from these by the board
enum { FW_IMU_ACCEL = 1, FW_IMU_GYRO = 2, FW_IMU_RV = 3 };
typedef struct {
    uint64_t t_us;                 // when the BNO085 sampled it, MCU clock
    uint8_t kind;                  // FW_IMU_ACCEL (m/s^2), FW_IMU_GYRO (rad/s), FW_IMU_RV (w x y z)
    uint8_t _pad[3];
    float v[4];
    uint32_t _pad2;
} FwImuRaw;

typedef struct {
    uint64_t t_us;                 // MCU clock, microseconds since boot
    // CAN1 (drive motors, 1 Mbit/s): frames received since the last tick
    uint32_t n_can_rx;
    FwCanFrame can_rx[FW_CAN_MAX];
    // BNO085 over SPI (100 Hz): the samples since the last tick, oldest first
    uint32_t imu_n;
    FwImuSample imu[FW_IMU_MAX];
    // flywheel ESC (bidirectional DShot): a new eRPM frame per channel?
    uint32_t fly_new[2];
    float fly_erpm[2];             // electrical rpm
    // feed motor controller (RoboClaw packet serial): measured wheel speeds
    uint32_t feed_new;
    float feed_speed[2];           // rad/s at the feed wheels
    // tilt servo (STS3250 serial bus): present position
    uint32_t tilt_new;
    float tilt_pos;                // rad, module tilt (+ = toward the thrower)
    // digital inputs
    uint32_t beam_catch;           // 1 = the catch beam is blocked (a ball in the pocket)
    uint32_t beam_feed_exit;       // 1 = the feed-exit beam is blocked
    uint32_t estop;                // 1 = the e-stop chain is open (motor power is off)
    uint32_t bumper;               // 1 = a bumper switch is pressed
    float v_bus;                   // V, battery (the INA3221's CH1 bus voltage on the robot; else an ADC divider)
    // RC receiver (ELRS / CRSF): link up, channels -1..1
    uint32_t rc_ok;
    float rc[8];
    // time references (design.md 10): edges the board's timers made or captured since the last tick, MCU clock;
    // 0 = none
    uint64_t sync_fired_us;        // SYNC_OUT rose (the robot computer's GPIO stamps the same edge)
    uint64_t cam_fired_us;         // CAM_TRIG pulsed both cameras' FSIN (external-trigger mode)
    uint64_t strobe_rise_us;       // the left camera's STROBE rose: its exposure started ...
    uint32_t strobe_width_us;      // ... and lasted this long
    // CAN1's health this tick (Dec 1; the board reads the controller, i.MX RT FlexCAN ESR1 / ECR): error flags seen
    // (bit 0 BIT0, 1 BIT1, 2 ACK, 3 CRC, 4 FORM, 5 STUFF), fault confinement (0 active, 1 passive, 2 bus off), its error
    // counters, frames lost to an overwritten receive mailbox, frames that found no free transmit mailbox. All 0 = fine
    uint32_t can_err_flags;
    uint32_t can_fltconf;
    uint32_t can_tec, can_rec;
    uint32_t can_rx_overrun;
    uint32_t can_tx_full;
    uint32_t reset_cause;          // why the MCU last reset (the board's reset status at boot; DiagBody.reset_cause)
    // Dec 2, the SD log: the BNO085's reports since the last tick, oldest first; the board's last loop (its inputs, the
    // tick, its outputs, USB), us (0 = not measured: the SIL)
    uint32_t imu_raw_n;
    FwImuRaw imu_raw[FW_IMU_RAW_MAX];
    uint32_t loop_us;
    float i_bus;                   // Dec 3: A, the main battery's current (+ = out of the pack; 0 = not measured)
    float v_12, i_12;              // Dec 14: the 12 V rail (the arm's converter), V and A: the INA3221's CH2 (0 = not measured)
    float v_19, i_19;              // Dec 14: the 19 V rail (the computer's converter): the INA3221's CH3 (0 = not measured)
} FwHwInputs;

typedef struct {
    // CAN1 frames to send this tick
    uint32_t n_can_tx;
    FwCanFrame can_tx[FW_CAN_MAX];
    // flywheel ESC: throttle 0..1 (bidirectional DShot 48..2047); 0 = DShot 0 (disarmed, the wheel coasts)
    float fly_throttle[2];
    uint32_t fly_brake;            // 1 = with a zero throttle, brake (AM32 "brake on stop") instead of coasting
    // feed motor controller: wheel speed command, rad/s. 0 = hold the wheel where it stopped (position hold)
    float feed_speed_cmd[2];
    // tilt servo: goal position, rad
    float tilt_cmd;
    uint32_t tilt_enable;
    uint32_t buzzer;               // 1 = sound (start-of-motion chirp, fire warning)
    uint32_t led;                  // status LED pattern id
    // not hardware: the controller's internal state, for the sim's logs and tests
    float dbg_v_cmd[2];            // commanded velocity, odom frame
    float dbg_w_cmd;
    float dbg_wheel_cmd[4];        // rad/s sent to the drive motors
    // time references: when the board's timers fire next, MCU clock (it arms a hardware compare for each; the core
    // schedules them so the edges are exact: SYNC_OUT on whole seconds, CAM_TRIG at the camera rate)
    uint64_t sync_next_us;
    uint64_t cam_next_us;
} FwHwOutputs;

#ifdef __cplusplus
}
#endif
