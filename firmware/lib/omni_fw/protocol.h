// The robot computer <-> MCU link (design.md 5: a small custom protocol, not micro-ROS; design.md 30). USB serial on the
// Teensy (native USB, 480 Mbit/s), a TCP socket in the sim. Python mirror: ros/src/omni_mcu/omni_mcu/protocol.py
// (test_v11.py checks the two against each other through the SIL library).
//
// Frame:   COBS( payload | crc16 ) 0x00         crc16 = CRC-16/CCITT-FALSE over the payload, little-endian
// Payload: type u8 | seq u8 | body (packed, little-endian)
//
//   CMD   0x01  host -> MCU, 100 Hz (it is also the heartbeat: none for CMD_TIMEOUT -> ramped stop)
//   STATE 0x81  MCU -> host, 200 Hz: odometry, module, beams, mode, faults, time-sync echo
//   IMU   0x82  MCU -> host, every BNO085 sample (100 Hz), stamped with its own sample time (protocol 4)
//   INFO  0x83  MCU -> host, 10 Hz: the protocol version, the firmware build, the RC receiver, the drive motors'
//               temperatures (the operator console)
//   TIME  0x84  MCU -> host, protocol 4 (design.md 10): an edge of a time reference, MCU clock: the 1 Hz SYNC_OUT
//               pulse the robot computer also stamps on a GPIO (clock_sync.py), each camera trigger (120 Hz), the left
//               camera's measured exposure (STROBE)
//   LOG_CMD  0x02  host -> MCU, protocol 12 (Dec 2): the SD flight logger (sd_log.h): start, stop, list, get, ack,
//               delete, status, abort
//   LOG_INFO 0x86  MCU -> host: the logger's status (1 Hz), a command's result, list entries, a transfer's begin / end
//   LOG_DATA 0x87  MCU -> host: one chunk of a file being transferred (LogDataHead + up to LOG_CHUNK bytes)
//
// Times: everything the MCU stamps is its own clock, microseconds since boot, taken where the event happened, not
// when the tick got to it: the CMD's arrival (echo_rx_us) when its last byte was read, a drive motor's position at
// its CAN reply's interrupt less the reply's own length, an IMU sample from the BNO085's timestamps.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace fw {

enum MsgType : uint8_t { MSG_CMD = 0x01, MSG_LOG_CMD = 0x02, MSG_STATE = 0x81, MSG_IMU = 0x82, MSG_INFO = 0x83,
                         MSG_TIME = 0x84, MSG_DIAG = 0x85, MSG_LOG_INFO = 0x86, MSG_LOG_DATA = 0x87 };
enum TimeKind : uint8_t { TE_SYNC = 1, TE_CAM_TRIGGER = 2, TE_CAM_STROBE = 3 };

constexpr uint16_t PROTOCOL_VERSION = 13;     // bump with any change to the bodies below (and in protocol.py)
                                              // 13 (Dec 14): InfoBody.v_12, i_12, v_19, i_19: the 12 V and 19 V
                                              //     rails (the INA3221's CH2 and CH3)
                                              // 12: LOG_CMD / LOG_INFO / LOG_DATA (Dec 2): the SD flight logger;
                                              //     InfoBody.i_bus (Dec 3: the battery current, the INA3221)
                                              // 6: CmdBody.protocol (the MCU drops a CMD of another version);
                                              //    StateBody.cmd_rejected, tick_late, tick_max_us
                                              // 7: DRIVE_WHEELS (each wheel's speed: the console's motor test);
                                              //    StateBody.wheel_cmd, wheel_vel
                                              // 8: StateBody.dm_err DM_NO_REPLY for a motor that isn't answering
                                              //    (which wheels are there: the console's health)
                                              // 9: StateBody.wheel_cur (each motor's current); DRIVE_WHEELS takes
                                              //    its ramp in CmdBody.a_brake (the wheel-load captures)
                                              // 10: StateBody.rc_ok, rc_direct, rc[8]: the RC sticks at 200 Hz, so
                                              //    the robot computer drives from them through its lidar guard
                                              //    (mode_manager); MANUAL only as the deliberate fallback (firmware.h)
                                              // 11: DIAG (Dec 1): the drive motors' and CAN1's health at 10 Hz (a
                                              //    motor that goes silent: which one, the others, the bus, the link)
constexpr uint8_t DM_NO_REPLY = 0xFF;         // StateBody.dm_err only: no reply from this motor for
                                              // DM_FEEDBACK_TIMEOUT (unplugged, unpowered, wrong id), never a
                                              // motor's own code
constexpr uint32_t INFO_PERIOD_US = 100000;
constexpr uint32_t DIAG_PERIOD_US = 100000;

enum ReqMode : uint8_t { REQ_DISARM = 0, REQ_AUTO = 1 };
enum Profile : uint8_t { PROFILE_ADULT = 0, PROFILE_KID = 1 };
// DRIVE_WHEELS (protocol 7): each wheel's own speed, the motor test (wheels up). 3 is not a command: STATE reports
// coasting / braking after a catch as 3
enum DriveMode : uint8_t { DRIVE_IDLE = 0, DRIVE_VEL_BODY = 1, DRIVE_GOTO = 2, DRIVE_WHEELS = 4 };
enum CmdFlags : uint8_t {
    CMD_HOLD_YAW = 1,            // VEL_BODY: with wz = 0, hold the heading (teleop)
};

#pragma pack(push, 1)
struct CmdBody {
    uint64_t t_host_ns;          // the host's clock when sent (time sync)
    uint8_t req_mode;            // ReqMode
    uint8_t profile;             // Profile
    uint8_t drive_mode;          // DriveMode
    uint8_t flags;               // CmdFlags
    float a, b, c;               // VEL_BODY: vx, vy, wz (body). GOTO: x, y, yaw (odom frame). WHEELS: wheels 1-3,
    float v_end;                 //   v_end wheel 4, rad/s at the wheel (the motors' order, fw_params DM_IDS); GOTO:
                                 //   pass through the target at this speed (moving catch), 0 = stop there
    float a_cap;                 // extra acceleration cap (m/s^2), 0 = none
    float speed_cap;             // m/s, 0 = the profile's
    uint64_t t_brake_us;         // GOTO: at this MCU time stop tracking the target: hold the commanded velocity for
    float coast_s;               //   coast_s, then brake at a_brake to rest and hold there (the catch: design.md 22)
    float a_brake;               //   (0 = no schedule). WHEELS (protocol 9): each wheel's ramp, rad/s^2 (0 = the
                                 //   firmware's WHEEL_TEST_ACCEL; capped at WHEEL_TEST_ACCEL_MAX). Not a_cap: the
                                 //   arm-out caps write a_cap into every request
    float tilt;                  // rad, module tilt target
    uint64_t t_tilt_us;          // at this MCU time switch the tilt to tilt_after (the dump after the catch); 0 = none
    float tilt_after;
    float fly_rpm;               // flywheel target, mechanical rpm (0 = off)
    uint16_t fire_seq;           // a new value fires one ball (if the interlocks pass)
    uint16_t protocol;           // protocol 6: the sender's PROTOCOL_VERSION; the MCU drops a CMD of any other version
};

struct StateBody {
    uint64_t t_mcu_us;           // when this state was sampled
    uint64_t echo_t_host_ns;     // the last CMD's t_host_ns ...
    uint64_t echo_rx_us;         // ... and the MCU time it arrived
    uint8_t mode;                // McuMode (firmware.h)
    uint8_t profile;
    uint8_t drive_mode;          // what the base is doing (DriveMode, or 3 = coasting / braking after a catch)
    uint8_t feed_state;          // FeedState
    uint16_t faults;             // Fault bits (firmware.h)
    uint8_t dm_err[4];           // each drive motor's last error code (0 disabled, 1 enabled, ...; DM_NO_REPLY:
                                 //   silent, protocol 8)
    float x, y, yaw;             // odometry pose, odom frame
    float vx, vy, wz;            // body twist (wheels; wz from the IMU when it is there)
    float slip;                  // m/s, wheel disagreement
    float roll, pitch;           // rad, from the BNO085
    float v_cmd_x, v_cmd_y, w_cmd;   // the controller's command, odom frame
    float fly_rpm[2];            // measured
    float fly_target_rpm;
    float tilt, tilt_cmd;        // rad: measured (servo feedback), commanded
    uint8_t beams;               // bit0 catch beam, bit1 feed-exit beam
    uint8_t fly_ready;
    uint16_t fire_seq_done;      // the last fire_seq acted on
    uint16_t fire_rejected;      // fire requests refused by the interlocks (count)
    float v_bus;
    uint16_t cmd_count;          // CMDs received (mod 2^16)
    uint16_t rx_errors;          // frames dropped (CRC, length)
    uint16_t cmd_rejected;       // protocol 6: CMDs dropped by the checks (version, a non-finite number, a value out of
                                 //   range), count: a dropped CMD is not a heartbeat
    uint16_t tick_late;          // protocol 6: ticks that came more than 1.5 ms after the one before (count)
    uint16_t tick_max_us;        // protocol 6: the longest gap between ticks since the last STATE, us
    float wheel_cmd[4];          // protocol 7: each wheel's commanded speed, rad/s (0 while disarmed)
    float wheel_vel[4];          // protocol 7: each wheel's measured speed, rad/s (its motor's feedback)
    float wheel_cur[4];          // protocol 9: each wheel motor's current, A, as its feedback reports it (the AK40-10's
                                 //   status; signed like the wheel's speed; 0 on the Damiao build)
    uint8_t rc_ok;               // protocol 10: the RC receiver's link is up (failsafe = 0)
    uint8_t rc_direct;           // protocol 10: MANUAL, the sticks driving the base directly (no lidar guard); Dec 2:
                                 //   1 = through the ramp (SA middle), 2 = RAW, no ramp (SA down)
    int16_t rc[8];               // protocol 10: channels x 1000 (-1000..1000), as INFO's; ch 5 (rc[4]) > 0.5: drive
};

struct ImuBody {
    uint64_t t_mcu_us;           // protocol 4: when the BNO085 sampled it (was: the tick that forwarded it)
    float quat[4];               // w x y z, game rotation vector
    float gyro[3];
    float accel[3];
};

struct InfoBody {
    uint64_t t_mcu_us;
    uint16_t protocol;           // PROTOCOL_VERSION
    char build[12];              // firmware build id (FW_BUILD: firmware/fw_build_id.py), zero-padded
    uint8_t rc_ok;               // the RC receiver's link is up
    uint8_t rc_manual;           // its switch asks for MANUAL (Dec 2: 1 SA middle, 2 SA down: RAW)
    int16_t rc[8];               // channels x 1000 (-1000..1000)
    uint8_t dm_t_rotor[4];       // protocol 3: each drive motor's rotor (winding) and driver (MOSFET) temperature, deg C,
    uint8_t dm_t_mos[4];         // from its CAN feedback (the console's Health tab)
    float i_bus;                 // protocol 12 (Dec 3, before its first flash): the main battery's current, A, + = out of
                                 //   the pack (the INA3221's CH1 shunt on the Teensy build; 0 where not measured)
    float v_12, i_12;            // protocol 13 (Dec 14): the 12 V rail (the arm's converter), V and A: the INA3221's CH2
    float v_19, i_19;            //   the 19 V rail (the computer's converter): its CH3. 0 where not measured or stale
};

// protocol 11: the drive motors' and CAN1's health, every DIAG_PERIOD_US. "This period" counts since the last DIAG;
// "since boot" ones only grow (the host takes differences). Wheels in the firmware's order (FL, RL, RR, FR)
struct DiagBody {
    uint64_t t_mcu_us;
    uint16_t rx_frames[4];       // each motor's status frames this period (an AK40-10 at 500 Hz: ~50)
    uint16_t max_gap_ms[4];      // each one's longest silence between two frames this period (or still open), ms
    uint16_t gap_now_ms[4];      // ms since each one's last frame, now
    uint16_t silent_events[4];   // since boot: times each went silent (no frame for 50 ms: firmware.cpp DIAG_SILENT_US)
    uint16_t can_err_ticks[6];   // this period, ticks the controller flagged: bit 0, bit 1, ACK, CRC, form, stuff errors
    uint8_t tec, rec;            // the controller's transmit / receive error counters (the highest this period)
    uint8_t fltconf;             // its worst fault confinement this period: 0 error active, 1 passive, 2 bus off
    uint8_t n_wheels;
    uint16_t bus_off;            // since boot: entries into bus off
    uint16_t rx_overrun;         // this period: frames lost to a receive mailbox overwritten before it was read
    uint16_t tx_full;            // this period: frames that found no free transmit mailbox (queued in software)
    uint16_t rx_other;           // this period: frames from an id that is no wheel's
    uint32_t rx_total;           // since boot: CAN frames received
    uint16_t tick_max_us;        // this period: the longest gap between ticks (the loop's health)
    uint16_t cmd_age_ms;         // ms since the robot computer's last CMD (the link: 65535 = none yet)
    uint32_t reset_cause;        // why the MCU last reset (the board's: on the Teensy, SRC_SRSR at boot: bit 0
                                 //   power-on / reset pin, 1 lockup or software reset (a crash, CrashReport), 3 user
                                 //   reset, 4 WDOG1 (the loop stalled 0.5 s), 7 WDOG3, 8 over-temperature); 0 = unknown.
                                 //   Bits 16-23: where the loop was then (main.cpp LoopStage: 1 USB receive, 2 CAN read,
                                 //   3 IMU poll, 4 other inputs, 5 core tick, 6 outputs, 7 USB send, 8 idle), 24-31:
                                 //   the IMU driver's phase (Bno085::Phase)
};

struct TimeBody {
    uint64_t t_mcu_us;           // the edge
    uint8_t kind;                // TimeKind
    uint8_t _r[3];
    uint32_t seq;                // SYNC: pulse number; CAM_TRIGGER: trigger number; CAM_STROBE: the trigger it follows
    uint32_t value;              // CAM_STROBE: exposure length, us; else 0
};

// protocol 12: the SD flight logger (sd_log.h). The host asks (LOG_CMD), the MCU answers with LOG_INFO (and sends
// LOG_INFO STATUS every second whatever happens, LC_NONE without a card); a GET streams LOG_DATA chunks, a window of
// them ahead of the host's cumulative ACK (arg = the number of chunks it holds from the start, in order), resent from
// the last ACK after a pause, until XFER_END (its CRC32: zlib's, over the bytes sent from the GET's first chunk)
struct LogCmdBody {
    uint8_t sub;                 // LogSub
    uint8_t _r;
    uint16_t index;              // the file (LOGnnnn): GET, ACK, DELETE
    uint32_t arg;                // START: the longest it may run, ms (0 none); GET: the first chunk; ACK: chunks held
};

struct LogInfoBody {
    uint64_t t_mcu_us;
    uint8_t info;                // LogInfoKind
    uint8_t result;              // LogResult (ACK, XFER_END)
    uint16_t index;              // the file it's about (STATUS: the recording's, or the last one's)
    uint32_t size;               // ENTRY, XFER_BEGIN, STOPPED: the file's bytes; STATUS: this recording's so far
    uint32_t chunks;             // XFER_BEGIN, XFER_END: the file's chunks
    uint32_t crc32;              // XFER_END: over the bytes sent; STOPPED: over the whole file
    uint8_t card;                // LogCardState
    uint8_t state;               // LogState
    uint8_t prepared;            // 1: the next file is created and waiting (a start is instant)
    uint8_t cmd;                 // ACK: the LogSub it answers
    uint32_t records;            // this recording's records so far
    uint32_t dropped;            // ... dropped (the ring was full)
    uint32_t ring_peak;          // ... the ring's highest fill, bytes
    uint32_t ring_cap;           // the ring's size, bytes
    uint16_t stall_ms;           // ... the longest a sector waited for a busy card
    uint16_t block_ms;           // since boot: the longest blocking card step (create, erase, close, list), ms
};

struct LogDataHead {
    uint16_t index;
    uint16_t len;                // file bytes after this header (<= LOG_CHUNK; fewer only in the last chunk)
    uint32_t chunk;              // its offset in the file / LOG_CHUNK
};
#pragma pack(pop)

constexpr uint32_t LOG_CHUNK = 224;            // file bytes per LOG_DATA frame (the frame stays under the 256-byte cap)
enum LogSub : uint8_t { LOG_START = 1, LOG_STOP = 2, LOG_LIST = 3, LOG_GET = 4, LOG_ACK = 5, LOG_DELETE = 6,
                        LOG_STATUS = 7, LOG_ABORT = 8 };
enum LogInfoKind : uint8_t { LI_STATUS = 1, LI_ACK = 2, LI_ENTRY = 3, LI_LIST_END = 4, LI_XFER_BEGIN = 5,
                             LI_XFER_END = 6, LI_STARTED = 7, LI_STOPPED = 8 };
enum LogResult : uint8_t { LOG_OK = 0, LOG_NO_CARD = 1, LOG_BUSY = 2, LOG_NOT_NOW = 3, LOG_NO_FILE = 4,
                           LOG_CARD_ERROR = 5, LOG_ABORTED = 6, LOG_BAD = 7 };
enum LogCardState : uint8_t { LC_NONE = 0, LC_READY = 1, LC_ERROR = 2 };
// IDLE: not recording (the last file closed); RECORDING; STOPPING: stopped, its file still to close (once quiet)
enum LogState : uint8_t { LS_IDLE = 0, LS_RECORDING = 1, LS_STOPPING = 2 };

static_assert(sizeof(CmdBody) == 76, "CmdBody layout changed: update omni_mcu/protocol.py");
static_assert(sizeof(StateBody) == 188,"StateBody layout changed: update omni_mcu/protocol.py");
static_assert(sizeof(ImuBody) == 48, "ImuBody layout changed: update omni_mcu/protocol.py");
static_assert(sizeof(InfoBody) == 68,"InfoBody layout changed: update omni_mcu/protocol.py");
static_assert(sizeof(TimeBody) == 20, "TimeBody layout changed: update omni_mcu/protocol.py");
static_assert(sizeof(DiagBody) == 76, "DiagBody layout changed: update omni_mcu/protocol.py");
static_assert(sizeof(LogCmdBody) == 8, "LogCmdBody layout changed: update omni_mcu/protocol.py");
static_assert(sizeof(LogInfoBody) == 48, "LogInfoBody layout changed: update omni_mcu/protocol.py");
static_assert(sizeof(LogDataHead) == 8, "LogDataHead layout changed: update omni_mcu/protocol.py");
static_assert(sizeof(LogDataHead) + LOG_CHUNK + 4 <= 240, "a LOG_DATA frame must fit the 256-byte frame buffers");

uint16_t crc16(const uint8_t* d, size_t n);
// payload (type, seq, body) -> a COBS frame ending in 0x00; returns its length (0 if out does not fit)
size_t frame_encode(uint8_t type, uint8_t seq, const void* body, size_t body_len, uint8_t* out, size_t out_cap);

// Streaming decoder: feed bytes, get whole payloads
class FrameDecoder {
public:
    // returns true when a frame completed: type, body (in body_out), its length
    bool push(uint8_t byte, uint8_t& type, uint8_t* body_out, size_t body_cap, size_t& body_len);
    uint32_t errors = 0;

private:
    uint8_t buf_[256];           // a payload of up to ~250 bytes (STATE: 2 + 188 + 2)
    size_t n_ = 0;
    bool overflow_ = false;
};

}  // namespace fw
