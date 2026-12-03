// The SD flight logger's core (Dec 2): one binary record stream on the Teensy's own microsecond clock, written to the
// built-in microSD card through the board's LogCard (src/sd_card.cpp: SdFat over SDIO; sil/sil_api.cpp: a RAM card),
// and the chunked transfer that brings a finished file to the robot computer over the USB link (protocol.h MSG_LOG_*).
// No Arduino here: the SIL runs this exact code (firmware/sil/test_sd_log.py).
//
// The wheeled-leg robot's logger (its lib/SDLogger), redone board-free:
//   - writing a record is a memcpy into a RAM ring, never the card: a full ring drops the record and counts it;
//   - the card gets at most one 512-byte sector per tick, and only when it isn't busy (it skips, never waits);
//   - every blocking card step (create + preallocate, erase, the final sync / truncate / close, a listing, a delete)
//     runs only while the base is quiet (at rest for LOG_QUIET_US, never MANUAL), one step a tick, and the firmware
//     doesn't count that tick's gap as late (the wheeled-leg robot's "forgiven" stall);
//   - the next file is created and preallocated ahead (at boot, and once quiet after each recording), so a start is
//     instant whatever the robot is doing; its space is erased ahead in 1 MB steps, so after a reset the end of the
//     data is found (the first erased sector) and the file trimmed there at the next boot;
//   - files LOGnnnn.BIN; list, delete, and a GET that streams LOG_CHUNK-byte chunks with a sliding window (the host
//     ACKs; no ACK for LOG_RESEND_US: go back), CRC32 over what it sent, resumable from any chunk. Only while DISARMED
//     at rest: a transfer stops (XFER_END ABORTED) the moment the robot arms.
//
// File format, version 1 (decoder: ros/tools/sd_log.py, which also documents it). Little-endian, packed records:
//   record  u8 type | u8 len (payload bytes) | u32 t_us (the MCU clock's low 32 bits: the event's own time) | payload
//   The first record is LR_START (the file's header: magic, format, the protocol, the build, the 64-bit time, the
//   reset cause, the wheels' CAN ids and signs, the AK40-10's constants); LR_SYNC every second (the 64-bit time, the
//   session, records and drops so far); LR_END last (counts and the CRC32 of every byte before it). Times unwrap
//   against the SYNC records. A file cut by a reset has no END; its records are good up to where it stops.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "protocol.h"

namespace fw {

constexpr char LOG_MAGIC[8] = {'O', 'M', 'N', 'I', 'S', 'D', '\0', '\0'};
constexpr uint16_t LOG_FORMAT = 1;
constexpr uint32_t LOG_SECTOR = 512;
constexpr uint32_t LOG_PREALLOC_BYTES = 128u << 20;   // per file: ~16 min at ~135 kB/s (a recording stops at 5)
constexpr uint32_t LOG_ERASE_STEP = 1u << 20;         // erased ahead this much per blocking step
constexpr uint32_t LOG_WINDOW = 48;                   // chunks in flight before the host's ACK
constexpr uint64_t LOG_RESEND_US = 250000;            // no ACK progress this long: send again from the last ACK
constexpr uint64_t LOG_QUIET_US = 500000;             // at rest this long before a blocking card step
constexpr uint64_t LOG_RETRY_US = 5000000;            // a failed create waits this long before the next try
constexpr uint64_t LOG_STATUS_US = 1000000;           // LI_STATUS this often
constexpr uint64_t LOG_SYNC_US = 1000000;             // LR_SYNC this often while recording
constexpr int LOG_LIST_MAX = 32;                      // LIST: the newest this many files
constexpr size_t LOG_TX_RESERVE = 1024;               // tx room kept free for STATE / IMU when streaming chunks

enum LogRec : uint8_t {
    LR_START = 0x01,       // LogStart: the file's header
    LR_END = 0x02,         // LogEnd: the last record
    LR_SYNC = 0x03,        // LogSync: every LOG_SYNC_US
    LR_EVENT = 0x04,       // LogEvent: link up / lost, fault stop / clear, mode changes
    LR_TICK = 0x10,        // LogTick: every 1 ms tick, the firmware's decisions
    LR_CAN_RX = 0x11,      // LogCanRx: every CAN1 frame as received (the AK40-10s' 500 Hz status: angle, speed, current)
    LR_CMD = 0x12,         // CmdBody: every CMD the firmware accepted, as received (t: when its bytes were read)
    LR_RC = 0x13,          // LogRc: the RC receiver, 100 Hz and on a link change
    LR_ODOM = 0x14,        // LogOdom: the odometry and pack, with each STATE (200 Hz)
    LR_ACCEL = 0x20,       // LogVec3: a BNO085 accelerometer report (m/s^2, with gravity), at its own sample time
    LR_GYRO = 0x21,        // LogVec3: a calibrated gyro report (rad/s)
    LR_RV = 0x22,          // LogQuat: a game rotation vector report (w x y z)
    LR_FORK_ACCEL = 0x28,  // LogFork: reserved, an accelerometer on a wheel fork (not fitted yet)
};

enum LogEventKind : uint8_t {
    EV_LINK_UP = 1,        // the robot computer's CMDs came back (c: CMDs so far)
    EV_LINK_LOST = 2,      // no CMD for CMD_TIMEOUT
    EV_FAULT_STOP = 3,     // the fault stop latched: b = its fault bits, c = each motor's code (4 bytes, wheel order)
    EV_FAULT_CLEAR = 4,
    EV_MODE = 5,           // a = the new McuMode, b = the old one
};

#pragma pack(push, 1)
struct LogHead {
    uint8_t type, len;
    uint32_t t_us;
};
struct LogStart {
    char magic[8];
    uint16_t format;           // LOG_FORMAT
    uint16_t protocol;         // PROTOCOL_VERSION
    char build[12];            // FW_BUILD
    uint64_t t_us;             // the MCU clock, 64 bits
    uint32_t reset_cause;      // DiagBody.reset_cause at boot
    uint32_t session;          // repeated in every LR_SYNC (a reader stops at another session's)
    uint16_t index;            // LOGnnnn
    uint8_t n_wheels;
    uint8_t damiao;            // 1: DM-2325 (the catch build), 0: AK40-10 (servo mode)
    uint8_t wheel_id[4];       // each wheel's CAN id (fw_params DM_IDS, the firmware's wheel order FL RL RR FR)
    int8_t wheel_dir[4];       // ... its sign (DM_DIR)
    float ak_gear, ak_pole_pairs, ak_kt, wheel_radius;
    uint32_t erased_bytes;     // the file's space erased ahead before this recording (the reset recovery's bound)
    uint32_t ring_bytes;       // the RAM ring's size
};
struct LogEnd {
    uint32_t records, dropped, dropped_bytes;
    uint32_t bytes;            // the file's bytes before this record
    uint32_t crc32;            // CRC32 (zlib's) of those bytes
    uint32_t ring_peak;        // the ring's highest fill, bytes
    uint32_t stall_max_us;     // the longest a sector waited for a busy card
};
struct LogSync {
    uint64_t t_us;
    uint32_t session, records, dropped;
};
struct LogEvent {
    uint8_t kind, a;
    uint16_t b;
    uint32_t c;
};
struct LogTick {
    float wheel_cmd[4];        // rad/s sent to each motor this tick (0 while disabled)
    float v_cmd[2], w_cmd;     // the base controller's command, odom frame (m/s, rad/s)
    float a_cap;               // the CMD's acceleration cap in force, m/s^2 (0 none)
    float speed_cap;           // the controller's top speed in force, m/s (the profile's, the CMD's or MANUAL's)
    uint16_t faults;           // Fault bits
    uint16_t flags;            // LogTickFlag
    uint8_t mode, drive_mode, profile, phase;
    uint16_t cmd_age_ms;       // since the last CMD (65535 none yet)
    uint16_t gap_us;           // since the last tick
    uint16_t loop_us;          // the board's last loop: its inputs, the tick, its outputs, USB (0 = not measured)
    uint16_t _r;
};
enum LogTickFlag : uint16_t {
    TF_LINK_OK = 1 << 0, TF_HAVE_CMD = 1 << 1, TF_RC_OK = 1 << 2, TF_RC_RAW = 1 << 3, TF_WHEEL_TEST = 1 << 4,
    TF_RAMP_OUT = 1 << 5, TF_FAULT_STOP = 1 << 6, TF_ENABLED = 1 << 7, TF_BUMPER = 1 << 8, TF_ESTOP = 1 << 9,
    TF_QUIET = 1 << 10, TF_BLOCKED = 1 << 11,   // the tick before did a blocking card step (its gap is forgiven)
};
struct LogCanRx {
    uint32_t id;               // bit 31: extended
    uint8_t len;
    uint8_t data[8];
};
struct LogRc {
    uint8_t ok, direct;        // the link; MANUAL (1 ramped, 2 RAW)
    int16_t rc[8];             // channels x 1000
};
struct LogOdom {
    float x, y, yaw, vx, vy, wz, slip, roll, pitch, v_bus;
};
struct LogVec3 {
    float v[3];
};
struct LogQuat {
    float q[4];
};
struct LogFork {
    uint8_t wheel, _r[3];
    float a[3];
};
#pragma pack(pop)

static_assert(sizeof(LogHead) == 6, "LogHead");
static_assert(sizeof(LogStart) == 76, "LogStart: update ros/tools/sd_log.py");
static_assert(sizeof(LogEnd) == 28, "LogEnd: update ros/tools/sd_log.py");
static_assert(sizeof(LogSync) == 20, "LogSync: update ros/tools/sd_log.py");
static_assert(sizeof(LogEvent) == 8, "LogEvent: update ros/tools/sd_log.py");
static_assert(sizeof(LogTick) == 52, "LogTick: update ros/tools/sd_log.py");
static_assert(sizeof(LogCanRx) == 13, "LogCanRx: update ros/tools/sd_log.py");
static_assert(sizeof(LogRc) == 18, "LogRc: update ros/tools/sd_log.py");
static_assert(sizeof(LogOdom) == 40, "LogOdom: update ros/tools/sd_log.py");

uint32_t crc32_update(uint32_t crc, const uint8_t* d, size_t n);   // zlib's crc32: crc32_update(0, d, n)

// The RAM ring between the records and the card. cap a multiple of LOG_SECTOR; the oldest sector is always contiguous
// (the read side moves a whole sector at a time), so the card writes straight from the ring. push() is all or nothing.
class LogRing {
public:
    void init(uint8_t* buf, size_t cap);
    void clear();
    bool push(const void* a, size_t na, const void* b, size_t nb);
    const uint8_t* sector() const { return used_ >= LOG_SECTOR ? buf_ + tail_ : nullptr; }
    void pop_sector();
    const uint8_t* rest(size_t& n) const { n = used_; return buf_ + tail_; }   // < one sector, contiguous
    void drop_rest() { tail_ = head_; used_ = 0; }
    size_t used() const { return used_; }
    size_t cap() const { return cap_; }
    size_t peak = 0;
    uint32_t crc = 0;           // CRC32 of every byte pushed since clear()
    uint64_t pushed = 0;        // bytes pushed since clear()

private:
    uint8_t* buf_ = nullptr;
    size_t cap_ = 0, head_ = 0, tail_ = 0, used_ = 0;
};

struct LogFileInfo {
    uint16_t index;
    uint32_t size;
};

// The board's card. Steps marked BLOCKING may take tens of ms; the core calls them only while the base is quiet.
class LogCard {
public:
    virtual ~LogCard() {}
    virtual bool present() = 0;                                     // a card answered at the board's begin
    virtual bool create(uint16_t index, uint32_t prealloc) = 0;     // BLOCKING: LOGnnnn.BIN, preallocated, open
    virtual bool erase(uint32_t offset, uint32_t n) = 0;            // BLOCKING: the open file's bytes to the erased
                                                                    //   state (all 0x00 or all 0xFF); false: can't
    virtual bool busy() = 0;                                        // the open file's last write is still going
    virtual bool write(const uint8_t* d, size_t n) = 0;             // appended at the open file's position
    virtual bool close_write(uint32_t size) = 0;                    // BLOCKING: sync, truncate to size, close
    virtual int list(LogFileInfo* out, int cap) = 0;                // BLOCKING: the LOG files with the highest indices
    virtual int64_t size(uint16_t index) = 0;                       // -1: no such file
    virtual int read(uint16_t index, uint32_t offset, uint8_t* d, size_t n) = 0;   // bytes read, -1 error
    virtual bool truncate(uint16_t index, uint32_t size) = 0;       // BLOCKING
    virtual bool remove(uint16_t index) = 0;                        // BLOCKING
};

// what the firmware tells the logger each tick
struct LogCtx {
    uint64_t t_us;
    bool quiet;                // the base at rest for LOG_QUIET_US and not MANUAL: blocking card steps allowed
    bool disarmed;             // ... and DISARMED or ESTOP: transfers, listings, deletes allowed
};

// frames to the robot computer: room in the link's buffer, and a send
struct LogTx {
    virtual ~LogTx() {}
    virtual size_t room() = 0;
    virtual void send(uint8_t type, const void* body, size_t n) = 0;
};

class SdLog {
public:
    // card null: no card on this board (STATUS says LC_NONE). ring: cap bytes (a multiple of LOG_SECTOR)
    void attach(LogCard* card, uint8_t* ring, size_t cap);
    // the board's boot, before its watchdog: trim a file a reset cut, then create the next one (BLOCKING)
    void boot(uint64_t t_us);
    LogStart info{};           // the firmware fills its constant part (build, wheels, motor constants, reset cause)

    // the firmware's records: no-ops unless recording; never blocks (false: dropped and counted, or not recording)
    bool rec(uint8_t type, uint32_t t_us, const void* p, size_t n);
    bool recording() const { return state_ == LS_RECORDING; }

    // a host command (MSG_LOG_CMD): queued here, acted on in service()
    void command(const LogCmdBody& c);
    // once a tick, after the tick's records. Returns true when it did a blocking card step this tick
    bool service(const LogCtx& c, LogTx& tx);
    // the firmware: the gap that followed a blocking step (what the step cost the loop; STATUS block_ms)
    void note_block(uint64_t gap_us);

    // views (STATUS, tests)
    uint8_t card_state() const { return card_ ? (card_bad_ ? LC_ERROR : LC_READY) : LC_NONE; }
    uint8_t state() const { return state_; }
    uint16_t index() const { return rec_index_; }
    uint32_t records() const { return records_; }
    uint32_t dropped() const { return dropped_; }
    bool prepared() const { return prepared_; }
    bool transferring() const { return xfer_on_; }
    uint32_t stall_max_us() const { return (uint32_t)stall_max_us_; }

private:
    void start(const LogCtx& c, LogTx& tx, uint32_t max_ms);
    void stop(uint64_t t_us);
    bool prepare(uint64_t t_us);
    void recover();
    bool push_end(uint64_t t_us);
    void info_frame(LogTx& tx, uint8_t kind, uint8_t result, uint16_t index, uint32_t size = 0, uint32_t chunks = 0,
                    uint32_t crc = 0, uint8_t cmd = 0);
    void do_command(const LogCmdBody& c, const LogCtx& ctx, LogTx& tx, bool& blocked);
    void xfer_service(const LogCtx& c, LogTx& tx);
    void xfer_end(LogTx& tx, uint8_t result);

    LogCard* card_ = nullptr;
    bool card_bad_ = false;
    LogRing ring_;
    bool booted_ = false;

    // recording
    uint8_t state_ = LS_IDLE;
    bool prepared_ = false;
    uint16_t prep_index_ = 0, rec_index_ = 0, next_index_ = 1;
    uint32_t erased_ = 0;      // the prepared file's bytes erased so far
    bool erase_ok_ = true;
    uint64_t t_erase_ = 0;
    uint32_t last_size_ = 0;   // the last closed file's bytes
    uint64_t t_retry_ = 0;
    uint32_t session_ = 0;
    uint32_t records_ = 0, dropped_ = 0, dropped_bytes_ = 0;
    uint64_t written_ = 0;     // bytes the card has taken for this file
    uint64_t t_deadline_ = 0;  // 0: none
    uint64_t t_sync_ = 0;
    uint64_t t_stall_ = 0;     // since when a sector waits for a busy card (0: none)
    uint64_t stall_max_us_ = 0;
    uint64_t t_last_ = 0;
    bool end_pushed_ = false;
    uint32_t block_max_ms_ = 0;   // the longest blocking step since boot, ms (the board's loop gap shows it)
    uint32_t block_n_ = 0;

    // host commands
    LogCmdBody q_[16];
    uint8_t q_head_ = 0, q_n_ = 0;
    uint64_t t_status_ = 0;

    // the transfer
    bool xfer_on_ = false;
    uint16_t x_index_ = 0;
    uint32_t x_size_ = 0, x_total_ = 0, x_next_ = 0, x_acked_ = 0, x_crc_next_ = 0, x_crc_ = 0;
    uint64_t t_progress_ = 0;
};

}  // namespace fw
