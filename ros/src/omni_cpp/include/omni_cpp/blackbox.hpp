// The MCU link's black box (Dec 2): every byte the MCU sends and every frame mcu_link writes to it, at full rate, with
// the host's receive / send time, into <dir>/<name>.mcu.bin beside the flight recorder's bag (omni_console/recorder.py).
// ROS-free; mcu_link_node.cpp feeds it. No decoding and no DDS on the link's path: push() copies a record into a
// preallocated ring under a short lock (never the disk) and returns; a low-priority writer thread drains the ring every
// flush_ms to the file. A full ring drops the record and counts it (the reader never waits); the file gets a DROP record
// with the running totals so a decoder sees where.
//
// Pre-roll: while enabled, the writer keeps the last pre_s seconds of records in memory (~40 kB/s, so 60 s ~2.4 MB), and
// a recording starts with them: the moment before ● Rec was pressed (ros2 bag takes 5-9 s to subscribe on the Pi) and,
// with fault dumps, the lead-up to a fault stop.
//
// File format, version 1, little-endian (decoder: ros/tools/mcu_log.py, which also documents it):
//   header   "OMNIMCU\0" | u16 version | u16 header_len (bytes, from the magic) | u16 host PROTOCOL_VERSION |
//            u16 MCU protocol (last INFO, 0 unknown) | i64 t_ros_ns | i64 t_realtime_ns | i64 t_steady_ns (the same
//            instant on the records' clock, CLOCK_REALTIME and the monotonic clock) | char build[12] (the MCU's build id
//            from its last INFO) | u32 json_len | 8 bytes 0 | json (the node, the port, why the file was opened)
//   record   i64 t_host_ns | u8 dir | u8[3] 0 | u32 len | len bytes
//            dir RX 0: a chunk the MCU sent (raw COBS stream, as read); TX 1: a frame mcu_link wrote (one CMD);
//            EDGE 2: a host-stamped SYNC edge (no bytes); DROP 3: u64 records, u64 bytes dropped so far (totals);
//            MARK 4: text (link up / lost, the recording's start after the pre-roll, a fault stop)
// A restarted mcu_link appends to the same file with a new header (a decoder finds the magic at a record boundary).
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace omni {

constexpr char BLACKBOX_MAGIC[8] = {'O', 'M', 'N', 'I', 'M', 'C', 'U', '\0'};
constexpr uint16_t BLACKBOX_VERSION = 1;
constexpr size_t BLACKBOX_RECORD_HEAD = 16;

enum BlackBoxDir : uint8_t { BB_RX = 0, BB_TX = 1, BB_EDGE = 2, BB_DROP = 3, BB_MARK = 4 };

struct BlackBoxConfig {
    size_t ring_bytes = 1 << 20;         // the ring between the link's threads and the writer
    double pre_s = 60.0;                 // s of records kept in memory and written first (0 = none)
    size_t pre_bytes = 16u << 20;        // ... and at most this many bytes of them
    int flush_ms = 100;                  // the writer's period
    double file_flush_s = 1.0;           // s between fflush()es (what a crash can lose)
    int nice = 10;                       // the writer thread's nice (Linux)
};

// what the file's header says besides the clocks
struct BlackBoxHeader {
    uint16_t protocol_host = 0, protocol_mcu = 0;
    std::string build;                   // the MCU's build id (<= 12 chars)
    std::string json = "{}";             // free text: node, port, why
    int64_t t_ros_ns = 0;                // the records' clock at start() (the caller's; 0 = CLOCK_REALTIME's)
    int64_t t_real_ns = 0, t_steady_ns = 0;      // start() stamps these
};

struct BlackBoxStatus {
    bool on = false;                     // a file is open
    bool enabled = false;                // records are taken (pre-roll or a file)
    std::string path, error;
    double t = 0.0;                      // s since the file opened
    uint64_t bytes = 0, records = 0;     // written to this file
    uint64_t dropped = 0, dropped_bytes = 0;     // ring overflows, since the box was made
    uint64_t pushed = 0;                 // records taken, since the box was made
    double pre_s_held = 0.0;             // s of pre-roll in memory now
    size_t ring_peak = 0;                // the ring's highest fill, bytes
};

class BlackBox {
public:
    explicit BlackBox(const BlackBoxConfig& c);
    ~BlackBox();
    BlackBox(const BlackBox&) = delete;
    BlackBox& operator=(const BlackBox&) = delete;

    // the link's threads: O(1), never waits for the disk; false = dropped (counted) or not enabled
    bool push(int64_t t_host_ns, uint8_t dir, const uint8_t* data, size_t n);
    bool mark(int64_t t_host_ns, const std::string& text) {
        return push(t_host_ns, BB_MARK, reinterpret_cast<const uint8_t*>(text.data()), text.size());
    }
    bool enabled() const { return enabled_.load(std::memory_order_relaxed); }

    // open path (appending if it exists), write the header, the pre-roll and a MARK, then everything until stop() or
    // max_s (0 = no limit). A file already open is closed first. Asynchronous: status() says when it's open or failed
    void start(const std::string& path, const BlackBoxHeader& h, double max_s = 0.0);
    void stop();
    BlackBoxStatus status();
    // block until the writer has drained the ring once more (tests, shutdown)
    void sync();

    // tests: called by the writer before each file write, outside every lock (a stalled disk)
    std::function<void()> before_write;

private:
    struct Block {
        int64_t t_last = 0;
        std::vector<uint8_t> data;       // whole records
    };
    void run();
    void drain(Block& b);
    void open_file();
    void close_file();
    void write(const uint8_t* d, size_t n);
    void put_drop(int64_t t);

    BlackBoxConfig cfg_;
    std::vector<uint8_t> ring_;
    size_t head_ = 0, tail_ = 0, used_ = 0, peak_ = 0;
    uint64_t pushed_ = 0, dropped_ = 0, dropped_bytes_ = 0;
    int64_t t_newest_ = 0;
    std::mutex ring_mtx_;                // the ring's indices and counters only: held for a memcpy

    std::mutex ctl_mtx_;                 // the writer's requests and status
    std::condition_variable ctl_cv_;
    bool want_start_ = false, want_stop_ = false, quit_ = false;
    uint64_t sync_req_ = 0, sync_done_ = 0;
    std::string next_path_;
    BlackBoxHeader next_header_;
    double next_max_s_ = 0.0;
    BlackBoxStatus st_;

    // the writer thread's own
    std::FILE* f_ = nullptr;
    std::string path_;
    double max_s_ = 0.0;
    std::chrono::steady_clock::time_point t_open_, t_fflush_;
    uint64_t f_bytes_ = 0, f_records_ = 0, drop_written_ = ~0ull;
    std::deque<Block> pre_;
    size_t pre_size_ = 0;

    std::atomic<bool> enabled_{false};
    std::thread th_;
};

}  // namespace omni
