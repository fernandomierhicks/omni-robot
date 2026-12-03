// mcu_link's side of the MCU's SD flight logger (Dec 2; firmware/lib/omni_fw/sd_log.h, protocol 12). ROS-free; the node
// feeds it the MCU's LOG_INFO / LOG_DATA and its mode, sends the LOG_CMDs poll() returns, and writes the files it hands
// back (off the link's threads).
//
// One ● Rec, two parts: the recording's start asks the MCU to start its SD log (retried until it answers; again if the
// MCU restarts mid-recording, which starts a new file: a second part), its stop asks it to stop. Then, nothing for the
// operator to do: once the MCU has closed the file and is DISARMED at rest, the file is pulled with the chunked GET
// (chunks held in memory, a cumulative ACK every ack_s, a GET again from what it holds after quiet_s of silence or an
// abort, each XFER_END's CRC32 checked over what that GET sent, the file's own END record checked too) and handed back
// as <dir>/<name>.sd.bin (a second part <name>.sd-2.bin, ...). Never while driving: the MCU stops a transfer the moment
// it arms, and this waits for DISARMED again. Jobs survive a restart of mcu_link through the node's pending markers
// (<dir>/<name>.sd.pending: "index part").
#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "protocol.h"

namespace omni {

struct SdFetchConfig {
    double ack_s = 0.01;          // a cumulative ACK this often while a GET runs
    double quiet_s = 0.4;         // no chunk this long while a GET runs: GET again from what's held
    double retry_s = 0.5;         // START / STOP asked again this often until answered
    double no_card_retry_s = 5.0; // ... after "no card"
    uint32_t max_bytes = 256u << 20;
    int max_attempts = 4;         // CRC failures before a job is given up
};

struct SdJob {
    std::string name, dir;
    uint16_t index = 0;
    int part = 1;
    bool closed = false;          // the MCU said the file is closed (LI_STOPPED) or isn't the one it writes
    int attempts = 0;
    std::string path() const;     // <dir>/<name>.sd.bin, <dir>/<name>.sd-<part>.bin
    std::string pending() const;  // <dir>/<name>.sd.pending (part 1), <dir>/<name>.sd-<part>.pending
};

// a finished job: the bytes to write at job.path() (ok), or why it was given up
struct SdDone {
    SdJob job;
    bool ok = false;
    std::vector<uint8_t> data;
    std::string note;             // "" or what to know ("no END record: a reset cut it", the failure)
};

struct SdFetchStatus {
    bool logger = false;          // the MCU has spoken: it has the logger (protocol 12)
    fw::LogInfoBody mcu{};        // its last STATUS
    bool recording_wanted = false;
    std::string rec_name, last_error;
    size_t jobs = 0;
    bool fetching = false;
    std::string fetch_name;
    uint32_t held = 0, total = 0;
    uint64_t done_ok = 0, done_failed = 0;
};

class SdFetch {
public:
    explicit SdFetch(const SdFetchConfig& c = {}) : cfg_(c) {}

    // the flight recorder: start (max_ms: the most the MCU should run, 0 none) and stop
    void record_start(const std::string& name, const std::string& dir, uint32_t max_ms, double now);
    void record_stop(double now);
    // a job to finish (a pending marker found at start)
    void add_job(const SdJob& j);

    // the MCU
    void on_info(const fw::LogInfoBody& b, double now);
    void on_data(const fw::LogDataHead& h, const uint8_t* d, double now);
    void on_mode(uint8_t mcu_mode, double now);     // STATE's mode (firmware.h McuMode)

    // the LOG_CMDs to send now
    std::vector<fw::LogCmdBody> poll(double now);
    // jobs made since the last call (the node writes their pending markers), and finished ones (it writes the files)
    std::vector<SdJob> take_new_jobs();
    std::vector<SdDone> take_done();

    bool transferring() const { return fetching_; }
    SdFetchStatus status() const;

private:
    bool disarmed() const { return mode_ == 1 || mode_ == 4; }      // DISARMED, ESTOP
    void begin_fetch(double now);
    void finish(bool ok, const std::string& note);
    void get(double now);
    uint32_t held() const;

    SdFetchConfig cfg_;
    // the recording
    bool rec_want_ = false, rec_on_ = false, stop_pending_ = false;
    std::string rec_name_, rec_dir_;
    uint32_t rec_max_ms_ = 0;
    uint16_t rec_index_ = 0;      // the MCU's file for the current part (0: none yet)
    int rec_part_ = 0;
    double t_start_ask_ = -1e9, t_stop_ask_ = -1e9, t_no_card_ = -1e9;
    std::vector<fw::LogCmdBody> out_;
    // the MCU
    bool logger_ = false;
    fw::LogInfoBody mcu_{};
    uint8_t mode_ = 0;
    std::string last_error_;
    // the jobs, oldest first
    std::deque<SdJob> jobs_;
    std::vector<SdJob> new_jobs_;
    std::vector<SdDone> done_;
    uint64_t done_ok_ = 0, done_failed_ = 0;
    // the GET in progress (jobs_.front())
    bool fetching_ = false, begun_ = false;
    uint32_t size_ = 0, total_ = 0, from_ = 0;
    std::vector<uint8_t> data_;
    std::vector<uint8_t> have_;   // per chunk: held
    uint32_t held_ = 0;           // chunks held from the start, in order
    double t_ack_ = 0, t_heard_ = 0;
};

}  // namespace omni
