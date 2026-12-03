#include "omni_cpp/sd_fetch.hpp"

#include <cstring>

namespace omni {

namespace {

uint32_t crc32(const uint8_t* d, size_t n, uint32_t crc = 0) {   // zlib's crc32 (sd_log.cpp crc32_update)
    static uint32_t table[256];
    static bool ready = false;
    if (!ready) {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k) c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            table[i] = c;
        }
        ready = true;
    }
    crc = ~crc;
    for (size_t i = 0; i < n; ++i) crc = table[(crc ^ d[i]) & 0xFF] ^ (crc >> 8);
    return ~crc;
}

fw::LogCmdBody cmd(uint8_t sub, uint16_t index = 0, uint32_t arg = 0) {
    fw::LogCmdBody c{};
    c.sub = sub, c.index = index, c.arg = arg;
    return c;
}

constexpr uint8_t LR_END = 0x02;            // sd_log.h
constexpr size_t END_RECORD = 6 + 28;       // its head and body

}  // namespace

std::string SdJob::path() const {
    return dir + "/" + name + (part <= 1 ? std::string(".sd.bin") : ".sd-" + std::to_string(part) + ".bin");
}

std::string SdJob::pending() const {
    return dir + "/" + name + (part <= 1 ? std::string(".sd.pending") : ".sd-" + std::to_string(part) + ".pending");
}

// -- the recording ----------------------------------------------------------------------------------------------------------
void SdFetch::record_start(const std::string& name, const std::string& dir, uint32_t max_ms, double now) {
    if (rec_want_ && name == rec_name_) return;   // (a latched repeat)
    if (rec_want_) record_stop(now);
    rec_want_ = true, rec_on_ = false, stop_pending_ = false;
    rec_name_ = name, rec_dir_ = dir, rec_max_ms_ = max_ms;
    rec_index_ = 0, rec_part_ = 0;
    t_start_ask_ = -1e9;
}

void SdFetch::record_stop(double) {
    if (!rec_want_) return;
    rec_want_ = false;
    stop_pending_ = true;
    t_stop_ask_ = -1e9;
}

void SdFetch::add_job(const SdJob& j) {
    for (const SdJob& k : jobs_)
        if (k.index == j.index) return;
    jobs_.push_back(j);
}

// -- the MCU ----------------------------------------------------------------------------------------------------------------
void SdFetch::on_info(const fw::LogInfoBody& b, double now) {
    logger_ = true;
    auto front = [&](uint16_t index) { return fetching_ && !jobs_.empty() && jobs_.front().index == index; };
    switch (b.info) {
        case fw::LI_STATUS:
            mcu_ = b;
            if (rec_on_ && b.state != fw::LS_RECORDING) rec_on_ = false;     // it stopped by itself (a restart, the
                                                                             // card): asked again, a new part
            if (stop_pending_ && b.state != fw::LS_RECORDING) stop_pending_ = false;
            for (SdJob& j : jobs_)
                if (b.state == fw::LS_IDLE || b.index != j.index) j.closed = true;
            break;
        case fw::LI_ACK:
            if (b.cmd == fw::LOG_START) {
                if (b.result == fw::LOG_OK) {
                    last_error_.clear();
                    if (!rec_want_) {                     // stopped meanwhile
                        stop_pending_ = true;
                        t_stop_ask_ = -1e9;
                    }
                    rec_on_ = true;
                    if (b.index && b.index != rec_index_) {
                        rec_index_ = b.index;
                        SdJob j;
                        j.name = rec_name_, j.dir = rec_dir_, j.index = b.index, j.part = ++rec_part_;
                        add_job(j);
                        new_jobs_.push_back(j);
                    }
                } else if (b.result == fw::LOG_NO_CARD) {
                    last_error_ = "no SD card in the MCU";
                    t_no_card_ = now;
                } else if (b.result == fw::LOG_CARD_ERROR) {
                    last_error_ = "the MCU's SD card failed";
                    t_no_card_ = now;
                }
            } else if (b.cmd == fw::LOG_STOP) {
                stop_pending_ = false;
            } else if (b.cmd == fw::LOG_GET && front(b.index) && b.result != fw::LOG_OK) {
                if (b.result == fw::LOG_NO_FILE || b.result == fw::LOG_NO_CARD) finish(false, "no such file on the card");
                // BUSY (still being written) / NOT_NOW (not disarmed at rest): asked again after quiet_s
            }
            break;
        case fw::LI_STOPPED:
            for (SdJob& j : jobs_)
                if (j.index == b.index) j.closed = true;
            if (b.index == rec_index_) rec_on_ = false;
            if (b.result != fw::LOG_OK) last_error_ = "the MCU's SD card failed while recording";
            break;
        case fw::LI_XFER_BEGIN:
            if (!front(b.index)) break;
            if (b.size > cfg_.max_bytes) {
                finish(false, "the file is larger than sd max_bytes");
                break;
            }
            if (!begun_ || b.size != size_) {             // a first answer (or the file changed): start over
                size_ = b.size, total_ = b.chunks;
                data_.assign(size_, 0);
                have_.assign(total_, 0);
                held_ = 0;
            }
            begun_ = true;
            t_heard_ = now;
            break;
        case fw::LI_XFER_END: {
            if (!front(b.index)) break;
            t_heard_ = now;
            if (b.result != fw::LOG_OK) {                 // ABORTED (the robot armed), a card error: asked again
                if (b.result == fw::LOG_CARD_ERROR) ++jobs_.front().attempts;
                break;
            }
            if (!begun_ || held_ < total_) break;         // chunks lost after their ACK can't be: GET again later
            uint32_t off = from_ * fw::LOG_CHUNK;
            uint32_t crc = off < size_ ? crc32(data_.data() + off, size_ - off) : 0;
            if (crc != b.crc32) {                         // what that GET sent doesn't match: all of it again
                if (++jobs_.front().attempts >= cfg_.max_attempts) {
                    finish(false, "CRC mismatch on every attempt");
                } else {
                    std::fill(have_.begin(), have_.end(), 0);
                    held_ = 0;
                    get(now);
                }
                break;
            }
            // the file's own END record: the CRC32 of everything before it (sd_log.h LogEnd)
            std::string note;
            if (size_ >= END_RECORD && data_[size_ - END_RECORD] == LR_END && data_[size_ - END_RECORD + 1] == 28) {
                uint32_t bytes, fcrc;
                std::memcpy(&bytes, &data_[size_ - END_RECORD + 6 + 12], 4);
                std::memcpy(&fcrc, &data_[size_ - END_RECORD + 6 + 16], 4);
                if (bytes != size_ - END_RECORD || crc32(data_.data(), size_ - END_RECORD) != fcrc)
                    note = "the file's own CRC doesn't match its bytes (the card's copy is damaged)";
            } else {
                note = "no END record: a reset or power loss cut the recording (read up to where it stops)";
            }
            finish(true, note);
            break;
        }
        default: break;
    }
}

void SdFetch::on_data(const fw::LogDataHead& h, const uint8_t* d, double now) {
    if (!fetching_ || !begun_ || jobs_.empty() || h.index != jobs_.front().index || h.chunk >= total_) return;
    uint64_t off = (uint64_t)h.chunk * fw::LOG_CHUNK;
    if (off + h.len > size_ || (h.len != fw::LOG_CHUNK && off + h.len != size_)) return;
    t_heard_ = now;
    if (have_[h.chunk]) return;
    std::memcpy(&data_[off], d, h.len);
    have_[h.chunk] = 1;
    while (held_ < total_ && have_[held_]) ++held_;
}

void SdFetch::on_mode(uint8_t mcu_mode, double) { mode_ = mcu_mode; }

// -- what to send -----------------------------------------------------------------------------------------------------------
void SdFetch::get(double now) {
    from_ = held_;
    out_.push_back(cmd(fw::LOG_GET, jobs_.front().index, from_));
    t_heard_ = now;
    t_ack_ = now;
}

void SdFetch::begin_fetch(double now) {
    fetching_ = true, begun_ = false;
    size_ = total_ = held_ = 0;
    data_.clear();
    have_.clear();
    get(now);
}

void SdFetch::finish(bool ok, const std::string& note) {
    SdDone d;
    d.job = jobs_.front();
    d.ok = ok;
    d.note = note;
    if (ok) d.data.swap(data_);
    done_.push_back(std::move(d));
    jobs_.pop_front();
    fetching_ = begun_ = false;
    data_.clear();
    have_.clear();
    ok ? ++done_ok_ : ++done_failed_;
}

std::vector<fw::LogCmdBody> SdFetch::poll(double now) {
    out_.clear();
    if (!logger_) return out_;                        // its first STATUS (1 Hz) says it has the logger
    bool card_ok = mcu_.card == fw::LC_READY;
    if (rec_want_ && !rec_on_ && now - t_start_ask_ >= cfg_.retry_s &&
        (card_ok || now - t_no_card_ >= cfg_.no_card_retry_s)) {
        out_.push_back(cmd(fw::LOG_START, 0, rec_max_ms_));
        t_start_ask_ = now;
    }
    if (stop_pending_ && now - t_stop_ask_ >= cfg_.retry_s) {
        out_.push_back(cmd(fw::LOG_STOP));
        t_stop_ask_ = now;
    }
    // a finished recording's file: once the MCU has closed it and is disarmed at rest, never while recording
    if (!fetching_ && !jobs_.empty() && jobs_.front().closed && disarmed() && card_ok && !rec_want_ && !stop_pending_)
        begin_fetch(now);
    if (fetching_ && disarmed()) {
        if (now - t_heard_ > cfg_.quiet_s) {
            get(now);                                 // silence (a lost chunk's window, a link drop, an abort)
        } else if (begun_ && now - t_ack_ >= cfg_.ack_s) {
            out_.push_back(cmd(fw::LOG_ACK, jobs_.front().index, held_));
            t_ack_ = now;
        }
    }
    return out_;
}

std::vector<SdJob> SdFetch::take_new_jobs() {
    std::vector<SdJob> v;
    v.swap(new_jobs_);
    return v;
}

std::vector<SdDone> SdFetch::take_done() {
    std::vector<SdDone> v;
    v.swap(done_);
    return v;
}

uint32_t SdFetch::held() const { return held_; }

SdFetchStatus SdFetch::status() const {
    SdFetchStatus s;
    s.logger = logger_;
    s.mcu = mcu_;
    s.recording_wanted = rec_want_;
    s.rec_name = rec_name_;
    s.last_error = last_error_;
    s.jobs = jobs_.size();
    s.fetching = fetching_;
    if (fetching_ && !jobs_.empty()) s.fetch_name = jobs_.front().name;
    s.held = held_, s.total = total_;
    s.done_ok = done_ok_, s.done_failed = done_failed_;
    return s;
}

}  // namespace omni
