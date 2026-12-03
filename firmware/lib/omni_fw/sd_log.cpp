#include "sd_log.h"

#include <string.h>

#ifndef FW_BUILD
#define FW_BUILD "dev"
#endif

namespace fw {

// -- CRC32 (IEEE 802.3, reflected, poly 0xEDB88320: zlib's crc32) --------------------------------------------------------
static uint32_t g_crc_table[256];
static bool g_crc_ready = false;

uint32_t crc32_update(uint32_t crc, const uint8_t* d, size_t n) {
    if (!g_crc_ready) {
        for (uint32_t i = 0; i < 256; ++i) {
            uint32_t c = i;
            for (int k = 0; k < 8; ++k) c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            g_crc_table[i] = c;
        }
        g_crc_ready = true;
    }
    crc = ~crc;
    for (size_t i = 0; i < n; ++i) crc = g_crc_table[(crc ^ d[i]) & 0xFF] ^ (crc >> 8);
    return ~crc;
}

// -- the ring -------------------------------------------------------------------------------------------------------------
void LogRing::init(uint8_t* buf, size_t cap) {
    buf_ = buf;
    cap_ = cap - cap % LOG_SECTOR;
    clear();
}

void LogRing::clear() {
    head_ = tail_ = used_ = 0;
    peak = 0;
    crc = 0;
    pushed = 0;
}

bool LogRing::push(const void* a, size_t na, const void* b, size_t nb) {
    if (!buf_ || cap_ - used_ < na + nb) return false;
    const void* parts[2] = {a, b};
    const size_t sizes[2] = {na, nb};
    for (int k = 0; k < 2; ++k) {
        const uint8_t* p = static_cast<const uint8_t*>(parts[k]);
        size_t n = sizes[k];
        if (!n) continue;
        crc = crc32_update(crc, p, n);
        size_t first = n < cap_ - head_ ? n : cap_ - head_;
        memcpy(buf_ + head_, p, first);
        if (n > first) memcpy(buf_, p + first, n - first);
        head_ = (head_ + n) % cap_;
    }
    used_ += na + nb;
    pushed += na + nb;
    if (used_ > peak) peak = used_;
    return true;
}

void LogRing::pop_sector() {
    if (used_ < LOG_SECTOR) return;
    tail_ = (tail_ + LOG_SECTOR) % cap_;
    used_ -= LOG_SECTOR;
}

// -- setup ----------------------------------------------------------------------------------------------------------------
void SdLog::attach(LogCard* card, uint8_t* ring, size_t cap) {
    card_ = (card && card->present()) ? card : nullptr;
    ring_.init(ring, cap);
    memcpy(info.magic, LOG_MAGIC, sizeof LOG_MAGIC);
    info.format = LOG_FORMAT;
    info.protocol = PROTOCOL_VERSION;
    const char* id = FW_BUILD;
    memset(info.build, 0, sizeof info.build);
    for (size_t i = 0; i < sizeof info.build && id[i]; ++i) info.build[i] = id[i];
}

void SdLog::boot(uint64_t t_us) {
    if (!card_ || booted_) return;
    recover();
    prepare(t_us);
    booted_ = true;
}

// A file whose size is still the preallocation was cut by a reset (a closed file is truncated to its data). Its data ends
// at the first erased sector within what was erased before the recording started; trim it there. The highest file with
// no START record is a prepared file never used: removed, its index taken again.
void SdLog::recover() {
    LogFileInfo f[LOG_LIST_MAX];
    int n = card_->list(f, LOG_LIST_MAX);
    if (n < 0) {
        card_bad_ = true;
        return;
    }
    uint16_t hi = 0;
    uint32_t hs = 0;
    for (int i = 0; i < n; ++i)
        if (f[i].index > hi) hi = f[i].index, hs = f[i].size;
    next_index_ = (uint16_t)(hi + 1);
    if (!hi) return;
    uint8_t buf[sizeof(LogHead) + sizeof(LogStart)];
    LogHead h{};
    LogStart s{};
    int r = card_->read(hi, 0, buf, sizeof buf);
    if (r == (int)sizeof buf) {
        memcpy(&h, buf, sizeof h);
        memcpy(&s, buf + sizeof h, sizeof s);
    }
    bool valid = r == (int)sizeof buf && h.type == LR_START && h.len == sizeof(LogStart) &&
                 memcmp(s.magic, LOG_MAGIC, sizeof LOG_MAGIC) == 0;
    if (!valid) {
        if (hs == LOG_PREALLOC_BYTES || hs == 0) {        // ours, never written: take its index again
            card_->remove(hi);
            next_index_ = hi;
        }
        return;
    }
    if (hs != LOG_PREALLOC_BYTES) return;                 // closed properly
    uint32_t top = s.erased_bytes / LOG_SECTOR;            // sectors [0, top) were erased before it started
    auto erased = [&](uint32_t sec) {
        uint8_t b[LOG_SECTOR];
        if (card_->read(hi, sec * LOG_SECTOR, b, LOG_SECTOR) != (int)LOG_SECTOR) return false;
        if (b[0] != 0x00 && b[0] != 0xFF) return false;
        for (uint32_t k = 1; k < LOG_SECTOR; ++k)
            if (b[k] != b[0]) return false;
        return true;
    };
    if (top < 2 || !erased(top - 1)) return;               // data past the erased part (or none erased): keep it all
    uint32_t lo = 1, up = top - 1;                         // written [0, k), erased [k, top): find k
    while (lo < up) {
        uint32_t mid = lo + (up - lo) / 2;
        if (erased(mid)) up = mid;
        else lo = mid + 1;
    }
    card_->truncate(hi, lo * LOG_SECTOR);
}

bool SdLog::prepare(uint64_t t_us) {
    if (prepared_ || !card_) return prepared_;
    if (t_retry_ && t_us < t_retry_) return false;
    if (!card_->create(next_index_, LOG_PREALLOC_BYTES)) {
        card_bad_ = true;
        t_retry_ = t_us + LOG_RETRY_US;
        return false;
    }
    card_bad_ = false;
    t_retry_ = 0;
    prep_index_ = next_index_++;
    prepared_ = true;
    erased_ = 0;
    erase_ok_ = true;
    return true;
}

// -- recording --------------------------------------------------------------------------------------------------------------
bool SdLog::rec(uint8_t type, uint32_t t_us, const void* p, size_t n) {
    if (state_ != LS_RECORDING || n > 255) return false;
    // room is always kept for the END record, so a file that filled its ring still ends properly
    if (ring_.cap() - ring_.used() < 2 * sizeof(LogHead) + n + sizeof(LogEnd)) {
        ++dropped_;
        dropped_bytes_ += (uint32_t)(sizeof(LogHead) + n);
        return false;
    }
    LogHead h{type, (uint8_t)n, t_us};
    ring_.push(&h, sizeof h, p, n);
    ++records_;
    return true;
}

void SdLog::start(const LogCtx& c, LogTx& tx, uint32_t max_ms) {
    ring_.clear();
    records_ = dropped_ = dropped_bytes_ = 0;
    written_ = 0;
    stall_max_us_ = 0;
    t_stall_ = 0;
    rec_index_ = prep_index_;
    prepared_ = false;
    uint64_t t = c.t_us;
    session_ = (uint32_t)((t ^ (t >> 32)) * 2654435761u) ^ ((uint32_t)rec_index_ << 16) ^ 0x5A17u;
    if (!session_) session_ = 1;
    state_ = LS_RECORDING;
    LogStart s = info;
    s.t_us = t;
    s.session = session_;
    s.index = rec_index_;
    s.erased_bytes = erased_;
    s.ring_bytes = (uint32_t)ring_.cap();
    rec(LR_START, (uint32_t)t, &s, sizeof s);
    LogSync y{t, session_, records_, dropped_};
    rec(LR_SYNC, (uint32_t)t, &y, sizeof y);
    t_sync_ = t + LOG_SYNC_US;
    t_deadline_ = max_ms ? t + (uint64_t)max_ms * 1000 : 0;
    info_frame(tx, LI_STARTED, LOG_OK, rec_index_);
}

void SdLog::stop(uint64_t t_us) {
    if (state_ != LS_RECORDING) return;
    // the counts, and the CRC32 of every byte before this record (the ring's running CRC: the file's bytes so far)
    LogEnd e{records_, dropped_, dropped_bytes_, (uint32_t)ring_.pushed, ring_.crc, (uint32_t)ring_.peak,
             (uint32_t)stall_max_us_};
    LogHead h{LR_END, (uint8_t)sizeof e, (uint32_t)t_us};
    ring_.push(&h, sizeof h, &e, sizeof e);               // always fits (rec() keeps its room)
    state_ = LS_STOPPING;
}

// -- the host's commands ----------------------------------------------------------------------------------------------------
void SdLog::command(const LogCmdBody& c) {
    if (q_n_ == sizeof q_ / sizeof q_[0]) {               // full: the oldest goes (the host repeats what matters)
        q_head_ = (uint8_t)((q_head_ + 1) % (sizeof q_ / sizeof q_[0]));
        --q_n_;
    }
    q_[(q_head_ + q_n_) % (sizeof q_ / sizeof q_[0])] = c;
    ++q_n_;
}

void SdLog::info_frame(LogTx& tx, uint8_t kind, uint8_t result, uint16_t index, uint32_t size, uint32_t chunks,
                       uint32_t crc, uint8_t cmd) {
    LogInfoBody b{};
    b.t_mcu_us = t_last_;
    b.info = kind;
    b.result = result;
    b.index = index;
    b.size = size;
    b.chunks = chunks;
    b.crc32 = crc;
    b.card = card_state();
    b.state = state_;
    b.prepared = prepared_ ? 1 : 0;
    b.cmd = cmd;
    b.records = records_;
    b.dropped = dropped_;
    b.ring_peak = (uint32_t)ring_.peak;
    b.ring_cap = (uint32_t)ring_.cap();
    uint64_t st = stall_max_us_ / 1000;
    b.stall_ms = (uint16_t)(st > 0xFFFF ? 0xFFFF : st);
    b.block_ms = (uint16_t)(block_max_ms_ > 0xFFFF ? 0xFFFF : block_max_ms_);
    tx.send(MSG_LOG_INFO, &b, sizeof b);
}

void SdLog::note_block(uint64_t gap_us) {
    uint64_t ms = gap_us / 1000;
    if (ms > block_max_ms_) block_max_ms_ = (uint32_t)(ms > 0xFFFFFFFFu ? 0xFFFFFFFFu : ms);
    ++block_n_;
}

void SdLog::do_command(const LogCmdBody& c, const LogCtx& ctx, LogTx& tx, bool& blocked) {
    auto ack = [&](uint8_t result, uint16_t index = 0) { info_frame(tx, LI_ACK, result, index, 0, 0, 0, c.sub); };
    switch (c.sub) {
        case LOG_START:
            if (!card_) return ack(LOG_NO_CARD);
            if (state_ == LS_RECORDING) return ack(LOG_OK, rec_index_);
            if (state_ == LS_STOPPING) return ack(LOG_NOT_NOW, rec_index_);        // still closing the last one
            if (!prepared_) {
                if (!ctx.quiet || blocked) return ack(LOG_NOT_NOW);
                blocked = true;
                if (!prepare(ctx.t_us)) return ack(LOG_CARD_ERROR);
            }
            start(ctx, tx, c.arg);
            return ack(LOG_OK, rec_index_);
        case LOG_STOP:
            stop(ctx.t_us);
            return ack(LOG_OK, rec_index_);
        case LOG_STATUS:
            return info_frame(tx, LI_STATUS, LOG_OK, rec_index_,
                              (uint32_t)(state_ == LS_IDLE ? last_size_ : written_ + ring_.used()));
        case LOG_ABORT:
            if (xfer_on_) xfer_end(tx, LOG_ABORTED);
            return ack(LOG_OK, c.index);
        case LOG_ACK:
            if (xfer_on_ && c.index == x_index_ && c.arg > x_acked_) {
                x_acked_ = c.arg < x_total_ ? c.arg : x_total_;
                if (x_next_ < x_acked_) x_next_ = x_acked_;
                t_progress_ = ctx.t_us;
            }
            return;
        default: break;
    }
    // the rest read or change the card: while disarmed and at rest only
    if (!card_) return ack(LOG_NO_CARD, c.index);
    if (!ctx.disarmed) return ack(LOG_NOT_NOW, c.index);
    bool active = (state_ != LS_IDLE && c.index == rec_index_) || (prepared_ && c.index == prep_index_);
    switch (c.sub) {
        case LOG_LIST: {
            if (blocked) return ack(LOG_NOT_NOW);
            blocked = true;
            LogFileInfo f[LOG_LIST_MAX];
            int n = card_->list(f, LOG_LIST_MAX);
            if (n < 0) return ack(LOG_CARD_ERROR);
            for (int i = 0; i < n; ++i)
                if (!(prepared_ && f[i].index == prep_index_))       // the waiting empty file isn't a log
                    info_frame(tx, LI_ENTRY, LOG_OK, f[i].index, f[i].size, (f[i].size + LOG_CHUNK - 1) / LOG_CHUNK);
            return info_frame(tx, LI_LIST_END, LOG_OK, 0, 0, 0, 0, LOG_LIST);
        }
        case LOG_GET: {
            if (active) return ack(LOG_BUSY, c.index);
            int64_t sz = card_->size(c.index);
            if (sz < 0) return ack(LOG_NO_FILE, c.index);
            xfer_on_ = true;                                  // (a GET while one runs restarts it: the host's repair)
            x_index_ = c.index;
            x_size_ = (uint32_t)sz;
            x_total_ = (x_size_ + LOG_CHUNK - 1) / LOG_CHUNK;
            uint32_t k = c.arg < x_total_ ? c.arg : x_total_;
            x_next_ = x_acked_ = x_crc_next_ = k;
            x_crc_ = 0;
            t_progress_ = ctx.t_us;
            return info_frame(tx, LI_XFER_BEGIN, LOG_OK, x_index_, x_size_, x_total_, 0, LOG_GET);
        }
        case LOG_DELETE: {
            if (active) return ack(LOG_BUSY, c.index);
            if (blocked) return ack(LOG_NOT_NOW, c.index);
            blocked = true;
            if (xfer_on_ && x_index_ == c.index) xfer_end(tx, LOG_ABORTED);
            return ack(card_->remove(c.index) ? LOG_OK : LOG_NO_FILE, c.index);
        }
        default:
            return ack(LOG_BAD, c.index);
    }
}

// -- the transfer -----------------------------------------------------------------------------------------------------------
void SdLog::xfer_end(LogTx& tx, uint8_t result) {
    info_frame(tx, LI_XFER_END, result, x_index_, x_size_, x_total_, x_crc_, LOG_GET);
    xfer_on_ = false;
}

void SdLog::xfer_service(const LogCtx& c, LogTx& tx) {
    if (!xfer_on_) return;
    if (!c.disarmed || !card_) return xfer_end(tx, LOG_ABORTED);   // never while the robot may drive
    if (x_acked_ >= x_total_) return xfer_end(tx, LOG_OK);
    if (x_next_ > x_acked_ && c.t_us - t_progress_ > LOG_RESEND_US) {   // the host fell silent: from its last ACK
        x_next_ = x_acked_;
        t_progress_ = c.t_us;
    }
    uint8_t body[sizeof(LogDataHead) + LOG_CHUNK];
    for (int k = 0; k < 4 && x_next_ < x_total_ && x_next_ < x_acked_ + LOG_WINDOW; ++k) {
        if (tx.room() < sizeof body + 16 + LOG_TX_RESERVE) break;
        uint32_t off = x_next_ * LOG_CHUNK;
        uint32_t n = x_size_ - off < LOG_CHUNK ? x_size_ - off : LOG_CHUNK;
        if (card_->read(x_index_, off, body + sizeof(LogDataHead), n) != (int)n) return xfer_end(tx, LOG_CARD_ERROR);
        if (x_next_ == x_crc_next_) {                     // each chunk once, in order (resends don't count again)
            x_crc_ = crc32_update(x_crc_, body + sizeof(LogDataHead), n);
            ++x_crc_next_;
        }
        LogDataHead h{x_index_, (uint16_t)n, x_next_};
        memcpy(body, &h, sizeof h);
        tx.send(MSG_LOG_DATA, body, sizeof h + n);
        ++x_next_;
    }
}

// -- the tick -----------------------------------------------------------------------------------------------------------------
bool SdLog::service(const LogCtx& c, LogTx& tx) {
    bool blocked = false;
    t_last_ = c.t_us;
    if (card_ && !booted_ && c.quiet) {                   // a board that didn't call boot(): the first quiet tick
        boot(c.t_us);
        blocked = true;
    }
    if (state_ != LS_IDLE && card_) {
        // the card: one sector a tick, only when it isn't busy (skip, never wait)
        if (const uint8_t* s = ring_.sector()) {
            if (card_->busy()) {
                if (!t_stall_) t_stall_ = c.t_us;
                else if (c.t_us - t_stall_ > stall_max_us_) stall_max_us_ = c.t_us - t_stall_;
            } else {
                t_stall_ = 0;
                if (card_->write(s, LOG_SECTOR)) {
                    ring_.pop_sector();
                    written_ += LOG_SECTOR;
                } else {                                  // the card failed (pulled, full): this recording is lost
                    card_bad_ = true;
                    state_ = LS_IDLE;
                    ring_.clear();
                    last_size_ = 0;
                    info_frame(tx, LI_STOPPED, LOG_CARD_ERROR, rec_index_);
                }
            }
        } else {
            t_stall_ = 0;
        }
        if (state_ == LS_RECORDING) {
            if (c.t_us >= t_sync_) {
                LogSync y{c.t_us, session_, records_, dropped_};
                rec(LR_SYNC, (uint32_t)c.t_us, &y, sizeof y);
                t_sync_ = c.t_us + LOG_SYNC_US;
            }
            if ((t_deadline_ && c.t_us >= t_deadline_) || written_ + ring_.used() + 8 * LOG_SECTOR >= LOG_PREALLOC_BYTES)
                stop(c.t_us);
        }
        // stopped and every whole sector written: the last bytes, truncate, close (BLOCKING: once quiet)
        if (state_ == LS_STOPPING && !ring_.sector() && c.quiet && !blocked) {
            size_t n;
            const uint8_t* r = ring_.rest(n);
            bool ok = n == 0 || card_->write(r, n);
            written_ += n;
            ok = card_->close_write((uint32_t)written_) && ok;
            ring_.drop_rest();
            last_size_ = (uint32_t)written_;
            state_ = LS_IDLE;
            blocked = true;
            info_frame(tx, LI_STOPPED, ok ? LOG_OK : LOG_CARD_ERROR, rec_index_, last_size_, 0, ring_.crc);
        }
    }
    // the host's commands (one blocking step a tick at most: the rest wait for the next)
    for (int k = q_n_; k > 0; --k) {
        LogCmdBody cmd = q_[q_head_];
        bool blocking = cmd.sub == LOG_LIST || cmd.sub == LOG_DELETE || (cmd.sub == LOG_START && !prepared_);
        if (blocking && blocked) break;
        q_head_ = (uint8_t)((q_head_ + 1) % (sizeof q_ / sizeof q_[0]));
        --q_n_;
        do_command(cmd, c, tx, blocked);
    }
    // the next file, ahead: created, then erased in steps (quiet only, one step a tick, not during a transfer)
    if (card_ && booted_ && state_ == LS_IDLE && c.quiet && !blocked && !xfer_on_) {
        if (!prepared_) {
            if (!t_retry_ || c.t_us >= t_retry_) {
                prepare(c.t_us);
                blocked = true;
            }
        } else if (erase_ok_ && erased_ < LOG_PREALLOC_BYTES && c.t_us - t_erase_ >= 20000) {
            erase_ok_ = card_->erase(erased_, LOG_ERASE_STEP);
            if (erase_ok_) erased_ += LOG_ERASE_STEP;
            t_erase_ = c.t_us;
            blocked = true;
        }
    }
    xfer_service(c, tx);
    if (c.t_us >= t_status_) {
        t_status_ = c.t_us + LOG_STATUS_US;
        info_frame(tx, LI_STATUS, LOG_OK, rec_index_,
                   (uint32_t)(state_ == LS_IDLE ? last_size_ : written_ + ring_.used()));
    }
    return blocked;
}

}  // namespace fw
