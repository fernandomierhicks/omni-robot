// The MCU link's black box: the ring, the writer thread and the file (blackbox.hpp says what and why).
#include "omni_cpp/blackbox.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>

#ifdef __linux__
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace omni {

namespace {

int64_t ns_of(std::chrono::system_clock::time_point t) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
}

int64_t ns_of(std::chrono::steady_clock::time_point t) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
}

void record_head(uint8_t* h, int64_t t, uint8_t dir, uint32_t len) {
    std::memcpy(h, &t, 8);                       // little-endian hosts (x86-64, ARM64): the file is too
    h[8] = dir, h[9] = h[10] = h[11] = 0;
    std::memcpy(h + 12, &len, 4);
}

void append_record(std::vector<uint8_t>& out, int64_t t, uint8_t dir, const void* d, size_t n) {
    size_t at = out.size();
    out.resize(at + BLACKBOX_RECORD_HEAD + n);
    record_head(out.data() + at, t, dir, (uint32_t)n);
    if (n) std::memcpy(out.data() + at + BLACKBOX_RECORD_HEAD, d, n);
}

uint64_t count_records(const std::vector<uint8_t>& d) {
    uint64_t k = 0;
    for (size_t i = 0; i + BLACKBOX_RECORD_HEAD <= d.size(); ++k) {
        uint32_t len;
        std::memcpy(&len, d.data() + i + 12, 4);
        i += BLACKBOX_RECORD_HEAD + len;
    }
    return k;
}

}  // namespace

BlackBox::BlackBox(const BlackBoxConfig& c) : cfg_(c), ring_(std::max<size_t>(c.ring_bytes, 4096)) {
    enabled_ = cfg_.pre_s > 0.0;
    st_.enabled = enabled_;
    th_ = std::thread(&BlackBox::run, this);
}

BlackBox::~BlackBox() {
    {
        std::lock_guard<std::mutex> g(ctl_mtx_);
        quit_ = true;
    }
    ctl_cv_.notify_all();
    if (th_.joinable()) th_.join();
}

bool BlackBox::push(int64_t t, uint8_t dir, const uint8_t* d, size_t n) {
    if (!enabled_.load(std::memory_order_relaxed)) return false;
    const size_t cap = ring_.size(), need = BLACKBOX_RECORD_HEAD + n;
    uint8_t h[BLACKBOX_RECORD_HEAD];
    record_head(h, t, dir, (uint32_t)n);
    std::lock_guard<std::mutex> g(ring_mtx_);
    if (need > cap - used_) {                    // full: drop it and count (the caller never waits)
        ++dropped_, dropped_bytes_ += n;
        return false;
    }
    auto put = [&](const uint8_t* s, size_t k) {
        size_t first = std::min(k, cap - head_);
        std::memcpy(ring_.data() + head_, s, first);
        if (k > first) std::memcpy(ring_.data(), s + first, k - first);
        head_ = (head_ + k) % cap;
    };
    put(h, BLACKBOX_RECORD_HEAD);
    if (n) put(d, n);
    used_ += need, ++pushed_;
    peak_ = std::max(peak_, used_);
    t_newest_ = std::max(t_newest_, t);
    return true;
}

void BlackBox::start(const std::string& path, const BlackBoxHeader& h, double max_s) {
    {
        std::lock_guard<std::mutex> g(ctl_mtx_);
        want_start_ = true, next_path_ = path, next_header_ = h, next_max_s_ = max_s;
        next_header_.t_real_ns = ns_of(std::chrono::system_clock::now());
        next_header_.t_steady_ns = ns_of(std::chrono::steady_clock::now());
        if (!next_header_.t_ros_ns) next_header_.t_ros_ns = next_header_.t_real_ns;
    }
    enabled_ = true;                             // from now on records are taken, even with no pre-roll
    ctl_cv_.notify_all();
}

void BlackBox::stop() {
    {
        std::lock_guard<std::mutex> g(ctl_mtx_);
        want_stop_ = true, want_start_ = false;
    }
    ctl_cv_.notify_all();
}

void BlackBox::sync() {
    std::unique_lock<std::mutex> lk(ctl_mtx_);
    uint64_t want = ++sync_req_;
    ctl_cv_.notify_all();
    ctl_cv_.wait(lk, [&] { return sync_done_ >= want || quit_; });
}

BlackBoxStatus BlackBox::status() {
    BlackBoxStatus s;
    {
        std::lock_guard<std::mutex> g(ctl_mtx_);
        s = st_;
    }
    std::lock_guard<std::mutex> g(ring_mtx_);
    s.dropped = dropped_, s.dropped_bytes = dropped_bytes_, s.pushed = pushed_, s.ring_peak = peak_;
    s.enabled = enabled_;
    return s;
}

// -- the writer thread ---------------------------------------------------------------------------------------------
void BlackBox::drain(Block& b) {
    size_t from, n;
    uint64_t dr, drb;
    int64_t tnew;
    {
        std::lock_guard<std::mutex> g(ring_mtx_);
        from = tail_, n = used_, dr = dropped_, drb = dropped_bytes_, tnew = t_newest_;
    }
    b.t_last = tnew;
    if (n) {                                     // the producers write only past used_: this span is ours until freed
        const size_t cap = ring_.size(), first = std::min(n, cap - from);
        b.data.resize(n);
        std::memcpy(b.data.data(), ring_.data() + from, first);
        if (n > first) std::memcpy(b.data.data() + first, ring_.data(), n - first);
        std::lock_guard<std::mutex> g(ring_mtx_);
        tail_ = (tail_ + n) % cap, used_ -= n;
    }
    if (dr != drop_written_ && drop_written_ != ~0ull) {    // new drops: say so where they happened (the totals)
        const uint64_t v[2] = {dr, drb};
        append_record(b.data, tnew, BB_DROP, v, sizeof v);
    }
    drop_written_ = dr;
}

void BlackBox::write(const uint8_t* d, size_t n) {
    if (!f_ || !n) return;
    if (before_write) before_write();
    if (std::fwrite(d, 1, n, f_) != n) {
        std::lock_guard<std::mutex> g(ctl_mtx_);
        st_.error = "write failed: " + std::string(std::strerror(errno));
        std::fclose(f_);
        f_ = nullptr;
        return;
    }
    f_bytes_ += n;
}

void BlackBox::open_file() {
    BlackBoxHeader h;
    {
        std::lock_guard<std::mutex> g(ctl_mtx_);
        path_ = next_path_, h = next_header_, max_s_ = next_max_s_;
        st_.error.clear();
    }
    f_ = std::fopen(path_.c_str(), "ab");
    if (!f_) {
        std::lock_guard<std::mutex> g(ctl_mtx_);
        st_.error = path_ + ": " + std::strerror(errno);
        return;
    }
    std::setvbuf(f_, nullptr, _IOFBF, 1 << 16);
    t_open_ = t_fflush_ = std::chrono::steady_clock::now();
    f_bytes_ = f_records_ = 0;

    std::vector<uint8_t> hd(64, 0);
    std::memcpy(hd.data(), BLACKBOX_MAGIC, 8);
    uint16_t u[4] = {BLACKBOX_VERSION, 0, h.protocol_host, h.protocol_mcu};
    std::memcpy(hd.data() + 16, &h.t_ros_ns, 8);
    std::memcpy(hd.data() + 24, &h.t_real_ns, 8);
    std::memcpy(hd.data() + 32, &h.t_steady_ns, 8);
    std::memcpy(hd.data() + 40, h.build.data(), std::min<size_t>(h.build.size(), 12));
    uint32_t jl = (uint32_t)h.json.size();
    std::memcpy(hd.data() + 52, &jl, 4);         // 56..63 reserved
    hd.insert(hd.end(), h.json.begin(), h.json.end());
    u[1] = (uint16_t)hd.size();
    std::memcpy(hd.data() + 8, u, sizeof u);
    write(hd.data(), hd.size());

    // the drop totals at the start (later DROPs are differences from these), the pre-roll, the moment it started
    std::vector<uint8_t> r;
    {
        std::lock_guard<std::mutex> g(ring_mtx_);
        const uint64_t v[2] = {dropped_, dropped_bytes_};
        append_record(r, h.t_ros_ns, BB_DROP, v, sizeof v);
    }
    write(r.data(), r.size());
    f_records_ = 1;
    for (const Block& b : pre_) {
        write(b.data.data(), b.data.size());
        f_records_ += count_records(b.data);
    }
    r.clear();
    const std::string m = "start";
    append_record(r, h.t_ros_ns, BB_MARK, m.data(), m.size());
    write(r.data(), r.size());
    ++f_records_;
}

void BlackBox::close_file() {
    if (!f_) return;
    std::fflush(f_);
    std::fclose(f_);
    f_ = nullptr;
}

void BlackBox::run() {
#ifdef __linux__
    setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), cfg_.nice);     // below the link's threads
#endif
    const auto period = std::chrono::milliseconds(std::max(1, cfg_.flush_ms));
    for (;;) {
        bool start = false, stop = false, quit = false;
        uint64_t sync_want;
        {
            std::unique_lock<std::mutex> lk(ctl_mtx_);
            ctl_cv_.wait_for(lk, period, [&] { return quit_ || want_start_ || want_stop_ || sync_req_ > sync_done_; });
            start = want_start_, stop = want_stop_, quit = quit_, sync_want = sync_req_;
            want_start_ = want_stop_ = false;
        }
        if ((stop || quit) && !start) {
            Block b;
            drain(b);
            if (f_) {
                write(b.data.data(), b.data.size());
                f_records_ += count_records(b.data);
            }
            close_file();
            if (cfg_.pre_s > 0 && !b.data.empty()) pre_size_ += b.data.size(), pre_.push_back(std::move(b));
            if (quit) {
                std::lock_guard<std::mutex> g(ctl_mtx_);
                st_.on = false, sync_done_ = sync_want;
                ctl_cv_.notify_all();
                return;
            }
        }
        if (start) {
            close_file();
            open_file();
        }
        Block b;
        drain(b);
        if (!b.data.empty()) {
            if (f_) {
                write(b.data.data(), b.data.size());
                f_records_ += count_records(b.data);
            }
            if (cfg_.pre_s > 0) {
                pre_size_ += b.data.size();
                pre_.push_back(std::move(b));
            }
        }
        while (!pre_.empty() && (pre_size_ > cfg_.pre_bytes ||
                                 pre_.front().t_last < pre_.back().t_last - (int64_t)(cfg_.pre_s * 1e9))) {
            pre_size_ -= pre_.front().data.size();
            pre_.pop_front();
        }
        auto now = std::chrono::steady_clock::now();
        if (f_ && max_s_ > 0 && std::chrono::duration<double>(now - t_open_).count() >= max_s_) {
            close_file();
            std::lock_guard<std::mutex> g(ctl_mtx_);
            st_.error = "stopped at its " + std::to_string((int)max_s_) + " s limit";
        }
        if (f_ && std::chrono::duration<double>(now - t_fflush_).count() >= cfg_.file_flush_s) {
            std::fflush(f_);
            t_fflush_ = now;
        }
        if (!f_ && cfg_.pre_s <= 0) enabled_ = false;
        std::lock_guard<std::mutex> g(ctl_mtx_);
        if (want_start_ && !f_) enabled_ = true;              // a start() came in meanwhile
        st_.on = f_ != nullptr;
        st_.path = path_;
        st_.t = f_ ? std::chrono::duration<double>(now - t_open_).count() : st_.t;
        st_.bytes = f_bytes_, st_.records = f_records_;
        st_.pre_s_held = pre_.size() > 1 ? (pre_.back().t_last - pre_.front().t_last) * 1e-9 : 0.0;
        sync_done_ = std::max(sync_done_, sync_want);
        ctl_cv_.notify_all();
    }
}

}  // namespace omni
