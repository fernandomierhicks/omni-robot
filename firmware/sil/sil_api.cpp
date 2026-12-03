// The firmware core as a shared library for the MuJoCo sim (software in the loop, design.md 30). The sim fills
// FwHwInputs from its physics every 1 ms, calls fw_tick, and applies FwHwOutputs to its motor and servo models; the
// host side's bytes go through fw_rx / fw_tx. Built by build_sil.py (g++ in WSL, zig c++ on Windows).
#include <string.h>

#include <map>
#include <vector>

#include "board_teensy41.h"
#include "ak_motor.h"
#include "crsf.h"
#include "dm_motor.h"
#include "firmware.h"
#include "protocol.h"
#include "sd_log.h"
#include "sh2.h"

#if defined(_WIN32)
#define FW_API extern "C" __declspec(dllexport)
#else
#define FW_API extern "C" __attribute__((visibility("default")))
#endif

// The SD card in the SIL (Dec 2, sd_log.h): files in RAM. A created file reads as the preallocation's old contents
// (a pattern) until erased (erased_byte) or written, as a real card's preallocated space does; busy() can be held for a
// while (a card's write stall); writes can fail (a card pulled). The card outlives a firmware (an MCU reset keeps it)
struct RamFile {
    std::vector<uint8_t> data;     // what was written, from offset 0
    uint32_t size = 0;             // its size on the card (the preallocation until closed or truncated)
    uint32_t erased_to = 0;        // [data.size(), erased_to) reads erased; beyond, the old pattern
};

class RamCard : public fw::LogCard {
public:
    std::map<uint16_t, RamFile> files;
    bool present_ = true, fail_writes = false, erase_works = true;
    uint8_t erased_byte = 0xFF;
    uint64_t now_us = 0, busy_until_us = 0;
    int open_ = -1;
    uint32_t n_create = 0, n_erase = 0, n_write = 0, n_close = 0, n_busy = 0;

    size_t keep_bytes = 256u << 20;   // a long-running sim keeps at most this much: the oldest files go first

    bool present() override { return present_; }
    bool create(uint16_t index, uint32_t prealloc) override {
        size_t total = 0;
        for (auto& kv : files) total += kv.second.data.size();
        while (total > keep_bytes && files.size() > 1) {
            total -= files.begin()->second.data.size();
            files.erase(files.begin());
        }
        RamFile f;
        f.size = prealloc;
        files[index] = f;
        open_ = index;
        ++n_create;
        return true;
    }
    bool erase(uint32_t offset, uint32_t n) override {
        if (open_ < 0 || !erase_works) return false;
        RamFile& f = files[(uint16_t)open_];
        if (offset + n > f.erased_to) f.erased_to = offset + n;
        ++n_erase;
        return true;
    }
    bool busy() override {
        bool b = now_us < busy_until_us;
        n_busy += b;
        return b;
    }
    bool write(const uint8_t* d, size_t n) override {
        if (open_ < 0 || fail_writes) return false;
        RamFile& f = files[(uint16_t)open_];
        f.data.insert(f.data.end(), d, d + n);
        ++n_write;
        return true;
    }
    bool close_write(uint32_t size) override {
        if (open_ < 0) return false;
        RamFile& f = files[(uint16_t)open_];
        f.size = size;
        if (f.data.size() > size) f.data.resize(size);
        open_ = -1;
        ++n_close;
        return true;
    }
    int list(fw::LogFileInfo* out, int cap) override {
        int n = 0;
        for (auto it = files.rbegin(); it != files.rend() && n < cap; ++it) out[n++] = fw::LogFileInfo{it->first, it->second.size};
        return n;
    }
    int64_t size(uint16_t index) override {
        auto it = files.find(index);
        return it == files.end() ? -1 : (int64_t)it->second.size;
    }
    uint8_t byte_at(const RamFile& f, uint32_t off) const {
        if (off < f.data.size()) return f.data[off];
        if (off < f.erased_to) return erased_byte;
        return (uint8_t)(0xA5 ^ (off * 7) ^ (off >> 9));          // the preallocation's old contents
    }
    int read(uint16_t index, uint32_t offset, uint8_t* d, size_t n) override {
        auto it = files.find(index);
        if (it == files.end()) return -1;
        const RamFile& f = it->second;
        if (offset >= f.size) return 0;
        size_t m = f.size - offset < n ? f.size - offset : n;
        for (size_t i = 0; i < m; ++i) d[i] = byte_at(f, offset + (uint32_t)i);
        return (int)m;
    }
    bool truncate(uint16_t index, uint32_t size) override {
        auto it = files.find(index);
        if (it == files.end()) return false;
        it->second.size = size;
        if (it->second.data.size() > size) it->second.data.resize(size);
        return true;
    }
    bool remove(uint16_t index) override { return files.erase(index) > 0; }
};

struct SilFw {
    fw::Firmware fw;
    RamCard* card = nullptr;       // not owned (it survives the MCU: fw_card_new / fw_card_free)
    std::vector<uint8_t> ring;
};
static inline fw::Firmware* F(void* h) { return &static_cast<SilFw*>(h)->fw; }

FW_API void* fw_create(void) {
    SilFw* s = new SilFw();
    s->fw.init();
    return s;
}
FW_API void fw_destroy(void* h) { delete static_cast<SilFw*>(h); }
FW_API void fw_tick(void* h, const FwHwInputs* in, FwHwOutputs* out) {
    SilFw* s = static_cast<SilFw*>(h);
    if (s->card) s->card->now_us = in->t_us;
    s->fw.tick(*in, *out);
}
FW_API void fw_rx(void* h, const uint8_t* d, uint32_t n, uint64_t t_rx_us) { F(h)->rx(d, n, t_rx_us); }
FW_API uint32_t fw_tx(void* h, uint8_t* out, uint32_t cap) { return (uint32_t)F(h)->tx(out, cap); }
FW_API uint32_t fw_mode(void* h) { return F(h)->mode(); }
FW_API uint32_t fw_faults(void* h) { return F(h)->faults(); }

// -- the SD card and logger (Dec 2) -----------------------------------------------------------------------------------------
FW_API void* fw_card_new(void) { return new RamCard(); }
FW_API void fw_card_free(void* c) { delete static_cast<RamCard*>(c); }
// present, writes fail, erase works, the erased state's byte
FW_API void fw_card_set(void* c, int present, int fail_writes, int erase_works, int erased_byte) {
    RamCard* r = static_cast<RamCard*>(c);
    r->present_ = present != 0, r->fail_writes = fail_writes != 0, r->erase_works = erase_works != 0;
    r->erased_byte = (uint8_t)erased_byte;
}
FW_API void fw_card_busy_until(void* c, uint64_t t_us) { static_cast<RamCard*>(c)->busy_until_us = t_us; }
// counters: creates, erases, writes, closes, busy answers
FW_API void fw_card_counts(void* c, uint32_t* out5) {
    RamCard* r = static_cast<RamCard*>(c);
    uint32_t v[5] = {r->n_create, r->n_erase, r->n_write, r->n_close, r->n_busy};
    memcpy(out5, v, sizeof v);
}
// the files: index and size, highest first; returns how many
FW_API uint32_t fw_card_files(void* c, uint32_t* idx, uint32_t* size, uint32_t cap) {
    fw::LogFileInfo f[256];
    int n = static_cast<RamCard*>(c)->list(f, cap < 256 ? (int)cap : 256);
    for (int i = 0; i < n; ++i) idx[i] = f[i].index, size[i] = f[i].size;
    return (uint32_t)n;
}
FW_API int fw_card_read(void* c, uint32_t index, uint32_t offset, uint8_t* d, uint32_t n) {
    return static_cast<RamCard*>(c)->read((uint16_t)index, offset, d, n);
}
// a card (or null: none) and a ring of ring_bytes; boot: the board's setup step (trim a cut file, create the next one)
FW_API void fw_log_attach(void* h, void* card, uint32_t ring_bytes, int boot, uint64_t t_us) {
    SilFw* s = static_cast<SilFw*>(h);
    s->card = static_cast<RamCard*>(card);
    s->ring.assign(ring_bytes, 0);
    s->fw.attach_log(s->card, s->ring.data(), s->ring.size());
    if (boot && s->card) {
        s->card->now_us = t_us;
        s->fw.log_boot(t_us);
    }
}
// card state, state, index, records, dropped, prepared, transferring, stall max us
FW_API void fw_log_status(void* h, uint32_t* out8) {
    const fw::SdLog& l = F(h)->log();
    uint32_t v[8] = {l.card_state(), l.state(), l.index(), l.records(), l.dropped(), l.prepared(), l.transferring(),
                     l.stall_max_us()};
    memcpy(out8, v, sizeof v);
}
FW_API uint32_t fw_crc32(const uint8_t* d, uint32_t n) { return fw::crc32_update(0, d, n); }

FW_API void fw_odom(void* h, float* out) {
    const fw::Odometry& o = F(h)->odom();
    float v[9] = {o.pose.x, o.pose.y, o.pose.yaw, o.vx, o.vy, o.wz, o.slip, o.roll, o.pitch};
    memcpy(out, v, sizeof(v));
}

// layout checks for the ctypes mirror
FW_API uint32_t fw_sizeof(uint32_t which) {
    switch (which) {
        case 0: return sizeof(FwHwInputs);
        case 1: return sizeof(FwHwOutputs);
        case 2: return sizeof(fw::CmdBody);
        case 3: return sizeof(fw::StateBody);
        case 4: return sizeof(fw::ImuBody);
        case 5: return sizeof(FwCanFrame);
        case 6: return sizeof(fw::InfoBody);
        case 7: return sizeof(FwImuSample);
        case 8: return sizeof(fw::TimeBody);
        case 9: return sizeof(FwImuRaw);
        case 10: return sizeof(fw::LogInfoBody);
        case 11: return sizeof(fw::LogCmdBody);
        case 12: return sizeof(fw::DiagBody);
        default: return 0;
    }
}

// the BNO085 report parser (sh2.h): one channel-3 payload and its interrupt time -> IMU samples (gyro, accel, quat,
// time), each as 11 doubles: t_us, w x y z, gx gy gz, ax ay az. Returns how many
FW_API uint32_t fw_sh2_samples(const uint8_t* p, uint32_t n, uint64_t t_int_us, double* out, uint32_t cap) {
    fw::Sh2Report r[32];
    size_t nr = fw::sh2_parse(p, n, t_int_us, r, 32);
    static FwImuSample last{};
    FwImuSample s[16];
    size_t m = fw::sh2_samples(r, nr, last, s, cap < 16 ? cap : 16);
    for (size_t i = 0; i < m; ++i) {
        double* o = out + 11 * i;
        o[0] = (double)s[i].t_us;
        for (int a = 0; a < 4; ++a) o[1 + a] = s[i].quat[a];
        for (int a = 0; a < 3; ++a) o[5 + a] = s[i].gyro[a];
        for (int a = 0; a < 3; ++a) o[8 + a] = s[i].accel[a];
    }
    return (uint32_t)m;
}

// the RC receiver's CRSF parser (crsf.h), fed bytes as the Teensy's layer feeds it
FW_API void* fw_crsf_new(void) { return new fw::CrsfRx(); }
FW_API void fw_crsf_free(void* h) { delete static_cast<fw::CrsfRx*>(h); }
FW_API uint32_t fw_crsf_feed(void* h, const uint8_t* d, uint32_t n, uint64_t t_us) {
    return static_cast<fw::CrsfRx*>(h)->feed(d, n, t_us);
}
// -> the link at now_us (1 = up); ch16: the channels; info3: frames, bad_crc, lq
FW_API int fw_crsf_state(void* h, uint64_t now_us, float* ch16, int32_t* info3) {
    const fw::CrsfRx& r = *static_cast<fw::CrsfRx*>(h);
    memcpy(ch16, r.ch, sizeof(r.ch));
    info3[0] = (int32_t)r.frames;
    info3[1] = (int32_t)r.bad_crc;
    info3[2] = r.lq;
    return r.ok(now_us) ? 1 : 0;
}

// codec entry points for cross-checking the Python implementations (tests)
FW_API uint32_t fw_frame_encode(uint8_t type, uint8_t seq, const uint8_t* body, uint32_t len, uint8_t* out,
                                uint32_t cap) {
    return (uint32_t)fw::frame_encode(type, seq, body, len, out, cap);
}
FW_API uint32_t fw_crc16(const uint8_t* d, uint32_t n) { return fw::crc16(d, n); }
FW_API int fw_dm_decode(const FwCanFrame* f, float* out5) {
    fw::DmFeedback fb;
    fw::DmRange r{fw::prm::DM_PMAX, fw::prm::DM_VMAX, fw::prm::DM_TMAX};
    if (!fw::dm_decode_feedback(*f, r, fb)) return 0;
    out5[0] = fb.id;
    out5[1] = fb.err;
    out5[2] = fb.pos;
    out5[3] = fb.vel;
    out5[4] = fb.torque;
    return 1;
}

// CubeMars servo mode (ak_motor.h): the status decoder, and the command decoder the sim's motor model can cross-check
FW_API int fw_ak_decode_status(const FwCanFrame* f, float* out6) {
    fw::AkStatus st;
    if (!fw::ak_decode_status(*f, st)) return 0;
    out6[0] = st.id;
    out6[1] = st.pos_deg;
    out6[2] = st.erpm;
    out6[3] = st.current;
    out6[4] = st.temp_c;
    out6[5] = st.err;
    return 1;
}
FW_API int fw_ak_decode_command(const FwCanFrame* f, int32_t* out3) {
    uint8_t id = 0, mode = 0;
    int32_t v = 0;
    if (!fw::ak_decode_command(*f, id, mode, v)) return 0;
    out3[0] = id;
    out3[1] = mode;
    out3[2] = v;
    return 1;
}

FW_API uint32_t fw_board_report(char* out, uint32_t cap) { return (uint32_t)board::board_report(out, cap); }

// a few constants the sim's models must agree with (fw_params.h): name -> value
FW_API double fw_param(const char* name) {
    using namespace fw::prm;
    struct {
        const char* n;
        double v;
    } t[] = {{"DM_PMAX", DM_PMAX}, {"DM_VMAX", DM_VMAX}, {"DM_TMAX", DM_TMAX}, {"DM_MASTER_BASE", DM_MASTER_BASE},
             {"FLY_POLE_PAIRS", FLY_POLE_PAIRS}, {"MAX_WHEEL_SPEED", MAX_WHEEL_SPEED}, {"CMD_TIMEOUT", CMD_TIMEOUT},
             {"TILT_MIN", TILT_MIN}, {"TILT_MAX", TILT_MAX}, {"FEED_SPEED", FEED_SPEED},
             {"SYNC_PERIOD_US", (double)SYNC_PERIOD_US}, {"CAM_TRIGGER_HZ", CAM_TRIGGER_HZ},
             {"DM_SAMPLE_TO_RX_US", (double)DM_SAMPLE_TO_RX_US}, {"DRIVE_DAMIAO", DRIVE_DAMIAO ? 1.0 : 0.0},
             {"AK_POLE_PAIRS", AK_POLE_PAIRS}, {"AK_GEAR", AK_GEAR}, {"AK_MAX_ERPM", AK_MAX_ERPM}, {"AK_KT", AK_KT},
             {"AK_SAMPLE_TO_RX_US", (double)AK_SAMPLE_TO_RX_US},
             {"DM_DIR0", DM_DIR[0]}, {"DM_DIR1", DM_DIR[1]}, {"DM_DIR2", DM_DIR[2]}, {"DM_DIR3", DM_DIR[3]},
             {"DM_ID0", (double)DM_IDS[0]}, {"DM_ID1", (double)DM_IDS[1]}, {"DM_ID2", (double)DM_IDS[2]},
             {"DM_ID3", (double)DM_IDS[3]}};
    for (auto& e : t)
        if (strcmp(e.n, name) == 0) return e.v;
    return -1e300;
}
