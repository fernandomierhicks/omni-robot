#include "sd_card.h"

#include <SdFat.h>

#include <stdio.h>
#include <string.h>

static SdFs g_sd;
static FsFile g_wr;                 // the file being recorded (open from create to close_write)
static FsFile g_rd;                 // the file being read (a transfer, the boot's recovery), kept open between reads
static int g_rd_index = -1;

static void file_name(uint16_t index, char* buf, size_t n) { snprintf(buf, n, "LOG%04u.BIN", (unsigned)index); }

// "LOGnnnn.BIN" -> nnnn, else -1
static int parse_name(const char* s) {
    if (strlen(s) != 11 || strncmp(s, "LOG", 3) != 0 || strcmp(s + 7, ".BIN") != 0) return -1;
    int v = 0;
    for (int i = 3; i < 7; ++i) {
        if (s[i] < '0' || s[i] > '9') return -1;
        v = v * 10 + (s[i] - '0');
    }
    return v;
}

static void close_read() {
    if (g_rd_index >= 0) g_rd.close();
    g_rd_index = -1;
}

bool SdLogCard::begin(void (*feed_watchdog)()) {
    feed_ = feed_watchdog;
    ok_ = g_sd.begin(SdioConfig(FIFO_SDIO));
    return ok_;
}

bool SdLogCard::create(uint16_t index, uint32_t prealloc) {
    char name[16];
    file_name(index, name, sizeof name);
    feed();
    if (g_wr.isOpen()) g_wr.close();
    if (!g_wr.open(name, O_RDWR | O_CREAT | O_TRUNC)) return false;
    bool ok = g_wr.preAllocate(prealloc);   // contiguous: writes never wait on the allocator mid-recording
    feed();
    if (!ok) {
        g_wr.close();
        g_sd.remove(name);
    }
    return ok;
}

// the open file's [offset, offset + n) to the card's erased state (SD ERASE on its contiguous sectors): written later
// they go faster (SdFat's LowLatencyLogger), and after a reset the data's end is the first erased sector
//
// Dec 3, on the robot's Teensy with its 32 GB SDHC (CID mfr 0x1B, OEM SM, GB1QT): SdFat's SdioCard::erase() returns false at once
// (3 us: the Teensy 4 SDIO mod's syncDevice() step) and leaves isBusy() true for good, so the logger never wrote a sector
// (ring full in 1 s, stall_ms rising, the next file open failing). The logger takes a failed erase as "nothing erased"
// (erase_ok_ false: a file a reset cut is kept whole, not trimmed), so the erase is OFF here; -DSD_LOG_ERASE brings it back
bool SdLogCard::erase(uint32_t offset, uint32_t n) {
#ifndef SD_LOG_ERASE
    (void)offset;
    (void)n;
    return false;
#else
    uint32_t first = 0, last = 0;
    if (!g_wr.isOpen() || !g_wr.contiguousRange(&first, &last)) return false;
    uint32_t a = first + offset / 512, b = first + (offset + n) / 512 - 1;
    if (b > last) b = last;
    if (a > b) return true;
    feed();
    bool ok = g_sd.card()->erase(a, b);
    feed();
    return ok;
#endif
}

bool SdLogCard::busy() { return g_wr.isOpen() && g_wr.isBusy(); }

bool SdLogCard::write(const uint8_t* d, size_t n) { return g_wr.isOpen() && g_wr.write(d, n) == n; }

bool SdLogCard::close_write(uint32_t size) {
    if (!g_wr.isOpen()) return false;
    feed();
    bool ok = g_wr.truncate(size);          // the preallocation's rest goes
    ok = g_wr.close() && ok;
    feed();
    return ok;
}

int SdLogCard::list(fw::LogFileInfo* out, int cap) {
    close_read();
    FsFile dir, e;
    if (!dir.open("/")) return -1;
    int n = 0;
    char name[32];
    feed();
    while (e.openNext(&dir, O_RDONLY)) {
        if (!e.isDir() && e.getName(name, sizeof name) > 0) {
            int idx = parse_name(name);
            if (idx > 0) {
                fw::LogFileInfo f{(uint16_t)idx, (uint32_t)e.fileSize()};
                if (n < cap) {
                    out[n++] = f;
                } else {                    // full: keep the highest indices (replace the lowest held)
                    int lo = 0;
                    for (int i = 1; i < n; ++i)
                        if (out[i].index < out[lo].index) lo = i;
                    if (f.index > out[lo].index) out[lo] = f;
                }
            }
        }
        e.close();
    }
    dir.close();
    feed();
    return n;
}

static bool open_read(uint16_t index) {
    if (g_rd_index == index) return true;
    close_read();
    char name[16];
    file_name(index, name, sizeof name);
    if (!g_rd.open(name, O_RDONLY)) return false;
    g_rd_index = index;
    return true;
}

int64_t SdLogCard::size(uint16_t index) { return open_read(index) ? (int64_t)g_rd.fileSize() : -1; }

int SdLogCard::read(uint16_t index, uint32_t offset, uint8_t* d, size_t n) {
    if (!open_read(index)) return -1;
    if (g_rd.curPosition() != offset && !g_rd.seekSet(offset)) return -1;
    return g_rd.read(d, n);
}

bool SdLogCard::truncate(uint16_t index, uint32_t size) {
    close_read();
    char name[16];
    file_name(index, name, sizeof name);
    FsFile f;
    feed();
    bool ok = f.open(name, O_RDWR) && f.truncate(size);
    f.close();
    feed();
    return ok;
}

bool SdLogCard::remove(uint16_t index) {
    close_read();
    char name[16];
    file_name(index, name, sizeof name);
    feed();
    bool ok = g_sd.remove(name);
    feed();
    return ok;
}
