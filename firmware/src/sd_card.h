// The Teensy 4.1's built-in microSD slot as the SD flight logger's card (lib/omni_fw/sd_log.h LogCard): SdFat over SDIO
// (FIFO mode, as the wheeled-leg robot's logger and SdFat's TeensySdioLogger), FAT32 or exFAT (SdFs), files
// LOGnnnn.BIN in the root. The core calls the BLOCKING steps only while the base is quiet; each feeds the watchdog
// before and after (a card that hangs longer than the watchdog's 0.5 s still resets the MCU).
#pragma once

#include "sd_log.h"

class SdLogCard : public fw::LogCard {
public:
    // setup(), before the watchdog: false = no card (or none that answers): the logger reports LC_NONE
    bool begin(void (*feed_watchdog)() = nullptr);
    void set_feed(void (*feed_watchdog)()) { feed_ = feed_watchdog; }   // once the watchdog runs
    bool present() override { return ok_; }
    bool create(uint16_t index, uint32_t prealloc) override;
    bool erase(uint32_t offset, uint32_t n) override;
    bool busy() override;
    bool write(const uint8_t* d, size_t n) override;
    bool close_write(uint32_t size) override;
    int list(fw::LogFileInfo* out, int cap) override;
    int64_t size(uint16_t index) override;
    int read(uint16_t index, uint32_t offset, uint8_t* d, size_t n) override;
    bool truncate(uint16_t index, uint32_t size) override;
    bool remove(uint16_t index) override;

private:
    bool ok_ = false;
    void (*feed_)() = nullptr;
    void feed() {
        if (feed_) feed_();
    }
};
