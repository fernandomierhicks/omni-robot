// The RC receiver's CRSF stream (an ELRS receiver on Serial2, 420 kbaud). Board-free: the Teensy's layer feeds it the
// UART's bytes every tick; the SIL tests it on frames built in Python.
//
// CRSF (TBS Crossfire protocol, as ExpressLRS sends it): [sync 0xC8] [len] [type] [payload ...] [crc8], len = type +
// payload + crc (2..62), crc8 = CRC-8/DVB-S2 (poly 0xD5) over type + payload. Frames used here:
//   0x16 RC_CHANNELS_PACKED   22 bytes: 16 channels x 11 bits, little-endian bit order; 172..1811 = 988..2012 us,
//                             992 the centre (1500 us)
//   0x14 LINK_STATISTICS      10 bytes; byte 2 = uplink link quality %, 0 = the receiver lost the transmitter
// The link is up while channel frames keep coming (ELRS with failsafe "not set" stops sending them: radio/README.md)
// and the last link statistics, if any, don't report 0 % link quality.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace fw {

constexpr uint8_t CRSF_SYNC = 0xC8;
constexpr uint8_t CRSF_RC_CHANNELS = 0x16;
constexpr uint8_t CRSF_LINK_STATS = 0x14;
constexpr uint32_t CRSF_TIMEOUT_US = 100000;     // no channel frame for this long = no link (ELRS sends 25-1000 Hz)

uint8_t crsf_crc8(const uint8_t* d, size_t n);

// an 11-bit channel value -> -1..1 (992 = 0, 172 / 1811 = -1 / +1, clamped)
float crsf_scale(uint16_t raw);

struct CrsfRx {
    float ch[16] = {};           // -1..1, the last good frame's
    uint64_t t_last_us = 0;      // when the last channel frame ended (0 = never)
    int lq = -1;                 // uplink link quality % from the last LINK_STATISTICS (-1 = none seen)
    uint32_t frames = 0;         // channel frames received
    uint32_t bad_crc = 0;        // false starts and corrupt frames dropped

    // bytes as they arrive, with the time they were read; returns how many channel frames completed
    uint32_t feed(const uint8_t* d, size_t n, uint64_t t_us);
    // the link is up: a channel frame within CRSF_TIMEOUT_US of now, and no 0 % link quality reported
    bool ok(uint64_t now_us) const;

  private:
    uint8_t buf_[64];
    size_t n_ = 0;
    void frame(uint64_t t_us);
    void consume(size_t k);
};

}  // namespace fw
