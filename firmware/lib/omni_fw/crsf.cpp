#include "crsf.h"

#include <string.h>

namespace fw {

uint8_t crsf_crc8(const uint8_t* d, size_t n) {
    uint8_t crc = 0;
    for (size_t i = 0; i < n; ++i) {
        crc ^= d[i];
        for (int b = 0; b < 8; ++b) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
    }
    return crc;
}

float crsf_scale(uint16_t raw) {
    float v = ((float)raw - 992.0f) / 819.5f;     // (1811 - 172) / 2
    return v < -1.0f ? -1.0f : (v > 1.0f ? 1.0f : v);
}

void CrsfRx::frame(uint64_t t_us) {
    const uint8_t type = buf_[2];
    const uint8_t* p = buf_ + 3;
    const size_t plen = (size_t)buf_[1] - 2;
    if (type == CRSF_RC_CHANNELS && plen == 22) {
        uint32_t acc = 0;
        int bits = 0, c = 0;
        for (size_t i = 0; i < 22 && c < 16; ++i) {
            acc |= (uint32_t)p[i] << bits;
            bits += 8;
            while (bits >= 11 && c < 16) {
                ch[c++] = crsf_scale((uint16_t)(acc & 0x7FF));
                acc >>= 11;
                bits -= 11;
            }
        }
        t_last_us = t_us ? t_us : 1;
        frames++;                                         // channel frames
    } else if (type == CRSF_LINK_STATS && plen >= 3) {
        lq = p[2];
    }
}

void CrsfRx::consume(size_t k) {
    memmove(buf_, buf_ + k, n_ - k);
    n_ -= k;
}

uint32_t CrsfRx::feed(const uint8_t* d, size_t n, uint64_t t_us) {
    const uint32_t before = frames;
    for (size_t i = 0; i < n; ++i) {
        if (n_ == 0 && d[i] != CRSF_SYNC) continue;      // hunt for a frame start
        buf_[n_++] = d[i];
        while (n_ >= 2) {
            const size_t len = buf_[1];
            bool good = false;
            if (len >= 2 && len <= 62) {
                if (n_ < len + 2) break;                  // waiting for the rest
                good = crsf_crc8(buf_ + 2, len - 1) == buf_[len + 1];
                if (good) {
                    frame(t_us);
                    consume(len + 2);
                }
            }
            if (!good) {                                  // an impossible length or a bad CRC: a false start, or noise.
                bad_crc++;                                // Resync on the next 0xC8 already in the buffer
                size_t k = 1;
                while (k < n_ && buf_[k] != CRSF_SYNC) ++k;
                consume(k);
            }
        }
    }
    return frames - before;
}

bool CrsfRx::ok(uint64_t now_us) const {
    return t_last_us && now_us - t_last_us <= CRSF_TIMEOUT_US && lq != 0;
}

}  // namespace fw
