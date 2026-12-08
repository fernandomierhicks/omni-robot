// Transparent half-duplex USB <-> Feetech STS3215/ST3215 bus bridge for NodeMCU Amica (ESP8266).
//
// Wiring (3.3V TTL logic, ST3215 DATA accepts 2.0-5.0V):
//   NodeMCU D4 (GPIO2)  <--->  ST3215 bus DATA (S)   [1,000,000 bps half-duplex]
//   NodeMCU GND         <--->  ST3215 bus GND  (G) & external servo PSU (-)
//   External Servo PSU (+) ->  ST3215 bus VCC  (V)   [7.4V or 12V per servo model; NEVER connect to NodeMCU]
//   NodeMCU USB         <--->  PC (921,600 bps, 8N1 — CP2102 native rate; servo bus stays 1,000,000 bps)
//
// Protocol:
//   Forwards complete Feetech packets (0xFF 0xFF ID LEN INST/ERR ... CHK) from USB Serial to D4 (UART1 TX)
//   at 1 Mbps. When the instruction expects a status reply (PING, READ, SYNC_READ, or non-broadcast WRITE/
//   REG_WRITE/ACTION/RESET), D4 switches immediately after TX to INPUT_PULLUP and samples 1 Mbps RX using
//   cycle-accurate timing (160 MHz = 160 cycles/bit), forwarding any reply bytes back to USB Serial.
//   Broadcast SYNC_WRITE (0x83) / REG_WRITE returns immediately with zero RX wait for maximum update rate.
//   Sending "?BRIDGE\n" returns "OMNI_ESP8266_BRIDGE_OK\n" for PC link verification.

#include <Arduino.h>
#include <ESP8266WiFi.h>

extern "C" {
#include "ets_sys.h"
#include "osapi.h"
#include "eagle_soc.h"
#include "uart_register.h"
}

static constexpr uint32_t USB_BAUD = 921600;
static constexpr uint32_t BUS_BAUD = 1000000;
static constexpr uint8_t BUS_PIN = 2;     // GPIO2 = NodeMCU D4 (UART1 TX)
static constexpr uint8_t ACTIVITY_LED = 16; // GPIO16 = NodeMCU D0 (active-low LED near USB)

static constexpr uint8_t INST_PING       = 0x01;
static constexpr uint8_t INST_READ       = 0x02;
static constexpr uint8_t INST_WRITE      = 0x03;
static constexpr uint8_t INST_REG_WRITE  = 0x04;
static constexpr uint8_t INST_ACTION     = 0x05;
static constexpr uint8_t INST_RESET      = 0x06;
static constexpr uint8_t INST_SYNC_READ  = 0x82;
static constexpr uint8_t INST_SYNC_WRITE = 0x83;
static constexpr uint8_t BROADCAST_ID    = 0xFE;

// At 160 MHz CPU clock, 1 Mbps = 160 cycles per bit.
static constexpr uint32_t CYCLES_PER_BIT = F_CPU / BUS_BAUD; // 160

static uint8_t tx_buf[264];
static uint16_t tx_len = 0;
static uint8_t rx_buf[512];
static uint32_t last_byte_us = 0;
static uint32_t led_off_ms = 0;
static uint8_t probe_idx = 0;
static constexpr char PROBE_CMD[] = "?BRIDGE\n";

static inline uint8_t feetech_checksum(const uint8_t* pkt, uint16_t len) {
    // pkt[2]..pkt[len-2]
    uint32_t sum = 0;
    for (uint16_t i = 2; i < len - 1; ++i) {
        sum += pkt[i];
    }
    return (uint8_t)(~sum & 0xFF);
}

static inline void bus_tx_mode() {
    // Route GPIO2 to UART1 TX (FUNC_U1TXD_BK = 2 on PERIPHS_IO_MUX_GPIO2_U)
    PIN_FUNC_SELECT(PERIPHS_IO_MUX_GPIO2_U, FUNC_U1TXD_BK);
}

static inline void bus_rx_mode() {
    // Switch GPIO2 to plain GPIO input with pull-up so servo can drive DATA
    GPIO_REG_WRITE(GPIO_OUT_W1TS_ADDRESS, (1U << BUS_PIN));
    GPIO_REG_WRITE(GPIO_ENABLE_W1TC_ADDRESS, (1U << BUS_PIN));
    PIN_FUNC_SELECT(PERIPHS_IO_MUX_GPIO2_U, FUNC_GPIO2);
    PIN_PULLUP_EN(PERIPHS_IO_MUX_GPIO2_U);
}

static inline void wait_uart1_tx_done() {
    // Wait until UART1 TX FIFO is empty, then 11 us for the final byte + stop bit in shift reg
    while (((USS(1) >> USTXC) & 0xFF) != 0) {
        // spin (~10 us/byte)
    }
    delayMicroseconds(11);
}

// Capture up to max_bytes of 1 Mbps 8N1 serial data on GPIO2.
// first_wait_us: max wait for the first start bit.
// gap_wait_us: max idle gap between bytes (or between sequential SYNC_READ servo replies).
static uint16_t IRAM_ATTR bus_rx_capture(uint8_t* out, uint16_t max_bytes,
                                         uint32_t first_wait_us, uint32_t gap_wait_us) {
    uint16_t count = 0;
    const uint32_t first_wait_cyc = first_wait_us * (F_CPU / 1000000UL);
    const uint32_t gap_wait_cyc = gap_wait_us * (F_CPU / 1000000UL);
    const uint32_t half_bit = CYCLES_PER_BIT / 2;
    const uint32_t mask = (1U << BUS_PIN);

    noInterrupts();
    uint32_t wait_start = ESP.getCycleCount();
    uint32_t timeout_cyc = first_wait_cyc;

    while (count < max_bytes) {
        // Wait for falling edge (start bit == 0)
        bool got_start = false;
        while ((uint32_t)(ESP.getCycleCount() - wait_start) < timeout_cyc) {
            if ((GPI & mask) == 0) {
                got_start = true;
                break;
            }
        }
        if (!got_start) {
            break;
        }

        uint32_t t0 = ESP.getCycleCount();
        // Verify start bit is still low near middle (~0.45 bit) to reject tiny glitches
        uint32_t t_check = t0 + (CYCLES_PER_BIT * 45) / 100;
        while ((int32_t)(ESP.getCycleCount() - t_check) < 0) {}
        if ((GPI & mask) != 0) {
            // Glitch, keep waiting within remaining window
            continue;
        }

        // Sample 8 data bits at t0 + (1.5 + b) * CYCLES_PER_BIT
        uint8_t val = 0;
        uint32_t t_sample = t0 + CYCLES_PER_BIT + half_bit;
        for (uint8_t b = 0; b < 8; ++b) {
            while ((int32_t)(ESP.getCycleCount() - t_sample) < 0) {}
            if (GPI & mask) {
                val |= (1U << b);
            }
            t_sample += CYCLES_PER_BIT;
        }
        out[count++] = val;

        // Wait until ~9.2 bits from t0 (inside stop bit) before looking for next start bit
        uint32_t t_stop = t0 + (CYCLES_PER_BIT * 92) / 10;
        while ((int32_t)(ESP.getCycleCount() - t_stop) < 0) {}

        wait_start = ESP.getCycleCount();
        timeout_cyc = gap_wait_cyc;
    }

    interrupts();
    return count;
}

static uint8_t expected_reply_count(const uint8_t* pkt, uint16_t len) {
    if (len < 6) return 0;
    uint8_t id = pkt[2];
    uint8_t plen = pkt[3];
    uint8_t inst = pkt[4];
    if (inst == INST_SYNC_WRITE) return 0;
    if (inst == INST_SYNC_READ) {
        // params: start_addr, read_len, id1, id2, ...
        if (plen >= 4) {
            return (uint8_t)(plen - 4);
        }
        return 0;
    }
    if (id == BROADCAST_ID) {
        return 0;
    }
    if (inst == INST_PING || inst == INST_READ || inst == INST_WRITE ||
        inst == INST_REG_WRITE || inst == INST_ACTION || inst == INST_RESET) {
        return 1;
    }
    return 0;
}

static void IRAM_ATTR forward_packet(const uint8_t* pkt, uint16_t len) {
    // Activity LED on (active-low)
    digitalWrite(ACTIVITY_LED, LOW);
    led_off_ms = millis() + 20;

    uint8_t replies = expected_reply_count(pkt, len);

    bus_tx_mode();
    Serial1.write(pkt, len);
    wait_uart1_tx_done();

    if (replies > 0) {
        bus_rx_mode();
        // Wait up to 2.5 ms for first reply byte; allow up to 600 us gap between SYNC_READ servo replies
        uint32_t first_us = 2500;
        uint32_t gap_us = (replies > 1) ? 800 : 120;
        uint16_t rx_n = bus_rx_capture(rx_buf, sizeof(rx_buf), first_us, gap_us);
        bus_tx_mode();
        if (rx_n > 0) {
            Serial.write(rx_buf, rx_n);
        }
    }
}

void setup() {
    // Disable WiFi completely to eliminate ISR jitter on 1 Mbps timing
    WiFi.persistent(false);
    WiFi.mode(WIFI_OFF);
    WiFi.forceSleepBegin();
    delay(1);

    pinMode(ACTIVITY_LED, OUTPUT);
    digitalWrite(ACTIVITY_LED, HIGH);

    Serial.begin(USB_BAUD);
    Serial.setRxBufferSize(1024);

    // UART1 TX on GPIO2 (D4) at 1,000,000 bps
    Serial1.begin(BUS_BAUD);
    bus_tx_mode();
    // Warm up RX capture code path in cache before first bus transaction
    bus_rx_capture(rx_buf, 1, 10, 10);
    delay(2);
}

void loop() {
    uint32_t now_us = micros();
    if (tx_len > 0 && (uint32_t)(now_us - last_byte_us) > 5000) {
        // Stale partial packet timeout (5 ms)
        tx_len = 0;
    }

    while (Serial.available() > 0) {
        uint8_t b = (uint8_t)Serial.read();
        last_byte_us = micros();

        if (tx_len == 0) {
            if (b == (uint8_t)PROBE_CMD[probe_idx]) {
                ++probe_idx;
                if (PROBE_CMD[probe_idx] == '\0') {
                    probe_idx = 0;
                    digitalWrite(ACTIVITY_LED, LOW);
                    led_off_ms = millis() + 40;
                    Serial.print("OMNI_ESP8266_BRIDGE_OK\n");
                }
                continue;
            }
            probe_idx = (b == (uint8_t)PROBE_CMD[0]) ? 1 : 0;
            if (b == 0xFF) tx_buf[tx_len++] = b;
        } else {
            probe_idx = 0;
            if (tx_len == 1) {
                if (b == 0xFF) tx_buf[tx_len++] = b;
                else tx_len = 0;
            } else if (tx_len == 2) {
                if (b == 0xFF) {
                    // Extra leading 0xFF: keep as second header byte
                    tx_len = 2;
                } else {
                    tx_buf[tx_len++] = b; // ID
                }
            } else if (tx_len == 3) {
                if (b < 2 || (uint16_t)(4 + b) > sizeof(tx_buf)) {
                    tx_len = 0;
                } else {
                    tx_buf[tx_len++] = b; // LEN
                }
            } else {
                tx_buf[tx_len++] = b;
                uint16_t full_len = (uint16_t)(4 + tx_buf[3]);
                if (tx_len >= full_len) {
                    if (feetech_checksum(tx_buf, full_len) == tx_buf[full_len - 1]) {
                        forward_packet(tx_buf, full_len);
                    }
                    tx_len = 0;
                }
            }
        }
    }

    if (led_off_ms != 0 && (int32_t)(millis() - led_off_ms) >= 0) {
        digitalWrite(ACTIVITY_LED, HIGH);
        led_off_ms = 0;
    }
}
