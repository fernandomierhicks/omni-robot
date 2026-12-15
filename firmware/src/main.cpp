// omni-robot MCU, Teensy 4.1: the hardware layer around the firmware core (design.md 4, 30).
//
// Every 1 ms: read the peripherals into FwHwInputs, Firmware::tick(), drive the peripherals from FwHwOutputs. The
// robot computer's bytes come and go on the native USB serial port between ticks. The core (lib/omni_fw) is the code the sim
// runs in the loop; only this file is Teensy-specific.
//
// Drivers here, and how far each is done:
//   CAN1, DM-2325 x4          FlexCAN_T4, 1 Mbit/s: complete (the protocol is in the core: dm_motor.cpp)
//   USB serial, host link   complete (framing in the core: protocol.cpp)
//   RoboClaw, feed motors     packet serial, speed commands + speed reads: written, VERIFY on the bench
//   STS3250, tilt servo       Feetech half-duplex bus, goal position + position reads: written, VERIFY on the bench
//   break-beams, e-stop, bumpers, battery ADC, buzzer, LED       complete (thresholds and divider ratio VERIFY)
//   BNO085 (SH-2 over SPI)    the wheeled-leg robot's proven driver ported (Nov 17): CEVA's SH-2 through the vendored,
//                             patched Adafruit_BNO08x (lib/Adafruit_BNO08x), PS0/WAKE and PS1 strapped high on the
//                             module, so reset-as-wake handshakes; game RV + calibrated gyro + accelerometer at 100 Hz,
//                             each sample's time from the INT edge and the SH-2 delays; stalls and sensor resets
//                             recovered without a reboot. Its test_imu passed on this Teensy and module (Nov 17)
//   time references           written, VERIFY: SYNC_OUT and CAM_TRIG on one-shot PIT timers at the core's scheduled
//                             MCU times, the fired time read in the timer's interrupt; the left camera's STROBE on a pin
//                             interrupt (both edges). CAN replies stamped by FlexCAN's own timer (design.md 10)
//   bidirectional DShot       TODO: stub, no output or telemetry yet (the core's rpm loop is ready for it)
//   ELRS / CRSF               written (Nov 30): channels 1-8 and the link from the receiver (crsf.h), VERIFY on the
//                             robot with the TX15; telemetry to the radio (radio/README.md) not yet sent
//   watchdog (WDOG1)          written, VERIFY on the bench: a loop that stops feeding it for 0.5 s resets the MCU,
//                             which boots DISARMED
//   microSD (SD flight log)   Dec 2: SdFat over SDIO (sd_card.cpp) under the core's logger (lib/omni_fw/sd_log.h): the
//                             records go to a 128 kB ring in RAM2, one 512-byte sector a tick to the card when it isn't
//                             busy; no card = the logger says so and records nothing. VERIFY on the robot (no card yet)
//
// Build variants (platformio.ini): env arm (the default, fw_params_arm.h: CubeMars AK40-10 drives in servo mode,
// ak_motor.h), env arm_bench (the same on a bare bench Teensy: the e-stop input ignored, a fixed 24 V reported; never
// on a robot) and env catch (fw_params.h: Damiao DM-2325, dm_motor.h). The core picks the protocol (DRIVE_DAMIAO); this
// layer only carries each frame's id kind (CubeMars servo mode answers extended frames only). CubeMars bench notes from
// the wheeled-leg robot: CAN needs a common ground with the motor (its UART connector's GND), and servo mode, the
// status broadcast (send_can_status, off at the factory) and the command timeout are set in the CubeMars tool.
#include <Adafruit_BNO08x.h>                 // CEVA's SH-2 (its sh2.h, not lib/omni_fw's SIL parser of the same name)
#include <Arduino.h>
#include <FlexCAN_T4.h>
#include <SPI.h>
#include <Wire.h>

#include "board_teensy41.h"
#include "can_phase.h"
#include "crsf.h"
#include "firmware.h"
#include "sd_card.h"

using namespace board;

static fw::Firmware g_fw;
static FwHwInputs g_in;
static FwHwOutputs g_out;
static FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can1;
// the SD flight log (Dec 2): the card and the ring between the records and it. 128 kB: ~0.95 s of a card's write stall
// at ~135 kB/s before a record is dropped (SdFat's TeensySdioLogger sizes for 0.4 s; the stall on the robot's card is
// measured by the logger: STATUS stall_ms). RAM2 (DMAMEM), the CPU's alone (SDIO FIFO mode copies, no DMA)
static SdLogCard g_card;
DMAMEM static uint8_t g_log_ring[128 * 1024] __attribute__((aligned(32)));
static uint32_t g_loop_us = 0;                    // the last loop's work, us (STATE's tick record: LogTick loop_us)

// -- hardware constants (VERIFY at assembly) ----------------------------------------------------------------------
static constexpr float V_BUS_DIVIDER = 11.0f;          // 100k / 10k divider on A17 (not wired on the robot: the INA3221 below)
#ifndef INA_SHUNT_OHM
#define INA_SHUNT_OHM 0.1f                             // CH1's shunt: 0.1 ohm (Fernando, Dec 3; the CJMCU-3221's stock one).
#endif                                                 // The chip reads +-163.8 mV across it: 1.64 A full scale at 0.1 ohm;
                                                       // a lower shunt for more current: -DINA_SHUNT_OHM=<ohm>
#ifndef INA_SHUNT2_OHM
#define INA_SHUNT2_OHM 0.1f                            // CH2's (the 12 V rail) and CH3's (the 19 V rail): the module's stock
#endif                                                 // 0.1 ohm too (VERIFY if he fits others)
#ifndef INA_SHUNT3_OHM
#define INA_SHUNT3_OHM 0.1f
#endif
static constexpr float ADC_REF = 3.3f;
static constexpr float FEED_COUNTS_PER_REV = 464.64f;  // Pololu 25D 9.7:1, 48 CPR encoder at the output
static constexpr int FEED_DIR[2] = {1, -1};            // the two feed wheels counter-rotate
static constexpr uint8_t ROBOCLAW_ADDR = 0x80;
static constexpr uint8_t SERVO_ID = 1;
static constexpr int TILT_DIR = 1;                     // servo steps per +tilt
static constexpr int TILT_ZERO = 2048;                 // servo position at a level module

// -- the power rails: an INA3221 on Wire (Dec 3; CH2 / CH3 Dec 14) ---------------------------------------------------
// CH1 = the main battery (6S pack), CH2 = the 12 V rail (the arm's converter), CH3 = the 19 V rail (the computer's
// converter; not energized yet: it reads ~0 V). Each channel's bus voltage and its shunt's current.
// The module's A0 pin FLOATS (Dec 3, on the robot's Teensy: the chip answered at 0x40, 0x41 and 0x43 from one transaction
// to the next, so a fixed address failed ~80% of the reads): every transaction tries the last address that answered, then
// the other three (a NACK costs ~30 us); tying A0 to GND on the module makes it 0x40 for good. All three channels,
// 4-sample averages, 1.1 ms conversions (a full set every ~26 ms). One register is read per call from the 1 kHz loop,
// every 5 ms (~0.1 ms a transaction at 400 kHz) in the order of SEQ: the battery's bus and shunt every 20 ms (~50 Hz each,
// as before), the 12 V and 19 V rails' every 40 ms (~25 Hz). A reading older than 0.25 s is not used: the pack then reads
// 0 V, the fail-safe side (the core's low-battery fault stop), never a stale healthy number; a rail then reads 0
#ifdef V_BUS_INA3221
struct Ina3221 {
    static constexpr uint16_t CONFIG = 0x7327;   // CH1, CH2, CH3 on, 4 averages, 1.1 ms + 1.1 ms, continuous
    static constexpr float SHUNT_OHM[3] = {INA_SHUNT_OHM, INA_SHUNT2_OHM, INA_SHUNT3_OHM};
    // the reads in turn: channel (0-2) x 2 + (0 bus voltage, 1 shunt): the battery twice as often as each rail
    static constexpr uint8_t SEQ[8] = {0, 1, 2, 3, 0, 1, 4, 5};
    uint8_t addr = 0x40;                         // the last address that answered
    bool present = false;                        // the manufacturer / die ID read (TI 0x5449, 0x3220)
    float v[3] = {}, i[3] = {}, mv[3] = {};      // each channel's V, A, shunt mV
    uint32_t t_v_us[3] = {}, t_i_us[3] = {};     // when each was read (micros32); 0 = never
    uint32_t next_us = 0, n_err = 0, n_ok = 0, n_cfg = 0;
    uint8_t phase = 0;

    bool rd1(uint8_t a, uint8_t reg, uint16_t& out) {
        Wire.beginTransmission(a);
        Wire.write(reg);
        if (Wire.endTransmission(false) != 0) return false;
        if (Wire.requestFrom((int)a, 2) != 2) return false;
        out = (uint16_t)(Wire.read() << 8);
        out |= Wire.read();
        return true;
    }
    bool wr1(uint8_t a, uint8_t reg, uint16_t val) {
        Wire.beginTransmission(a);
        Wire.write(reg);
        Wire.write((uint8_t)(val >> 8));
        Wire.write((uint8_t)val);
        return Wire.endTransmission() == 0;
    }
    bool rd(uint8_t reg, uint16_t& out) {        // the last good address first, then the others
        for (uint8_t k = 0; k < 4; ++k) {
            uint8_t a = 0x40 + ((addr - 0x40 + k) & 3);
            if (rd1(a, reg, out)) { addr = a; return true; }
        }
        return false;
    }
    bool wr(uint8_t reg, uint16_t val) {
        for (uint8_t k = 0; k < 4; ++k) {
            uint8_t a = 0x40 + ((addr - 0x40 + k) & 3);
            if (wr1(a, reg, val)) { addr = a; return true; }
        }
        return false;
    }
    bool identify() {
        uint16_t man = 0, die = 0;
        present = rd(0xFE, man) && rd(0xFF, die) && man == 0x5449 && die == 0x3220;
        return present && wr(0x00, CONFIG);
    }
    // registers: channel c's shunt voltage 0x01 + 2c, its bus voltage 0x02 + 2c
    void take_v(uint8_t c, uint32_t now) {
        uint16_t r;
        if (rd(0x02 + 2 * c, r)) { v[c] = ((int16_t)r >> 3) * 0.008f; t_v_us[c] = now ? now : 1; ++n_ok; } else ++n_err;
    }
    void take_i(uint8_t c, uint32_t now) {
        uint16_t r;
        if (rd(0x01 + 2 * c, r)) {
            mv[c] = ((int16_t)r >> 3) * 0.04f;
            i[c] = mv[c] * 1e-3f / SHUNT_OHM[c];
            t_i_us[c] = now ? now : 1;
            ++n_ok;
        } else ++n_err;
    }
    void begin() {
        Wire.begin();
        Wire.setClock(400000);
        for (int k = 0; k < 8 && !identify(); ++k) delay(2);
        delay(30);                               // the first set, so the first tick has a real pack voltage
        for (uint8_t c = 0; c < 3; ++c) { take_v(c, micros()); take_i(c, micros()); }
    }
    void poll(uint32_t now) {                    // micros32; called once a tick
        if ((int32_t)(now - next_us) < 0) return;
        next_us = now + 5000;
        if (!present) { identify(); return; }    // never seen (or its ID unread): keep trying
        if (++n_cfg % 400 == 0) { wr(0x00, CONFIG); return; }     // (a reset chip falls back to its slow default)
        uint8_t s = SEQ[phase++ & 7];
        if (s & 1) take_i(s >> 1, now); else take_v(s >> 1, now);
    }
    float volts(uint8_t c, uint32_t now) const { return fresh(t_v_us[c], now) ? v[c] : 0.0f; }
    float amps(uint8_t c, uint32_t now) const { return fresh(t_i_us[c], now) ? i[c] : 0.0f; }
    static bool fresh(uint32_t t, uint32_t now) { return t && (uint32_t)(now - t) < 250000u; }
};
static Ina3221 g_ina;
#endif

// -- watchdog ------------------------------------------------------------------------------------------------------
// WDOG1, 0.5 s: (WT + 1) x 0.5 s. A hung loop resets the MCU; after the reset it boots DISARMED and the drive motors'
// own CAN timeouts stop them (VERIFY both on the bench: the reset fires; the motors' comm-loss timeout is set).
static void watchdog_start() {
    CCM_CCGR3 |= CCM_CCGR3_WDOG1(CCM_CCGR_ON);
    WDOG1_WMCR = 0;                                                         // no power-down counter
    WDOG1_WCR = WDOG_WCR_WDA | WDOG_WCR_SRS | WDOG_WCR_WT(0) | WDOG_WCR_WDE;
}

static inline void watchdog_feed() {
    WDOG1_WSR = 0x5555;
    WDOG1_WSR = 0xAAAA;
}

// -- 64-bit microseconds ----------------------------------------------------------------------------------------
// micros64() runs in the loop only; an interrupt keeps micros() (32 bits, wraps every 71 min) and the loop extends it
static uint64_t micros64() {
    static uint32_t last = 0;
    static uint64_t hi = 0;
    uint32_t now = micros();
    if (now < last) hi += (1ull << 32);
    last = now;
    return hi | now;
}

// a 32-bit capture (micros() in an interrupt, an IMU stamp) as a 64-bit MCU time near now64, before or after it. Dec 1:
// this was unsigned, so a capture a few microseconds after now64 was read (the sync edge's interrupt while the IMU was
// polled) came out ~2^64; the core's time references then stepped their next edge toward it forever and the watchdog
// reset the MCU (DIAG: WDOG1 in the core's tick), ~1-2 s after boot as the first whole-second sync pulse fired
static uint64_t extend_us(uint32_t t32, uint64_t now64) {
    return now64 - (uint64_t)(int64_t)(int32_t)((uint32_t)now64 - t32);
}

// -- CAN reply stamps (design.md 10) ------------------------------------------------------------------------------
// FlexCAN copies its free-running 16-bit timer into each mailbox as a frame is received (CAN_message_t::timestamp).
// The timer counts CAN bit times (1 us at 1 Mbit/s) and wraps every 65.5 ms; read next to micros64() it turns each
// frame's stamp into MCU microseconds. VERIFY on the bench: the capture point (the i.MX RT1060 manual: the start of
// the identifier field) and that the timer runs at the bit rate. The core wants the end of the frame: + its length.
static constexpr uint32_t CAN1_BASE = 0x401D0000;               // FlexCAN1 (FlexCAN_T4's CAN1)
static constexpr uint32_t DM_REPLY_US = 124;                    // an 8-byte reply on the wire (est, with stuffing)
static constexpr uint32_t EXT_REPLY_US = 150;                   // ... an extended one (29-bit id: CubeMars, est)
static inline uint16_t can1_timer() { return (uint16_t)(*(volatile uint32_t*)(CAN1_BASE + 0x8)); }

// -- CAN1's mailboxes and health (Dec 1) -------------------------------------------------------------------------------
// FlexCAN_T4's default is 16 mailboxes: 0-3 standard RX, 4-7 extended RX, 8-15 TX. Four AK40-10s broadcast 2000
// extended frames a second into those 4 mailboxes, polled once a tick: a burst of more than four in a millisecond
// (frames bunched by retransmissions after bus errors, worst with the motors under load on the floor) overwrote one,
// and a motor whose broadcasts kept landing in those bursts went unheard for the 50 ms that fault-stops the base. Now:
// all 64, 44 of them for the AK40-10s' extended frames (the Damiao build's replies are standard), 16 to transmit.
static constexpr int CAN_MB_RX_END = 48;                        // mailboxes 0..47 receive, 48..63 transmit
static constexpr int CAN_MB_STD = fw::prm::DRIVE_DAMIAO ? 40 : 4;  // the first ones standard, the rest extended
extern "C" uint32_t sh2_op_timeout_us;                           // lib/Adafruit_BNO08x sh2.c's wait for a reply
static uint32_t g_reset_cause = 0;                              // SRC_SRSR at boot (why the MCU last reset)
// Where the loop was when the MCU reset (Dec 1: the watchdog reset it ~2 s after boot, and nothing said where it hung):
// a breadcrumb in RAM2, which the startup code doesn't clear, so the next boot can report it (DIAG reset_cause bits
// 16-23: the stage, 24-31: the IMU driver's phase)
enum LoopStage : uint8_t { ST_NONE = 0, ST_USB_RX = 1, ST_CAN_RX = 2, ST_IMU = 3, ST_INPUTS = 4, ST_TICK = 5,
                           ST_OUTPUTS = 6, ST_USB_TX = 7, ST_IDLE = 8 };
static constexpr uint32_t CRUMB_MAGIC = 0x0A11CE5Du;
DMAMEM static volatile uint32_t g_crumb[8] __attribute__((aligned(32)));   // magic, stage, IMU phase (one cache line)
// RAM2 is behind the data cache: flush the line, or a reset loses what is still in the cache
static inline void crumb(uint8_t stage) {
    g_crumb[1] = stage;
    arm_dcache_flush((void*)g_crumb, 32);
}
static uint32_t g_can_tx_full = 0;                              // writes that found no free mailbox (queued), since
                                                                // the last tick

// -- CAN1's commands, each on its own motor's clock (Dec 1, can_phase.h) ---------------------------------------------
// The CubeMars build sends each command a set delay after its own motor's broadcast is due, the delay sliding 5 us a
// second through the 2 ms cycle (MCU uptime us / 200 mod 2000), within one period of the tick that made it; loop()
// sends it then (it spins between ticks). Commanded on the tick instead, the motors went silent now and then
// (components/ak40-10 README). The Damiao build, BENCH_CAN_AT_ONCE (the old way, for comparison) and a motor not
// heard recently send at once. env arm_bench_can_listen (BENCH_CAN_TX_OFF) sends nothing
#if defined(BENCH_CAN_AT_ONCE)
static constexpr bool CAN_PHASED = false;
#else
static constexpr bool CAN_PHASED = !fw::prm::DRIVE_DAMIAO;
#endif
static fw::CanPhase g_phase;
static CAN_message_t g_tx_q[FW_CAN_MAX];
static uint32_t g_tx_n = 0;
static uint64_t g_tx_at = 0;                                    // when to send g_tx_q (MCU us)

static void can_send(const CAN_message_t& msg) {
    if (can1.write(msg) < 0) ++g_can_tx_full;                   // no free mailbox: the library queued it
}

static void can_tx_flush() {
    for (uint32_t i = 0; i < g_tx_n; ++i) can_send(g_tx_q[i]);
    g_tx_n = 0;
}

static void can_setup() {
    can1.begin();
    can1.setBaudRate(1000000);
    can1.setMaxMB(64);
    for (int i = 0; i < 64; ++i) {
        if (i < CAN_MB_RX_END) can1.setMB((FLEXCAN_MAILBOX)i, RX, i < CAN_MB_STD ? STD : EXT);
        else can1.setMB((FLEXCAN_MAILBOX)i, TX);
    }
}

// the controller's health this tick: the error flags (ESR1 bits 10-15; the library's interrupt clears them as it goes,
// keeping the changes for error(), so both are read), fault confinement and the error counters (ECR)
static void can_health(FwHwInputs& in) {
    volatile uint32_t& esr1 = *(volatile uint32_t*)(CAN1_BASE + 0x20);
    uint32_t esr = esr1;
    CAN_error_t e;
    while (can1.error(e, false)) esr |= e.ESR1;
    esr1 = esr & 0x0000FC06u;                                   // clear the flags read (write 1 to clear)
    uint32_t ecr = *(volatile uint32_t*)(CAN1_BASE + 0x1C);
    static const uint8_t bits[6] = {14, 15, 13, 12, 11, 10};    // BIT0, BIT1, ACK, CRC, FORM, STUFF
    uint32_t f = 0;
    for (int k = 0; k < 6; ++k)
        if (esr & (1u << bits[k])) f |= 1u << k;
    in.can_err_flags = f;
    uint32_t fc = (esr >> 4) & 3u;
    in.can_fltconf = (fc >= 2 || (esr & (1u << 2))) ? 2 : fc;   // 1x: bus off; BOFFINT: it went bus off since
    in.can_tec = ecr & 0xFFu;
    in.can_rec = (ecr >> 8) & 0xFFu;
    in.can_tx_full = g_can_tx_full;
    in.reset_cause = g_reset_cause;
    g_can_tx_full = 0;
}

// -- RoboClaw packet serial (Serial3) -----------------------------------------------------------------------------
static uint16_t crc16_rc(const uint8_t* d, size_t n) {          // RoboClaw: CRC-16/XMODEM (poly 0x1021, init 0)
    uint16_t crc = 0;
    for (size_t i = 0; i < n; ++i) {
        crc ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

struct RoboClaw {
    uint8_t rx[16];
    size_t n = 0;
    int pending = -1;                   // which motor's speed read is in flight
    uint32_t t_sent = 0;
    float speed[2] = {0, 0};
    bool fresh = false;

    void speed_cmd(int motor, float rad_s) {
        int32_t qpps = (int32_t)lroundf(rad_s * FEED_DIR[motor] * FEED_COUNTS_PER_REV / (2.0f * PI));
        uint8_t p[8] = {ROBOCLAW_ADDR, (uint8_t)(motor == 0 ? 35 : 36), (uint8_t)(qpps >> 24), (uint8_t)(qpps >> 16),
                        (uint8_t)(qpps >> 8), (uint8_t)qpps};
        uint16_t c = crc16_rc(p, 6);
        p[6] = c >> 8;
        p[7] = c & 0xFF;
        Serial3.write(p, 8);
    }
    void request_speed(int motor) {
        uint8_t p[2] = {ROBOCLAW_ADDR, (uint8_t)(motor == 0 ? 18 : 19)};
        Serial3.write(p, 2);
        pending = motor;
        n = 0;
        t_sent = millis();
    }
    // replies: 0xFF for each write; speed reads: 4 bytes speed, status, CRC (over the request and the reply)
    void poll() {
        while (Serial3.available()) {
            uint8_t b = Serial3.read();
            if (pending < 0) continue;                           // write acks
            if (n == 0 && b == 0xFF) continue;
            rx[n++] = b;
            if (n == 7) {
                uint8_t all[9] = {ROBOCLAW_ADDR, (uint8_t)(pending == 0 ? 18 : 19)};
                memcpy(all + 2, rx, 5);
                if (crc16_rc(all, 7) == (uint16_t)((rx[5] << 8) | rx[6])) {
                    int32_t q = (int32_t)((uint32_t)rx[0] << 24 | (uint32_t)rx[1] << 16 | (uint32_t)rx[2] << 8 | rx[3]);
                    if (rx[4]) q = -q;                           // status bit: direction
                    speed[pending] = (float)q * 2.0f * PI / FEED_COUNTS_PER_REV * FEED_DIR[pending];
                    fresh = true;
                }
                pending = -1;
                n = 0;
            }
        }
        if (pending >= 0 && millis() - t_sent > 5) pending = -1;  // no reply: try again later
    }
};
static RoboClaw g_rc;

// -- Feetech STS3250 bus (Serial4, half duplex) -----------------------------------------------------------------------
struct StsServo {
    uint8_t rx[16];
    size_t n = 0;
    bool waiting = false;
    uint32_t t_sent = 0;
    float pos = 0.0f;
    bool fresh = false;

    static uint8_t chk(const uint8_t* p, size_t n) {
        uint8_t s = 0;
        for (size_t i = 2; i < n; ++i) s += p[i];
        return (uint8_t)~s;
    }
    void goal(float tilt_rad) {
        int steps = TILT_ZERO + (int)lroundf(TILT_DIR * tilt_rad / (2.0f * PI) * 4096.0f);
        steps = constrain(steps, 0, 4095);
        uint8_t p[9] = {0xFF, 0xFF, SERVO_ID, 5, 0x03, 0x2A, (uint8_t)(steps & 0xFF), (uint8_t)(steps >> 8), 0};
        p[8] = chk(p, 8);
        Serial4.write(p, 9);
    }
    void torque(bool on) {
        uint8_t p[8] = {0xFF, 0xFF, SERVO_ID, 4, 0x03, 0x28, (uint8_t)(on ? 1 : 0), 0};
        p[7] = chk(p, 7);
        Serial4.write(p, 8);
    }
    void request_pos() {
        uint8_t p[8] = {0xFF, 0xFF, SERVO_ID, 4, 0x02, 0x38, 2, 0};
        p[7] = chk(p, 7);
        Serial4.write(p, 8);
        waiting = true;
        n = 0;
        t_sent = millis();
    }
    void poll() {
        while (Serial4.available()) {
            uint8_t b = Serial4.read();
            if (!waiting) continue;
            if (n < 2 && b != 0xFF) {
                n = 0;
                continue;
            }
            rx[n++] = b;
            if (n == 8) {                                         // FF FF ID LEN ERR P_lo P_hi CHK
                if (rx[2] == SERVO_ID && chk(rx, 7) == rx[7]) {
                    int steps = rx[5] | (rx[6] << 8);
                    pos = (float)(steps - TILT_ZERO) / 4096.0f * 2.0f * PI * TILT_DIR;
                    fresh = true;
                }
                waiting = false;
                n = 0;
            }
        }
        if (waiting && millis() - t_sent > 3) waiting = false;
    }
};
static StsServo g_servo;

// -- BNO085 over SPI: the wheeled-leg robot's driver (its lib/IMU), ported --------------------------------------------
// CEVA's SH-2 library through the vendored Adafruit_BNO08x (lib/Adafruit_BNO08x: bounded SPI handshakes, no hidden
// resets, a report FIFO; plus our patch that stamps each transfer at the INT edge). SPI0 mode 3 at 3 MHz, CS 10, INT 9,
// RST 6. PS0/WAKE and PS1 are strapped high on the module (SPI), so the host can't wake the hub before a write: like the
// wheeled-leg robot, every configuration is sent right after a reset (the boot wake window) or on an interrupt the
// sensor raised (it is awake then). The required reports (game rotation vector, calibrated gyro) go first; the
// accelerometer is staged on the next interrupt.
//   boot (setup, before the watchdog: begin_SPI's product-id exchange takes ~0.5 s): up to 2 attempts; if both fail the
//     IMU stays off (the core reports IMU_SILENT) until the MCU restarts
//   runtime: streams silent for STREAM_TIMEOUT_MS or a sensor reset -> GRACE (its own retry) -> a reset pulse (not
//     blocking: RESET_LOW) -> WAIT_RESET -> required reports -> CONFIG_AUX -> WAIT_DATA -> NOMINAL; a failed attempt
//     retries every RETRY_MS. While it recovers no samples go out, so the core's IMU_SILENT shows it (50 ms)
// Rates (Dec 3, measured on this robot's BNO085, 8 s each, the production reset / enable / drain sequence): the hub's
// output is shared and the accelerometer is what starves. Dec 2's 400 Hz gyro + 500 Hz accelerometer + 100 Hz game RV gave
// 244 + 47 + 61 Hz (the robot computer's /imu fell to 61 Hz). Delivered, Hz (rv / gyro / accel): requests 100 / 400 / 500
// -> 60 / 240 / 46; 100 / 200 / 200 -> 100 / 201 / 164; 100 / 100 / 200..500 -> 100 / 100 / 254..281 (a request above
// ~250 gets ~281: the hub's next period); 100 / 125 / 400 -> 100 / 200 / 138; no RV, 400 / 500 -> 297 / 94; accelerometer
// alone 500 -> 509; gyro-integrated RV 400 + accelerometer 200 -> 396 + 44; the raw reports didn't enable. So: the game
// rotation vector at 100 Hz and the calibrated gyro at 100 Hz (the EKF's rate, back at 100 Hz) and the accelerometer
// requested at 400 Hz, which delivers ~281 Hz (the SD log's vibration channel; the wheeled-leg robot's note in
// wheeled-leg-robot/components/characterization/IMU_Adafruit found the same sharing). Every report goes to the SD log as
// it came (FwImuRaw, its own time). The robot computer gets 100 Hz samples: one per gyro report (HOST_DIV 1), the
// accelerometer averaged over the ~2.8 reports since the last sample (a box filter: point samples of the rollers' spikes
// aliased, as the sim's accel_avg models), stamped at the gyro report's time, with the newest game RV.
// The game RV's yaw restarts at 0 after a sensor reset; the driver turns it back to the last yaw it sent so heading stays
// continuous (any turn during the gap is lost from the IMU's yaw).
struct Bno085 {
    static constexpr uint32_t RV_HZ = 100;                // heading: the EKF needs no more
    static constexpr uint32_t GYRO_HZ = 100;              // (the host's rate; a higher gyro takes the accelerometer's share)
    static constexpr uint32_t ACCEL_HZ = 400;             // asked 400, delivered ~281 Hz
    static constexpr uint32_t HOST_HZ = 100;              // the samples to the robot computer
    static constexpr uint32_t HOST_DIV = GYRO_HZ / HOST_HZ;
    static constexpr uint32_t STREAM_TIMEOUT_MS = 100;
    static constexpr uint32_t GRACE_MS = 20;              // the BNO's own retry of an unserviced transfer is ~10 ms
    static constexpr uint32_t RESET_LOW_MS = 10;
    static constexpr uint32_t WAKE_TIMEOUT_MS = 500;      // reset notice / first interrupt / first data
    static constexpr uint32_t RETRY_MS = 1000;
    static constexpr uint8_t MAX_DRAIN = 40;              // ~1000 reports/s: a late tick finds a few dozen
    enum class Phase : uint8_t { OFF, NOMINAL, GRACE, RESET_LOW, WAIT_RESET, CONFIG_AUX, WAIT_DATA, RETRY_DELAY };

    Adafruit_BNO08x dev{(int8_t)pin::BNO_RST};
    Phase phase = Phase::OFF;
    uint32_t t_phase = 0;
    uint32_t last_rv_ms = 0, last_gyro_ms = 0;
    bool have_quat = false;
    float quat[4] = {1, 0, 0, 0};                         // w x y z, yaw-corrected across sensor resets
    float accel[3] = {0, 0, 9.81f};
    float yaw_off = 0, last_out_yaw = 0;
    bool restitch = false, any_out = false;
    float gsum[3] = {}, asum[3] = {};                     // the host sample's averages: sums since the last one
    uint32_t gn = 0, an = 0;
    uint64_t tsum = 0;
    struct {
        uint32_t boot_attempts, sensor_resets, recovery_attempts, recoveries, stalls, failures, dropped, invalid,
            raw_dropped;
    } diag{};

    bool int_low() const { return digitalReadFast(pin::BNO_INT) == LOW; }
    void enter(Phase p) { phase = p; t_phase = millis(); }

    bool enable(sh2_SensorId_t id, uint32_t hz) { return dev.enableReport(id, hz ? 1000000UL / hz : 0, true); }
    bool enable_required() {
        return enable(SH2_GAME_ROTATION_VECTOR, RV_HZ) && enable(SH2_GYROSCOPE_CALIBRATED, GYRO_HZ);
    }

    void clear_fresh() {
        last_rv_ms = last_gyro_ms = 0;
        have_quat = false;
        gn = an = 0;
        tsum = 0;
        for (int k = 0; k < 3; ++k) gsum[k] = asum[k] = 0;
    }

    // setup(): blocking, before the watchdog starts
    bool begin() {
        pinMode(pin::BNO_CS, OUTPUT);
        digitalWriteFast(pin::BNO_CS, HIGH);
        // PS0/WAKE + PS1 high at reset = SPI; BOOTN high = its application. Strapped on the bench module (then these
        // pins are unconnected or at the same level); routed here on the carrier (pcb/v1 J4)
        for (uint8_t p : {pin::BNO_WAKE, pin::BNO_PS1, pin::BNO_BOOTN}) {
            pinMode(p, OUTPUT);
            digitalWriteFast(p, HIGH);
        }
        for (int a = 0; a < 2; ++a) {
            diag.boot_attempts++;
            if (!dev.begin_SPI(pin::BNO_CS, pin::BNO_INT)) continue;
            // reset as wake: service one boot transfer, then configure before the hub can sleep again
            dev.hardwareReset();
            const uint32_t t0 = millis();
            while (!int_low() && millis() - t0 <= WAKE_TIMEOUT_MS) {}
            if (!int_low()) { sh2_close(); continue; }
            sh2_SensorValue_t ignored;
            (void)dev.getSensorEvent(&ignored);
            (void)dev.wasReset();
            dev.clearSensorEvents();
            clear_fresh();
            if (!enable_required()) { sh2_close(); continue; }
            enter(Phase::CONFIG_AUX);
            return true;
        }
        enter(Phase::OFF);
        return false;
    }

    void begin_reset() {
        diag.recovery_attempts++;
        clear_fresh();
        restitch = true;
        dev.clearSensorEvents();
        (void)dev.wasReset();
        pinMode(pin::BNO_RST, OUTPUT);
        digitalWriteFast(pin::BNO_RST, LOW);
        enter(Phase::RESET_LOW);
    }

    void fail() {
        diag.failures++;
        enter(Phase::RETRY_DELAY);
    }

    static float yaw_of(const float* q) {
        return atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3]));
    }

    void on_rotation(float qi, float qj, float qk, float qr, uint32_t now) {
        if (!isfinite(qi) || !isfinite(qj) || !isfinite(qk) || !isfinite(qr)) { diag.invalid++; return; }
        const float n2 = qi * qi + qj * qj + qk * qk + qr * qr;
        if (!(n2 > 0.25f && n2 < 2.25f)) { diag.invalid++; return; }
        const float k = 1.0f / sqrtf(n2);
        const float q[4] = {qr * k, qi * k, qj * k, qk * k};
        if (restitch) {                                   // the first rotation after a reset: keep the heading
            if (any_out) yaw_off = last_out_yaw - yaw_of(q);
            restitch = false;
        }
        const float c = cosf(0.5f * yaw_off), s = sinf(0.5f * yaw_off);    // a turn about the world's z, first
        quat[0] = c * q[0] - s * q[3];
        quat[1] = c * q[1] - s * q[2];
        quat[2] = c * q[2] + s * q[1];
        quat[3] = c * q[3] + s * q[0];
        have_quat = true;
        last_rv_ms = now;
    }

    // a report as it came, for the SD log
    void raw_out(FwImuRaw* raw, uint32_t rcap, uint32_t& nr, uint8_t kind, uint64_t t, const float* v, int nv) {
        if (nr >= rcap) { diag.raw_dropped++; return; }
        FwImuRaw& r = raw[nr++];
        r.t_us = t;
        r.kind = kind;
        for (int k = 0; k < 4; ++k) r.v[k] = k < nv ? v[k] : 0.0f;
    }

    void handle(const sh2_SensorValue_t& v, FwImuSample* out, uint32_t cap, uint32_t& n, FwImuRaw* raw, uint32_t rcap,
                uint32_t& nr, uint64_t now64, uint32_t now) {
        const uint64_t t = extend_us((uint32_t)v.timestamp, now64);
        if (v.sensorId == SH2_GAME_ROTATION_VECTOR) {
            on_rotation(v.un.gameRotationVector.i, v.un.gameRotationVector.j, v.un.gameRotationVector.k,
                        v.un.gameRotationVector.real, now);
            if (have_quat && last_rv_ms == now) raw_out(raw, rcap, nr, FW_IMU_RV, t, quat, 4);   // (yaw-corrected)
        } else if (v.sensorId == SH2_ACCELEROMETER) {
            const auto& a = v.un.accelerometer;
            if (!isfinite(a.x) || !isfinite(a.y) || !isfinite(a.z)) { diag.invalid++; return; }
            accel[0] = a.x, accel[1] = a.y, accel[2] = a.z;
            for (int k = 0; k < 3; ++k) asum[k] += accel[k];
            ++an;
            raw_out(raw, rcap, nr, FW_IMU_ACCEL, t, accel, 3);
        } else if (v.sensorId == SH2_GYROSCOPE_CALIBRATED) {
            const auto& g = v.un.gyroscope;
            if (!isfinite(g.x) || !isfinite(g.y) || !isfinite(g.z)) { diag.invalid++; return; }
            last_gyro_ms = now;
            const float gv[3] = {g.x, g.y, g.z};
            raw_out(raw, rcap, nr, FW_IMU_GYRO, t, gv, 3);
            for (int k = 0; k < 3; ++k) gsum[k] += gv[k];
            tsum += t;
            if (++gn < HOST_DIV) return;
            // a host sample: the last HOST_DIV gyro reports' mean (and the accelerometer's since the last sample),
            // at their mean time
            const float kg = 1.0f / (float)gn, ka = an ? 1.0f / (float)an : 0.0f;
            const uint64_t ts = tsum / gn;
            float gm[3], am[3];
            for (int k = 0; k < 3; ++k) {
                gm[k] = gsum[k] * kg;
                am[k] = an ? asum[k] * ka : accel[k];
                gsum[k] = asum[k] = 0;
            }
            gn = an = 0;
            tsum = 0;
            if (!have_quat) return;                       // the core takes its heading zero from the first sample
            if (n >= cap) { diag.dropped++; return; }
            FwImuSample& s = out[n++];
            s.t_us = ts;
            memcpy(s.quat, quat, sizeof(quat));
            memcpy(s.gyro, gm, sizeof(gm));
            memcpy(s.accel, am, sizeof(am));
            last_out_yaw = yaw_of(quat);
            any_out = true;
        }
    }

    bool fresh(uint32_t now) const {
        return last_rv_ms && last_gyro_ms && now - last_rv_ms <= STREAM_TIMEOUT_MS &&
               now - last_gyro_ms <= STREAM_TIMEOUT_MS;
    }

    // every tick: -> the host samples (each with its own time) since the last call; raw / nr: every report (the SD log)
    uint32_t poll(FwImuSample* out, uint32_t cap, FwImuRaw* raw, uint32_t rcap, uint32_t& nr, uint64_t now64) {
        const uint32_t now = millis();
        nr = 0;
        switch (phase) {
            case Phase::OFF: return 0;
            case Phase::RESET_LOW:
                if (now - t_phase >= RESET_LOW_MS) {
                    digitalWriteFast(pin::BNO_RST, HIGH);
                    enter(Phase::WAIT_RESET);
                }
                return 0;
            case Phase::WAIT_RESET:                       // the first transfer after our reset: configure at once
                if (int_low()) {
                    sh2_SensorValue_t ignored;
                    (void)dev.getSensorEvent(&ignored);
                    (void)dev.wasReset();
                    diag.sensor_resets++;
                    dev.clearSensorEvents();
                    clear_fresh();
                    if (enable_required()) enter(Phase::CONFIG_AUX);
                    else fail();
                } else if (now - t_phase > WAKE_TIMEOUT_MS) {
                    fail();
                }
                return 0;
            case Phase::CONFIG_AUX:                       // on an interrupt the sensor raised: it is awake
                if (int_low()) {
                    if (enable(SH2_ACCELEROMETER, ACCEL_HZ)) enter(Phase::WAIT_DATA);
                    else fail();
                } else if (now - t_phase > WAKE_TIMEOUT_MS) {
                    fail();
                }
                return 0;
            case Phase::RETRY_DELAY:
                if (now - t_phase >= RETRY_MS) begin_reset();
                return 0;
            default: break;                               // NOMINAL, GRACE, WAIT_DATA: read
        }
        uint32_t n = 0;
        sh2_SensorValue_t v;
        for (uint8_t i = 0; i < MAX_DRAIN; ++i) {         // drain first: a late tick finds what the sensor kept
            if (!dev.hasQueuedSensorEvent() && !int_low()) break;
            if (!dev.getSensorEvent(&v)) break;
            handle(v, out, cap, n, raw, rcap, nr, now64, now);
        }
        const uint32_t t = millis();
        if (dev.wasReset()) {                             // the sensor reset by itself: its reports are gone
            diag.sensor_resets++;
            clear_fresh();
            restitch = true;
            phase = Phase::GRACE;
            t_phase = t - GRACE_MS;                       // reconfigure through our own reset, next tick
            return n;
        }
        const bool ok = fresh(t);
        switch (phase) {
            case Phase::NOMINAL:
                if (!ok) { diag.stalls++; enter(Phase::GRACE); }
                break;
            case Phase::GRACE:
                if (ok) { diag.recoveries++; enter(Phase::NOMINAL); }
                else if (t - t_phase >= GRACE_MS) begin_reset();
                break;
            case Phase::WAIT_DATA:
                if (ok) { if (diag.recovery_attempts) diag.recoveries++; enter(Phase::NOMINAL); }
                else if (t - t_phase > WAKE_TIMEOUT_MS) fail();
                break;
            default: break;
        }
        return n;
    }
};
static Bno085 g_bno;

// -- time references (design.md 10) --------------------------------------------------------------------------------
// The core schedules each edge in MCU microseconds; a one-shot PIT timer fires it and its interrupt reads the time it
// actually rose, which is what the core reports (the TIME events). Pulse widths: SYNC_OUT 10 us, CAM_TRIG 20 us (VERIFY
// the OV9782's FSIN minimum).
struct EdgeTimer {
    IntervalTimer t;
    uint8_t pin = 0;
    uint32_t width_us = 10;
    uint64_t armed_for = 0;
    volatile uint32_t fired32 = 0;
    volatile bool fired = false;

    void fire() {
        digitalWriteFast(pin, HIGH);
        fired32 = micros();
        delayMicroseconds(width_us);
        digitalWriteFast(pin, LOW);
        fired = true;
        t.end();                                            // one shot
    }
    // re-arm when the schedule moved and the edge is due within the next tick and a bit
    void arm(uint64_t when, uint64_t now64, void (*isr)()) {
        if (!when || when == armed_for || when <= now64 || when - now64 > 1500) return;
        armed_for = when;
        t.begin(isr, (uint32_t)(when - now64));
        t.priority(16);                                     // above USB and the serial ports: the edge's jitter
    }
    uint64_t take(uint64_t now64) {
        if (!fired) return 0;
        fired = false;
        return extend_us(fired32, now64);
    }
};
static EdgeTimer g_sync, g_cam;
static void sync_isr() { g_sync.fire(); }
static void cam_isr() { g_cam.fire(); }

static volatile uint32_t g_strobe_rise32 = 0, g_strobe_width = 0;
static volatile bool g_strobe_new = false;
static void strobe_isr() {
    uint32_t now = micros();
    if (digitalReadFast(pin::CAM_STROBE)) {
        g_strobe_rise32 = now;
    } else {
        g_strobe_width = now - g_strobe_rise32;
        g_strobe_new = true;
    }
}

// -- stubs (TODO) -----------------------------------------------------------------------------------------------------
// Bidirectional DShot600 on the two ESC pins: throttle 0..1 -> 48..2047, 0 -> DShot 0; decode the eRPM telemetry
// (GCR, period in us as a 9-bit mantissa + 3-bit exponent) into fly_erpm, set fly_new.
static void dshot_write(const float*, bool) {}
static bool dshot_telemetry(FwHwInputs&) { return false; }

// -- RC receiver: CRSF from the ELRS receiver (Serial2, 420 kbaud; the parser is the core's crsf.h) -------------------
// Channels 1-8 -> rc[] (-1..1); the link (fresh channel frames, link quality not 0) -> rc_ok. Failsafe: ELRS with
// failsafe "not set" stops sending channels, so 100 ms later rc_ok = 0 and the core ignores the sticks.
static fw::CrsfRx g_crsf;
static uint8_t g_crsf_mem[256];                  // Serial2's extra receive buffer: a late tick loses no frames

static bool crsf_poll(FwHwInputs& in) {
    uint8_t b[64];
    int n;
    while ((n = Serial2.available()) > 0) {
        n = Serial2.readBytes((char*)b, min(n, (int)sizeof(b)));
        g_crsf.feed(b, (size_t)n, in.t_us);
    }
    for (int i = 0; i < 8; ++i) in.rc[i] = g_crsf.ch[i];
    return g_crsf.ok(in.t_us);
}

// -- setup / loop ---------------------------------------------------------------------------------------------------------
void setup() {
    g_reset_cause = SRC_SRSR;                    // why it reset (DIAG): read first, then cleared for the next boot
    SRC_SRSR = g_reset_cause;                    // (its bits are write-1-to-clear)
    if (g_crumb[0] == CRUMB_MAGIC)               // the last run's breadcrumb: where the loop was when it reset
        g_reset_cause |= ((g_crumb[1] & 0xFFu) << 16) | ((g_crumb[2] & 0xFFu) << 24);
    g_crumb[0] = CRUMB_MAGIC;
    g_crumb[1] = ST_NONE;
    g_crumb[2] = 0;
    arm_dcache_flush((void*)g_crumb, 32);
    Serial.begin(2000000);                       // native USB: the baud is ignored
    can_setup();
    Serial3.begin(460800);                       // RoboClaw packet serial (VERIFY: set the same in Motion Studio)
    Serial4.begin(1000000, SERIAL_HALF_DUPLEX);  // STS bus
    Serial2.addMemoryForRead(g_crsf_mem, sizeof(g_crsf_mem));
    Serial2.begin(420000);                       // CRSF
    pinMode(pin::BEAM_CATCH, INPUT);
    pinMode(pin::BEAM_FEED_EXIT, INPUT);
    pinMode(pin::ESTOP, INPUT_PULLUP);
    pinMode(pin::BUMPER_FRONT, INPUT_PULLUP);
    pinMode(pin::BUMPER_REAR, INPUT_PULLUP);
    pinMode(pin::BUZZER, OUTPUT);
    pinMode(pin::LED, OUTPUT);
    analogWriteFrequency(pin::IR_EMIT, 38000);   // the beams' receivers are 38 kHz demodulators
    analogWrite(pin::IR_EMIT, 128);
    analogReadResolution(12);
#ifdef V_BUS_INA3221
    g_ina.begin();                               // before the watchdog: the first pack reading
#endif
    g_bno.begin();
    sh2_op_timeout_us = 60000;                   // from here the watchdog runs: a silent sensor may hold the loop 60 ms,
                                                 // never the 0.5 s that resets the MCU (the boot exchange above needs 3 s)
    g_sync.pin = pin::SYNC_OUT;
    g_cam.pin = pin::CAM_TRIG;
    g_cam.width_us = 20;
    pinMode(pin::SYNC_OUT, OUTPUT);
    pinMode(pin::CAM_TRIG, OUTPUT);
    pinMode(pin::CAM_STROBE, INPUT);
    attachInterrupt(digitalPinToInterrupt(pin::CAM_STROBE), strobe_isr, CHANGE);
    g_fw.init();
    // the SD flight log: no card is a state (STATUS LC_NONE), not an error. Before the watchdog: the boot step trims a
    // file a reset cut and creates + preallocates the next one (~0.1 s), so a recording starts at once
    g_card.begin();
    g_fw.attach_log(&g_card, g_log_ring, sizeof(g_log_ring));
    g_fw.log_boot(micros64());
    g_servo.torque(true);
    watchdog_start();                            // last: setup's own waits don't count
    g_card.set_feed(watchdog_feed);              // from here each blocking card step feeds it before and after
}

static void read_inputs(uint64_t t_us) {
    FwHwInputs& in = g_in;
    memset(&in, 0, sizeof(in));
    in.t_us = t_us;
    CAN_message_t msg;
    crumb(ST_CAN_RX);
    uint16_t timer_now = can1_timer();
    uint64_t now64 = micros64();
    while (in.n_can_rx < FW_CAN_MAX && can1.read(msg)) {
        FwCanFrame& f = in.can_rx[in.n_can_rx++];
        f.id = msg.id;
        f.ext = msg.flags.extended ? 1 : 0;
        f.len = msg.len;
        memcpy(f.data, msg.buf, 8);
        f.t_rx_us = now64 - (uint16_t)(timer_now - msg.timestamp) + (f.ext ? EXT_REPLY_US : DM_REPLY_US);   // its end
        if (msg.flags.overrun) ++in.can_rx_overrun;               // a frame before this one was overwritten: lost
    }
    // the mailboxes are read in their own order, not the frames' arrival: put them back in time order
    for (uint32_t a = 1; a < in.n_can_rx; ++a)
        for (uint32_t b = a; b > 0 && in.can_rx[b].t_rx_us < in.can_rx[b - 1].t_rx_us; --b) {
            FwCanFrame t = in.can_rx[b];
            in.can_rx[b] = in.can_rx[b - 1];
            in.can_rx[b - 1] = t;
        }
    if (CAN_PHASED)                              // each motor's broadcasts: its clock, for its next command's timing
        for (uint32_t a = 0; a < in.n_can_rx; ++a) {
            const FwCanFrame& f = in.can_rx[a];
            if (!f.ext || ((f.id >> 8) & 0xFF) != 0x29) continue;               // an AK40-10's status (ak_motor.h)
            for (int k = 0; k < fw::prm::N_WHEELS && k < fw::CanPhase::N; ++k)
                if (fw::prm::DM_IDS[k] == (f.id & 0xFF)) g_phase.heard(k, f.t_rx_us - EXT_REPLY_US);
        }
    can_health(in);
    crumb(ST_IMU);
    g_crumb[2] = (uint32_t)g_bno.phase;
    in.imu_n = g_bno.poll(in.imu, FW_IMU_MAX, in.imu_raw, FW_IMU_RAW_MAX, in.imu_raw_n, now64);
    in.loop_us = g_loop_us;
    crumb(ST_INPUTS);
    in.sync_fired_us = g_sync.take(now64);
    in.cam_fired_us = g_cam.take(now64);
    if (g_strobe_new) {
        noInterrupts();
        uint32_t rise = g_strobe_rise32, width = g_strobe_width;
        g_strobe_new = false;
        interrupts();
        in.strobe_rise_us = extend_us(rise, now64);
        in.strobe_width_us = width;
    }
    dshot_telemetry(in);
    g_rc.poll();
    if (g_rc.fresh) {
        in.feed_new = 1;
        in.feed_speed[0] = g_rc.speed[0];
        in.feed_speed[1] = g_rc.speed[1];
        g_rc.fresh = false;
    }
    g_servo.poll();
    if (g_servo.fresh) {
        in.tilt_new = 1;
        in.tilt_pos = g_servo.pos;
        g_servo.fresh = false;
    }
    in.beam_catch = digitalReadFast(pin::BEAM_CATCH) ? 1 : 0;      // the receiver idles low while it sees the IR
    in.beam_feed_exit = digitalReadFast(pin::BEAM_FEED_EXIT) ? 1 : 0;
#ifdef BENCH_NO_ESTOP
    in.estop = 0;                                // env arm_bench: no e-stop chain on the bench (never on a robot)
#else
    in.estop = digitalReadFast(pin::ESTOP) ? 1 : 0;                 // the chain's relay contact opens to 1
#endif
    // normally-closed switches to ground: closed (low) = clear; pressed or a broken wire (high, the pull-up) = hit.
    // The core ignores it without HAS_BUMPERS (the arm robot has none yet: todo.md)
    in.bumper = (digitalReadFast(pin::BUMPER_FRONT) || digitalReadFast(pin::BUMPER_REAR)) ? 1 : 0;
#if defined(V_BUS_INA3221)
    {
        uint32_t t32 = (uint32_t)t_us;
        g_ina.poll(t32);
        in.v_bus = g_ina.volts(0, t32);          // CH1, the battery; stale or absent: 0 V (the low-battery stop)
        in.i_bus = g_ina.amps(0, t32);
        in.v_12 = g_ina.volts(1, t32);           // CH2, the 12 V rail
        in.i_12 = g_ina.amps(1, t32);
        in.v_19 = g_ina.volts(2, t32);           // CH3, the 19 V rail (not energized yet)
        in.i_19 = g_ina.amps(2, t32);
    }
#elif defined(BENCH_V_BUS)
    in.v_bus = BENCH_V_BUS;                      // env arm_bench_*: no divider on A17, a fixed bench supply (not measured)
#else
    in.v_bus = analogRead(pin::V_BUS) * ADC_REF / 4095.0f * V_BUS_DIVIDER;
#endif
    in.rc_ok = crsf_poll(in) ? 1 : 0;
}

static void write_outputs(uint32_t tick) {
    const FwHwOutputs& out = g_out;
    uint64_t now64 = micros64();
    g_sync.arm(out.sync_next_us, now64, sync_isr);
    g_cam.arm(out.cam_next_us, now64, cam_isr);
#ifdef BENCH_CAN_TX_OFF
    const uint32_t n_can_tx = 0;                 // env arm_bench_can_listen: nothing sent on CAN1 (a diagnostic)
#else
    const uint32_t n_can_tx = out.n_can_tx;
#endif
    if (n_can_tx) can_tx_flush();                // (a frame still waiting goes now: never two ticks' frames held)
    for (uint32_t i = 0; i < n_can_tx && i < FW_CAN_MAX; ++i) {
        CAN_message_t& msg = g_tx_q[g_tx_n++];
        msg = CAN_message_t();
        msg.id = out.can_tx[i].id;
        msg.flags.extended = out.can_tx[i].ext ? 1 : 0;
        msg.len = out.can_tx[i].len;
        memcpy(msg.buf, out.can_tx[i].data, 8);
    }
    if (g_tx_n) {
        uint64_t t0 = micros64();
        g_tx_at = t0;                            // at once, unless its motor's clock is known
        int k = -1;
        if (CAN_PHASED && g_tx_n == 1)           // (the CubeMars build: one frame a command tick)
            for (int j = 0; j < fw::prm::N_WHEELS && j < fw::CanPhase::N; ++j)
                if (fw::prm::DM_IDS[j] == (g_tx_q[0].id & 0xFF)) k = j;
        uint64_t s = k >= 0 ? g_phase.next_start(k, t0) : 0;
        if (s) {
            uint64_t P = (uint64_t)g_phase.period(k);
            uint64_t t = s + (t0 / 200) % 2000;  // s >= t0, so t >= t0: bring it into [t0, t0 + P), before the next
            while (t >= t0 + P) t -= P;          // command's tick (AK_CMD_EVERY_TICKS = 2: one P later)
            g_tx_at = t;
        } else {
            can_tx_flush();
        }
    }
    dshot_write(out.fly_throttle, out.fly_brake != 0);
    // the slower buses at their own rates: the RoboClaw at 100 Hz (speeds) / 50 Hz (reads), the servo at 100 Hz
    switch (tick % 10) {
        case 0: g_rc.speed_cmd(0, out.feed_speed_cmd[0]); g_rc.speed_cmd(1, out.feed_speed_cmd[1]); break;
        case 3: g_rc.request_speed((tick / 10) % 2); break;
        case 5: g_servo.goal(out.tilt_cmd); break;
        case 7: if (tick % 20 == 7) g_servo.request_pos(); break;
        default: break;
    }
    if (out.buzzer) tone(pin::BUZZER, 2700, 50);
    digitalWriteFast(pin::LED, (out.led == fw::MODE_AUTO) ? ((tick / 250) & 1) : (out.led == fw::MODE_ESTOP));
}

void loop() {
    static uint64_t next = 0;
    static uint32_t tick = 0;
    static uint8_t buf[512];
    static uint8_t txb[4096];                    // Dec 2: 512; an SD log transfer streams ~1 kB a tick beside STATE
    if (Serial.available()) crumb(ST_USB_RX);    // (breadcrumbs only when something runs: a cache flush each)
    while (Serial.available()) {                 // the robot computer's bytes, as they come, stamped (the echo's t2)
        int n = Serial.readBytes((char*)buf, min((int)sizeof(buf), Serial.available()));
        g_fw.rx(buf, (size_t)n, micros64());
    }
    uint64_t now = micros64();
    if (g_tx_n && now >= g_tx_at) can_tx_flush();    // a CAN1 command, at its time on its motor's clock (can_phase.h)
    if (now < next) return;
    next = (next == 0 ? now : next) + 1000;      // 1 kHz, no drift
    const uint32_t t_work = micros();
    read_inputs(now);
    crumb(ST_TICK);
    g_fw.tick(g_in, g_out);                      // (the SD log's card writes run inside: one sector, never a wait)
    crumb(ST_OUTPUTS);
    write_outputs(tick++);
    crumb(ST_USB_TX);
    watchdog_feed();
    // take out only what USB has room for: the rest stays queued in the core (it used to be taken and dropped)
    int room = Serial.availableForWrite();
    size_t n = room > 0 ? g_fw.tx(txb, min((size_t)room, sizeof(txb))) : 0;
    if (n) Serial.write(txb, n);
    g_loop_us = micros() - t_work;               // this tick's work: the SD log's tick record (the next tick's inputs)
    crumb(ST_IDLE);
}
