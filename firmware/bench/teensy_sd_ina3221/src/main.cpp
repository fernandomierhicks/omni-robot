// Teensy 4.1 bring-up: the built-in microSD and an INA3221 on Wire (SDA 18, SCL 19, 3V3). Prints on USB serial.
// 's' reruns the SD test; 'i' rescans I2C. Not robot firmware.
#include <Arduino.h>
#include <SdFat.h>
#include <Wire.h>

static SdFs sd;
static const uint8_t INA_ADDRS[] = {0x40, 0x41, 0x42, 0x43};
static int ina_addr = -1;

static bool rd16(uint8_t addr, uint8_t reg, uint16_t& v) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)addr, 2) != 2) return false;
    v = (uint16_t)(Wire.read() << 8);
    v |= Wire.read();
    return true;
}

static void i2c_scan() {
    Serial.println("--- I2C scan (Wire: SDA 18, SCL 19)");
    int n = 0;
    ina_addr = -1;
    for (uint8_t a = 1; a < 127; ++a) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) {
            Serial.printf("  device at 0x%02X\n", a);
            ++n;
            uint16_t man = 0, die = 0;
            if (rd16(a, 0xFE, man) && rd16(a, 0xFF, die))
                Serial.printf("    reg FE=0x%04X FF=0x%04X%s\n", man, die,
                              (man == 0x5449 && die == 0x3220) ? "  <- INA3221 (TI, die 0x3220)" : "");
            if (man == 0x5449 && die == 0x3220 && ina_addr < 0) ina_addr = a;
        }
    }
    if (n == 0) Serial.println("  NO I2C devices answered (check wiring, VS=3V3, GND, SDA/SCL not swapped)");
    if (ina_addr < 0) Serial.println("  INA3221 not found");
    else Serial.printf("  INA3221 at 0x%02X\n", ina_addr);
}

static void sd_test() {
    Serial.println("--- SD test (SdFat, SDIO FIFO)");
    if (!sd.begin(SdioConfig(FIFO_SDIO))) {
        Serial.printf("  sd.begin FAILED (errorCode 0x%02X data 0x%02X) -- no card, bad card or unsupported format\n",
                      sd.sdErrorCode(), sd.sdErrorData());
        return;
    }
    SdCard* c = sd.card();
    uint32_t sectors = c->sectorCount();
    Serial.printf("  card type %d (1=SD1 2=SD2 3=SDHC/SDXC), %.2f GB, fs: %s, vol free %.2f GB\n", c->type(),
                  sectors * 512.0 / 1e9, sd.fatType() == FAT_TYPE_EXFAT ? "exFAT" : (sd.fatType() == FAT_TYPE_FAT32 ? "FAT32" : "FAT16"),
                  sd.freeClusterCount() * (double)sd.bytesPerCluster() / 1e9);
    cid_t cid;
    if (c->readCID(&cid))
        Serial.printf("  CID: mfr 0x%02X, oem %c%c, product %c%c%c%c%c, rev %d.%d, serial 0x%08lX\n", cid.mid, cid.oid[0], cid.oid[1],
                      cid.pnm[0], cid.pnm[1], cid.pnm[2], cid.pnm[3], cid.pnm[4], cid.prv_n, cid.prv_m,
                      (unsigned long)cid.psn);

    static uint8_t buf[16384];
    const uint32_t total = 4u << 20;
    FsFile f;
    if (!f.open("BRINGUP.BIN", O_RDWR | O_CREAT | O_TRUNC)) { Serial.println("  create FAILED"); return; }
    uint32_t t0 = micros(), worst = 0;
    bool ok = true;
    for (uint32_t off = 0; off < total && ok; off += sizeof buf) {
        for (uint32_t i = 0; i < sizeof buf; ++i) buf[i] = (uint8_t)((off + i) * 31u + (off >> 14));
        uint32_t a = micros();
        ok = f.write(buf, sizeof buf) == sizeof buf;
        uint32_t d = micros() - a;
        if (d > worst) worst = d;
    }
    ok = f.sync() && ok;
    uint32_t wt = micros() - t0;
    Serial.printf("  write 4 MiB: %s, %.0f kB/s, worst 16 kB write %.1f ms\n", ok ? "ok" : "FAILED", total / 1e3 / (wt / 1e6), worst / 1e3);
    f.rewind();
    uint32_t bad = 0, r0 = micros();
    for (uint32_t off = 0; off < total; off += sizeof buf) {
        if (f.read(buf, sizeof buf) != (int)sizeof buf) { bad = 0xFFFFFFFF; break; }
        for (uint32_t i = 0; i < sizeof buf; ++i)
            if (buf[i] != (uint8_t)((off + i) * 31u + (off >> 14))) ++bad;
    }
    uint32_t rt = micros() - r0;
    f.close();
    sd.remove("BRINGUP.BIN");
    if (bad == 0) Serial.printf("  read back 4 MiB: VERIFIED, %.0f kB/s (includes the compare)\n", total / 1e3 / (rt / 1e6));
    else Serial.printf("  read back: MISMATCH (%lu bad bytes)\n", (unsigned long)bad);
    Serial.println(ok && bad == 0 ? "  SD: PASS" : "  SD: FAIL");
}

void setup() {
    Serial.begin(115200);
    uint32_t t = millis();
    while (!Serial && millis() - t < 15000) {}
    delay(200);
    Serial.println("=== Teensy 4.1 bring-up: SD + INA3221");
    Wire.begin();
    Wire.setClock(400000);
    i2c_scan();
    sd_test();
}

void loop() {
    while (Serial.available()) {
        char ch = Serial.read();
        if (ch == 's') sd_test();
        if (ch == 'i') i2c_scan();
    }
    static uint32_t last;
    if (millis() - last < 1000) return;
    last = millis();
    if (ina_addr < 0) { Serial.println("ina3221: not found ('i' rescans)"); return; }
    // shunt LSB 40 uV, bus LSB 8 mV, both signed and left-justified (bits 15:3)
    Serial.printf("ina3221 0x%02X:", ina_addr);
    for (int ch = 0; ch < 3; ++ch) {
        uint16_t sh = 0, bus = 0;
        if (!rd16(ina_addr, 1 + 2 * ch, sh) || !rd16(ina_addr, 2 + 2 * ch, bus)) { Serial.print("  read error"); continue; }
        float v = ((int16_t)bus >> 3) * 0.008f;
        float mv = ((int16_t)sh >> 3) * 0.04f;
        Serial.printf("  CH%d bus %.3f V shunt %.2f mV", ch + 1, v, mv);
    }
    Serial.println();
}
