// Host check of lib/omni_fw/can_phase.h (Dec 1). From firmware/, with PlatformIO's MinGW (Git Bash):
//   export PATH="$USERPROFILE/.platformio/packages/toolchain-gccmingw32/bin:$PATH"     (its DLLs, to run it too)
//   g++ -std=gnu++17 -O2 -I lib/omni_fw sil/test_can_phase.cpp -o "$TEMP/t.exe" && "$TEMP/t.exe"
// Four motors broadcasting at 500 Hz +- 50 ppm from random phases, stamps with a few us of jitter and 5 % of frames
// late by up to 300 us (lost arbitration); every 2 ms each motor's next broadcast is predicted and compared with the
// real one. Exits 1 if any prediction is off by a frame's length (150 us) once the schedules have settled. Dec 1: mean
// 6 us, worst 109 us (about 1 % over 40 us, all late, just after late frames: the next on-time frame corrects it).
#include <cmath>
#include <cstdio>
#include <random>
#include "can_phase.h"

int main() {
    std::mt19937 rng(1);
    std::uniform_real_distribution<double> U(0, 1);
    double worst = 0, sum = 0;
    long n = 0;
    for (int trial = 0; trial < 200; ++trial) {
        double P[4], next[4];
        for (int k = 0; k < 4; ++k) {
            P[k] = 2000.0 * (1 + (U(rng) - 0.5) * 1e-4);
            next[k] = 1000 + U(rng) * 2000.0;
        }
        fw::CanPhase g;
        for (uint64_t now = 1000; now < 400000; now += 1000) {
            for (int k = 0; k < 4; ++k)
                while (next[k] + 150 <= now) {          // heard once the frame is over
                    double st = next[k] + (U(rng) - 0.5) * 6 + (U(rng) < 0.05 ? U(rng) * 300 : 0);
                    g.heard(k, (uint64_t)st);
                    next[k] += P[k];
                }
            if (now < 20000 || (now / 1000) % 2) continue;
            for (int k = 0; k < 4; ++k) {
                double real = next[k];                  // the first real broadcast starting at or after now
                while (real - P[k] >= now) real -= P[k];
                if (real < now) real += P[k];
                double pred = (double)g.next_start(k, now);
                double e = std::fabs(pred - real);
                if (e > P[k] / 2) e = std::fabs(e - P[k]); // (one starting within the error of now: either one)
                worst = std::max(worst, e);
                sum += e;
                ++n;
            }
        }
    }
    std::printf("predictions %ld, mean error %.1f us, worst %.1f us\n", n, sum / n, worst);
    return worst > 150 ? 1 : 0;
}
