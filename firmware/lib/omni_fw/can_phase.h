#pragma once
// Each AK40-10's broadcast schedule, so the Teensy can time a motor's command on that motor's own clock (Dec 1).
//
// The motors broadcast their status at 500 Hz on their own clocks. Commanded on the Teensy's tick (sent at once), a
// motor at rest sometimes stopped broadcasting for 50 ms to 1.2 s; with the Teensy sending nothing it never did
// (components/ak40-10 README). Sending each command a set delay after its own motor's broadcast, the delay sliding
// 5 us a second through the 2 ms cycle (main.cpp), gave no silence in 22 min at rest and 5-10 min driving. Why that
// works is not established; planning commands into the bus's quiet gaps on the same predictions made it worse.
// No Arduino: the Teensy's main.cpp feeds it the status frames' stamps and asks for the next broadcast.
#include <stdint.h>

namespace fw {

class CanPhase {
public:
    static constexpr int N = 4;
    static constexpr float P_NOM_US = 2000.0f;      // the AK40-10s' 500 Hz broadcast
    static constexpr int64_t STALE_US = 20000;      // a motor not heard for this long has no schedule

    // motor k's status frame started at t_start (MCU us), in time order per motor
    void heard(int k, uint64_t t_start) {
        if (k < 0 || k >= N) return;
        if (period_[k] <= 0.0f) period_[k] = P_NOM_US;
        if (start_[k] && t_start > start_[k]) {
            // where its schedule says this frame was due: a frame that lost arbitration starts late (never early) and
            // the next is back on schedule, so the schedule follows a late stamp slowly and an early one at once
            float d = (float)(t_start - start_[k]);
            int n = (int)(d / period_[k] + 0.5f);
            if (n >= 1 && n <= 8) {
                float err = d - (float)n * period_[k];
                if (err > -0.25f * P_NOM_US && err < 0.25f * P_NOM_US) {
                    float shift = err < 0.0f ? err : err * 0.1f;
                    start_[k] += (uint64_t)((int64_t)((float)n * period_[k] + shift));
                    period_[k] += err * 0.02f / (float)n;
                    if (period_[k] < 0.95f * P_NOM_US) period_[k] = 0.95f * P_NOM_US;
                    if (period_[k] > 1.05f * P_NOM_US) period_[k] = 1.05f * P_NOM_US;
                    t_heard_[k] = t_start;
                    return;
                }
            }
        }
        start_[k] = t_start;                            // the first, or off its schedule: start again from it
        t_heard_[k] = t_start;
    }

    float period(int k) const { return (k >= 0 && k < N) ? period_[k] : 0.0f; }

    // motor k's next broadcast due to start at or after t (0: not heard recently)
    uint64_t next_start(int k, uint64_t t) const {
        if (k < 0 || k >= N || !start_[k] || (int64_t)(t - t_heard_[k]) > STALE_US) return 0;
        if (t <= start_[k]) return start_[k];
        float d = (float)(t - start_[k]);
        float n = (float)(int)(d / period_[k]) + 1.0f;
        return start_[k] + (uint64_t)(n * period_[k]);
    }

private:
    uint64_t start_[N]{};       // each motor's schedule: when its last status frame was due to start (0: none yet)
    uint64_t t_heard_[N]{};     // when its last frame started
    float period_[N]{};         // its broadcast period, us (0: not yet estimated)
};

}  // namespace fw
