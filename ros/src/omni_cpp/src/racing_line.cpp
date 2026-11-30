#include "omni_cpp/racing_line.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace omni {

namespace {

constexpr double kPiL = 3.14159265358979323846;
constexpr float kInf = 1e20f;

// Felzenszwalb & Huttenlocher's 1D squared distance transform of f (n samples, stride st) into d
void edt1(const float* f, float* d, int n, std::vector<int>& v, std::vector<float>& z) {
    v.assign(n, 0);
    z.assign(n + 1, 0.0f);
    int k = 0;
    v[0] = 0, z[0] = -kInf, z[1] = kInf;
    for (int q = 1; q < n; ++q) {
        float s;
        while (true) {
            int p = v[k];
            s = ((f[q] + float(q) * q) - (f[p] + float(p) * p)) / (2.0f * (q - p));
            if (s <= z[k] && k > 0) --k;
            else break;
        }
        if (s <= z[k]) {          // k == 0 and the new parabola wins everywhere
            v[0] = q, z[0] = -kInf, z[1] = kInf;
            continue;
        }
        ++k;
        v[k] = q, z[k] = s, z[k + 1] = kInf;
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[k + 1] < q) ++k;
        float dq = float(q - v[k]);
        d[q] = dq * dq + f[v[k]];
    }
}

double wrapl(double a) {
    double m = std::fmod(a + kPiL, 2.0 * kPiL);
    if (m < 0) m += 2.0 * kPiL;
    return m - kPiL;
}

}  // namespace

ClearGrid::ClearGrid(const std::vector<uint8_t>& occ, int w_, int h_, double res_, double ox_, double oy_)
    : w(w_), h(h_), res(res_), ox(ox_), oy(oy_) {
    if (w <= 0 || h <= 0 || (int)occ.size() != w * h) return;
    std::vector<float> g(w * h);
    for (int i = 0; i < w * h; ++i) g[i] = occ[i] ? 0.0f : kInf;
    std::vector<int> v;
    std::vector<float> z, col(std::max(w, h)), out(std::max(w, h));
    for (int x = 0; x < w; ++x) {                 // columns
        for (int y = 0; y < h; ++y) col[y] = g[y * w + x];
        edt1(col.data(), out.data(), h, v, z);
        for (int y = 0; y < h; ++y) g[y * w + x] = out[y];
    }
    for (int y = 0; y < h; ++y) {                 // rows
        edt1(&g[y * w], out.data(), w, v, z);
        std::copy(out.begin(), out.begin() + w, g.begin() + y * w);
    }
    d_.resize(w * h);
    for (int i = 0; i < w * h; ++i) d_[i] = g[i] >= kInf * 0.5f ? 1e3f : std::sqrt(g[i]) * float(res);
}

double ClearGrid::at(double x, double y) const {
    if (d_.empty()) return 0.0;
    double fx = (x - ox) / res - 0.5, fy = (y - oy) / res - 0.5;   // cell centres at integers
    int x0 = (int)std::floor(fx), y0 = (int)std::floor(fy);
    if (x0 < 0 || y0 < 0 || x0 + 1 >= w || y0 + 1 >= h) return 0.0;
    double u = fx - x0, t = fy - y0;
    const float* r0 = &d_[y0 * w + x0];
    const float* r1 = r0 + w;
    double d = (1 - t) * ((1 - u) * r0[0] + u * r0[1]) + t * ((1 - u) * r1[0] + u * r1[1]);
    return std::max(0.0, d - 0.5 * res);
}

double ClearGrid::free_along(double x, double y, double ux, double uy, double r, double max) const {
    // a circle already closer than r to something beside it (a jamb as it passes) is not stopped by it: the guard
    // counts only what lies ahead, so the radius shrinks to the clearance here
    double r_eff = std::min(r, at(x, y) - 0.01);
    if (r_eff <= 0.0) r_eff = 0.01;
    double s = 0.0;
    for (int it = 0; it < 400 && s < max; ++it) {
        double c = at(x + s * ux, y + s * uy) - r_eff;
        if (c <= 0.005) return s;
        s += std::max(c, 0.02);
    }
    return max;
}

double guard_speed(double free, const LineConfig& c) {
    double d = free - c.guard_buffer;
    if (d <= 0.0) return 0.0;
    double at = c.guard_decel * c.guard_latency;
    return -at + std::sqrt(at * at + 2.0 * c.guard_decel * d);
}

namespace {

struct Eval {
    const ClearGrid& g;
    const LineConfig& c;
    std::function<double(double, double)> zone;
    std::vector<P2> P;
    std::vector<double> vlim, v, ds;
    P2 dir0{0, 0};                // the robot's way now (unit), or zero at rest
    double v0 = 0;
    int k = 3;                    // points each side for a bend
    double guard_max;             // m: the free distance at which the guard no longer limits v_max

    Eval(const ClearGrid& g_, const LineConfig& c_) : g(g_), c(c_) {
        double at = c.guard_decel * c.guard_latency, vm = c.v_max + at;
        guard_max = c.guard_buffer + (vm * vm - at * at) / (2.0 * c.guard_decel) + 0.05;
    }

    P2 pt(int i) const {          // points before the start continue the robot's way
        if (i >= 0) return P[std::min(i, (int)P.size() - 1)];
        return {P[0].x + dir0.x * i * c.ds, P[0].y + dir0.y * i * c.ds};
    }

    double limit(int i) const {
        const int n = (int)P.size();
        P2 a = (dir0.x != 0 || dir0.y != 0) ? pt(i - k) : P[std::max(i - k, 0)];
        P2 b = P[i], cc = P[std::min(i + k, n - 1)];
        double vb = c.v_max;
        double l1 = std::hypot(b.x - a.x, b.y - a.y), l2 = std::hypot(cc.x - b.x, cc.y - b.y);
        if (l1 > 1e-6 && l2 > 1e-6) {
            double kap = std::fabs(wrapl(std::atan2(cc.y - b.y, cc.x - b.x) - std::atan2(b.y - a.y, b.x - a.x))) /
                         (0.5 * (l1 + l2));
            if (kap > 1e-3) vb = std::min(vb, std::sqrt(c.a_lat / kap));
        }
        // the way here: the chord through the neighbours (the start: the robot's way while it moves)
        // the way here: the chord over +-k points (what the robot tracks: a wiggle's own tangents don't count)
        bool moving = dir0.x != 0 || dir0.y != 0;
        P2 p = moving ? pt(i - k) : P[std::max(i - k, 0)];
        P2 q = P[std::min(i + k, n - 1)];
        double tx = q.x - p.x, ty = q.y - p.y, tn = std::hypot(tx, ty);
        double vg = c.v_max;
        if (tn > 1e-9)
            vg = std::max(c.guard_floor,
                          guard_speed(g.free_along(b.x, b.y, tx / tn, ty / tn, c.guard_radius, guard_max), c));
        double cl = g.at(b.x, b.y), vc = c.v_max;
        for (const auto& cap : c.clear_caps)
            if (cl < cap.first) vc = std::min(vc, cap.second);
        if (zone) {
            double z = zone(b.x, b.y);
            if (z > 0.0) vc = std::min(vc, z);
        }
        return std::max(0.05, std::min({vb, vg, vc}));
    }

    void limits(int i0, int i1) {
        const int n = (int)P.size();
        for (int i = std::max(i0, 0); i <= std::min(i1, n - 1); ++i) vlim[i] = limit(i);
        for (int i = std::max(i0 - 1, 0); i <= std::min(i1, n - 2); ++i)
            ds[i] = std::hypot(P[i + 1].x - P[i].x, P[i + 1].y - P[i].y);
    }

    double rough() const {        // the summed squared second differences (m^2)
        double r = 0.0;
        for (size_t i = 1; i + 1 < P.size(); ++i) {
            double ax = P[i - 1].x - 2.0 * P[i].x + P[i + 1].x, ay = P[i - 1].y - 2.0 * P[i].y + P[i + 1].y;
            r += ax * ax + ay * ay;
        }
        return r;
    }

    double cost() { return time() + c.smooth * rough(); }

    double time() {
        const int n = (int)P.size();
        v.assign(n, 0.0);
        v[0] = std::min(v0, vlim[0]);
        for (int i = 1; i < n; ++i) v[i] = std::min(vlim[i], std::sqrt(v[i - 1] * v[i - 1] + 2.0 * c.a_acc * ds[i - 1]));
        v[n - 1] = 0.0;
        for (int i = n - 2; i >= 0; --i) v[i] = std::min(v[i], std::sqrt(v[i + 1] * v[i + 1] + 2.0 * c.a_brake * ds[i]));
        double t = 0.0;
        for (int i = 0; i + 1 < n; ++i) t += 2.0 * ds[i] / std::max(v[i] + v[i + 1], 1e-3);
        return t;
    }

    void init(std::vector<P2> pts) {
        P = std::move(pts);
        vlim.assign(P.size(), c.v_max);
        ds.assign(P.size(), 0.0);
        limits(0, (int)P.size() - 1);
    }
};

std::vector<P2> resample(const std::vector<P2>& in, double ds) {
    std::vector<double> s(in.size(), 0.0);
    for (size_t i = 1; i < in.size(); ++i) s[i] = s[i - 1] + std::hypot(in[i].x - in[i - 1].x, in[i].y - in[i - 1].y);
    double L = s.back();
    int n = std::max(2, (int)std::ceil(L / ds) + 1);
    std::vector<P2> out;
    out.reserve(n);
    size_t j = 1;
    for (int i = 0; i < n; ++i) {
        double si = L * i / (n - 1);
        while (j + 1 < in.size() && s[j] < si) ++j;
        double seg = s[j] - s[j - 1], u = seg > 1e-12 ? std::clamp((si - s[j - 1]) / seg, 0.0, 1.0) : 0.0;
        out.push_back({in[j - 1].x + u * (in[j].x - in[j - 1].x), in[j - 1].y + u * (in[j].y - in[j - 1].y)});
    }
    return out;
}

}  // namespace

Line racing_line(const std::vector<P2>& plan, P2 vel0, const ClearGrid& grid, const LineConfig& cfg,
                 const std::function<double(double, double)>& zone) {
    using clk = std::chrono::steady_clock;
    const auto t_start = clk::now();
    Line out;
    if (plan.size() < 2) {
        out.pts = plan;
        out.vlim.assign(plan.size(), cfg.v_max);
        out.v.assign(plan.size(), 0.0);
        return out;
    }
    std::vector<P2> raw = resample(plan, cfg.ds);
    const int n = (int)raw.size();
    Eval e(grid, cfg);
    e.zone = zone;
    e.k = std::max(1, (int)std::lround(cfg.curve_span / cfg.ds));
    double sp = std::hypot(vel0.x, vel0.y);
    e.v0 = sp;
    if (sp > 0.1) e.dir0 = {vel0.x / sp, vel0.y / sp};
    e.init(raw);
    out.time_plan = e.time();
    if (n < 4 || grid.empty()) {
        out.pts = e.P, out.vlim = e.vlim, out.v = e.v, out.time = out.time_plan;
        return out;
    }
    // the reference: the plan smoothed (the grid's staircase out), never into less clearance than the clear_min
    std::vector<P2> ref = raw;
    std::vector<double> c0(n);
    for (int i = 0; i < n; ++i) c0[i] = grid.at(raw[i].x, raw[i].y);
    for (int it = 0; it < 30; ++it)
        for (int i = 1; i + 1 < n; ++i) {
            P2 m{0.5 * (ref[i - 1].x + ref[i + 1].x), 0.5 * (ref[i - 1].y + ref[i + 1].y)};
            P2 q{ref[i].x + 0.5 * (m.x - ref[i].x), ref[i].y + 0.5 * (m.y - ref[i].y)};
            if (grid.at(q.x, q.y) >= std::min(cfg.clear_min, c0[i]) - 1e-3) ref[i] = q;
        }
    // each point's normal and how far it may move along it
    std::vector<P2> nrm(n);
    std::vector<double> lo(n, 0.0), hi(n, 0.0), off(n, 0.0);
    for (int i = 0; i < n; ++i) {
        P2 a = ref[std::max(i - 1, 0)], b = ref[std::min(i + 1, n - 1)];
        double tx = b.x - a.x, ty = b.y - a.y, tn = std::hypot(tx, ty);
        nrm[i] = tn > 1e-9 ? P2{-ty / tn, tx / tn} : P2{0, 0};
        if (i == 0 || i == n - 1) continue;
        // a passage narrower than 2 x clear_min (a doorway): the point pinned to its middle, the most clearance across
        // it (Nov 27: the line 0.1 m off a 24 in door's middle put the robot's side inside the guard's margin of the
        // jamb; the guard held it 40 s). Only within the passage: each way up to the first crest of clearance (it
        // falling 2 cm under the best so far: past the middle) and at most 2 x clear_min. Searching on to max_shift
        // for any higher clearance pinned points across chair legs and the unknown edge at a frontier, neighbours to
        // either side, and the line zig-zagged 0.6-1.2 m; the follower ran a 0.6 m limit cycle on it for 45 s
        // between the dining room and the kitchen (Nov 28, home Fast Explore ex12). And only in a passage: the
        // clearance falling again both ways within the search (beside a single wall or a frontier's unknown edge it
        // only rises: no middle to pin to)
        {
            const double c_here = grid.at(ref[i].x, ref[i].y);
            double best_o = 0.0, best_c = c_here;
            int closed = 0;
            for (int sg = -1; sg <= 1; sg += 2) {
                double side_c = c_here;
                for (double o = sg * 0.02; std::fabs(o) <= 2.0 * cfg.clear_min; o += sg * 0.02) {
                    double c = grid.at(ref[i].x + o * nrm[i].x, ref[i].y + o * nrm[i].y);
                    if (c < 0.05 || c < side_c - 0.02) {          // the passage's side, or past its middle
                        ++closed;
                        break;
                    }
                    if (c > side_c) side_c = c;
                    if (c > best_c) best_c = c, best_o = o;
                }
            }
            // a point under 0.15 m from anything is no doorway the robot drives through (Nav2 doesn't inflate unknown
            // space: a frontier goal's last points lie against it), and a pin that would leave the line (over 1.5 x ds
            // from the point before) is no passage's middle: those last points, pinned one by one, hooked the line
            // back 0.27 m (ex12's map at 57 s)
            P2 q{ref[i].x + best_o * nrm[i].x, ref[i].y + best_o * nrm[i].y};
            if (closed == 2 && best_c < cfg.clear_min && c_here >= 0.15 &&
                std::hypot(q.x - ref[i - 1].x, q.y - ref[i - 1].y) <= 1.5 * cfg.ds) {
                ref[i] = q;
                lo[i] = hi[i] = 0.0;
                continue;
            }
        }
        double need = std::min(cfg.clear_min, grid.at(ref[i].x, ref[i].y)) - 1e-3;
        for (int sg = -1; sg <= 1; sg += 2) {
            double o = 0.0;
            while (std::fabs(o) < cfg.max_shift) {
                double o2 = o + sg * 0.02;
                if (grid.at(ref[i].x + o2 * nrm[i].x, ref[i].y + o2 * nrm[i].y) < need) break;
                o = o2;
            }
            (sg < 0 ? lo[i] : hi[i]) = o;
        }
    }
    e.init(ref);
    double T = e.cost();
    // smooth bumps of points along their normals, kept when the time drops
    const int k = e.k;
    std::vector<double> bump;
    std::vector<P2> keepP;
    std::vector<double> keepV, keepDs, keepO;
    bool out_of_time = false;
    for (int sigma : {8, 4, 2}) {
        int half = 3 * sigma;
        bump.resize(2 * half + 1);
        for (int j = -half; j <= half; ++j) bump[j + half] = std::exp(-0.5 * double(j * j) / double(sigma * sigma));
        for (double step : {0.16, 0.08, 0.04, 0.02}) {
            for (int sweep = 0; sweep < 4; ++sweep) {
                bool improved = false;
                for (int ctr = 1; ctr + 1 < n; ctr += std::max(1, sigma / 2)) {
                    for (int sg = -1; sg <= 1; sg += 2) {
                        int a = std::max(1, ctr - half), b = std::min(n - 2, ctr + half);
                        keepO.assign(off.begin() + a, off.begin() + b + 1);
                        keepP.assign(e.P.begin() + a, e.P.begin() + b + 1);
                        bool moved = false;
                        for (int i = a; i <= b; ++i) {
                            double o = std::clamp(off[i] + sg * step * bump[i - ctr + half], lo[i], hi[i]);
                            if (std::fabs(o - off[i]) > 1e-6) moved = true;
                            off[i] = o;
                            e.P[i] = {ref[i].x + o * nrm[i].x, ref[i].y + o * nrm[i].y};
                        }
                        if (!moved) continue;
                        int la = std::max(0, a - k - 1), lb = std::min(n - 1, b + k + 1);
                        keepV.assign(e.vlim.begin() + la, e.vlim.begin() + lb + 1);
                        keepDs.assign(e.ds.begin() + std::max(la - 1, 0), e.ds.begin() + lb + 1);
                        e.limits(la, lb);
                        double T2 = e.cost();
                        if (T2 < T - 1e-5) {
                            T = T2, improved = true, ++out.moves;
                        } else {
                            std::copy(keepO.begin(), keepO.end(), off.begin() + a);
                            std::copy(keepP.begin(), keepP.end(), e.P.begin() + a);
                            std::copy(keepV.begin(), keepV.end(), e.vlim.begin() + la);
                            std::copy(keepDs.begin(), keepDs.end(), e.ds.begin() + std::max(la - 1, 0));
                        }
                    }
                    double ms = std::chrono::duration<double, std::milli>(clk::now() - t_start).count();
                    if (ms > cfg.budget_ms) {
                        out_of_time = true;
                        break;
                    }
                }
                if (!improved || out_of_time) break;
            }
            if (out_of_time) break;
        }
        if (out_of_time) break;
    }
    // a line that folds back on itself or jumps (a step over 2.5 x ds, or a turn over 100 degrees between steps) is
    // never driven: the plan itself instead (the follower tracks a line by its nearest point; a fold sends it back)
    bool folded = false;
    for (int i = 1; i < n && !folded; ++i) {
        double ax = e.P[i].x - e.P[i - 1].x, ay = e.P[i].y - e.P[i - 1].y;
        if (std::hypot(ax, ay) > 2.5 * cfg.ds) folded = true;
        if (i + 1 < n) {
            double bx = e.P[i + 1].x - e.P[i].x, by = e.P[i + 1].y - e.P[i].y;
            double la = std::hypot(ax, ay), lb = std::hypot(bx, by);
            if (la > 1e-6 && lb > 1e-6 && (ax * bx + ay * by) / (la * lb) < std::cos(100.0 * kPiL / 180.0)) folded = true;
        }
    }
    if (folded) {
        e.init(raw);
        out.folded = true;
    }
    out.time = e.time();
    out.pts = e.P, out.vlim = e.vlim, out.v = e.v;
    return out;
}

}  // namespace omni
