// The C++ cores driven by text lines on stdin, for test_cores.py: it runs the same inputs through the Python cores
// and compares. One core per run (the first argument); one command per line; numbers printed with %.17g.
//
//   clock   cfg <echo_window_s> <pulse_window_s> <period_s> <edge_latency_ns> <refit_s> | echo <t1> <t2> <t3> <t4>
//           | pulse <seq> <t_us> | edge <t_ns> | host <t_mcu_us> | mcu <t_host_s> | status
//   link    feed <hex> <t_ns> | cmd <t_ns> <18 Request fields> | stats
//   mux     init <mode> <kid> | set <mode> <kid 0/1, -1: keep> | arm <0/1> | fire <seq>
//           | req <n | t vx vy wz | h tilt rpm seq | p vx vy wz>
//   heading cfg <mode> <spin_rate> <turn_max> <lead> <period> | odom <t> <x> <y> <yaw> <wz> | plan <t> <length> [<goal_yaw>|none] | path <n> <x y>... |
//           edges <n> (<ax> <ay> <bx> <by> <height>) x n
//           | cmd <t> <vx> <vy> <wz> | step <t>
//   scan    floor <n> <tan_tilt> <azimuth> <height> <roll> <pitch> <margin> + a line of angles + a line of ranges
//           | deskew <n> <lx> <ly> <t_ref> <angle_min> <inc> <n_key> <n_out> <vx> <vy> <w> <x0> <y0> <yaw0>
//             + lines of angles, ranges, times (the robot moves at a constant twist from (x0, y0, yaw0))
//           | sclock <latency> | upd <stamp> <scan_time>
//   catch   (the catch cores, design.md 4.9) config <robot_v11.json> first, then
//           rim|exit <tilt> | speed|elev <v> <tilt> | tiltfor <v> <el> | accel <kid> | top <ux> <uy> <yaw> <kid>
//           | cross <p3> <v3> <z> | apex <p3> <v3> | release <p3> <v3> <z> | launch <exit3> <ux> <uy> <el> <target3>
//           | zone <hx> <hy> <robot_r> <margin> <cx> <cy> <n> <x y r>... | choose <p0 2> <v0 2> <pc 2> <T> <a> <vmax>
//             <coast> <a_ball> <moving> | pyfloat <v> | round <v> <nd>
//   detect  sparse <w> <h> + a line of ball indices + a line of clutter indices | rgb <w> <h> <bgr> + a hex line
//           | detect [<pu> <pv> <pr>] | cands <n>
//   percep  config <path> | area <cx> <cy> <hx> <hy> | pose <t> <x> <y> <yaw> <roll> <pitch>
//           | frame <t> <has_left> <has_right> + per frame present: "<w> <h>", ball indices, clutter indices
//   game    config <path> | param <name> <value> | new | rv <t> <x> <y> <yaw> <vbx> <vby> <wz> <vcx> <vcy> <tilt>
//           <tilt_cmd> <fly0> <fly1> <fly_target> <fly_ready> <ball_held> | track <t> <n> <ready> <x 6> <P 36>
//           | notrack | step <t>
//   lidar   cfg <ans_type> <period_s> <baud> <latency_s> <bins> <print samples 0/1> <print anchors 0/1>
//           | feed <t> <hex> (samples "s", anchors "a", turns "turn" + "r" ranges) | stats
//   arm     cfg <robot_arm.json> | fk|tool|toolout <q 6> | quat <16> | pkt|spkt <id> <code> <hex> | feed <hex>
//           | sm|fsm <v> <bit> | cal <id> <drive> <min> <max> | rad <ticks> | ticks <rad> | nominal <id> <lo> <hi>
//           | bus ping|write|read|goals ... | play <kind> <n> + a line of times and a line of n x 6 | sample <t>
//   mux     ... | catch <18 numbers: drive tx ty tyaw v_end t_brake coast a_brake tilt t_tilt tilt_after fly fire>
//   guard   cfg <radius> <buffer> <decel> <latency> <touch> <self_margin> [slide 0|1 [fan_time [clearance]]] | pts <n> + a line of x y pairs
//           | scan <angle_min> <inc> <rmin> <rmax> <max_gap> <full> + a line of ranges (nan = none): the points become
//           the guard's (prints the count and how many were filled) | free <ux> <uy> | speed <free> | limitm <vx> <vy> <wz> <mvx> <mvy>
//           | limit <vx> <vy> <wz> (prints vx vy wz limit free limited) | safe <vx> <vy> <wz> (prints 1 if within the law)
//           | brakes <scale> <max> <n> + n dirs + n vals (Dec 2: the braking table) | decel <ux> <uy> (prints it)
//   line    grid <w> <h> <res> <ox> <oy> + a line of w x h 0/1 (row 0 = y lowest) | at <x> <y> | free <x> <y> <ux> <uy> <r>
//           <max> | cfg <v_max> <a_acc> <a_brake> <a_lat> <clear_min> <max_shift> <guard_radius> <guard_buffer>
//           <budget_ms> [smooth [guard_floor]] | gspeed <free> | plan <vx0> <vy0> + a line of x y pairs (prints time time_plan n moves folded, then
//           lines: x y pairs, vlim, v) | follow <goal_yaw> (the last plan's line into the follower) | step <x> <y>
//           <yaw> (prints vx vy speed) | facc <a_acc> <period> (the follower's rise limit)
//   traction cfg <enable> <slip> <shortfall> <min_accel> <persist> <cut> <a_min> <hold> <recover> <a_free> <tau> <lag>
//           [<margin> [<leak> <grip_tau>]]
//           | mount <x> <y> <qx> <qy> <qz> <qw> | state <t> <vcx> <vcy> <yaw> <slip> <driving 0/1>
//           | imu <t> <qw> <qx> <qy> <qz> <gx> <gy> <gz> <ax> <ay> <az> | for <vx> <vy> <a_cap_req> (prints the a_cap)
//           | st (prints cap active events a_cmd a_meas shortfall imu slip). Every print is flushed (a study drives it
//           line by line)
//   blackbox cfg <ring_bytes> <pre_s> <flush_ms> | push <t_ns> <dir> <hex|-> (prints 1 taken, 0 dropped) | mark <t_ns> <text>
//           | burst <n> <len> <t0_ns> <dt_ns> (prints taken dropped max_push_ns) | start <path> <max_s> <t_ros_ns>
//           | stop | sync | sleep <ms> | stall | unstall (the writer blocks before its next file write: a stuck disk)
//           | waitstall (until it is blocked there)
//           | status (prints on enabled bytes records dropped dropped_bytes pushed ring_peak "error")
//   sdfetch (sd_fetch.hpp, mcu_link's side of the MCU's SD logger) start <now> <name> <dir> <max_ms> | stop <now>
//           | job <name> <dir> <index> <part> | info <now> <hex LogInfoBody> | data <now> <hex LogDataHead + bytes>
//           | mode <McuMode> | poll <now> (prints the LOG_CMD bodies to send, hex, space separated, or -)
//           | newjobs (prints each new job's path, then "end") | done (prints "<ok> <path> <bytes> <crc32> <note>" for
//           each finished job, then "end") | status (prints logger fetching held total jobs rec_wanted done_ok
//           done_failed). Every print is flushed (the test drives it line by line beside the SIL firmware)
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <memory>

#include "omni_cpp/arm_kin.hpp"
#include "omni_cpp/arm_motion.hpp"
#include "omni_cpp/blackbox.hpp"
#include "omni_cpp/clock_sync.hpp"
#include "omni_cpp/feetech.hpp"
#include "omni_cpp/detector.hpp"
#include "omni_cpp/drive_guard.hpp"
#include "omni_cpp/game.hpp"
#include "omni_cpp/heading.hpp"
#include "omni_cpp/host_link.hpp"
#include "omni_cpp/intercept.hpp"
#include "omni_cpp/mode_mux.hpp"
#include "omni_cpp/perception.hpp"
#include "omni_cpp/racing_line.hpp"
#include "omni_cpp/rplidar.hpp"
#include "omni_cpp/scan.hpp"
#include "omni_cpp/sd_fetch.hpp"
#include "omni_cpp/traction.hpp"

using namespace omni;

static void num(double v) { std::printf("%.17g", v); }
static void nums(std::initializer_list<double> v) {
    bool first = true;
    for (double x : v) std::printf(first ? "%.17g" : " %.17g", x), first = false;
    std::printf("\n");
}

static std::string rest_of(std::istringstream& is) {
    std::string s;
    std::getline(is >> std::ws, s);
    return s;
}

static std::vector<double> read_line_nums() {
    std::string line;
    std::getline(std::cin, line);
    std::istringstream is(line);
    std::vector<double> v;
    std::string tok;
    while (is >> tok) v.push_back(std::strtod(tok.c_str(), nullptr));
    return v;
}

static std::vector<int64_t> read_line_ints() {
    std::vector<int64_t> v;
    for (double d : read_line_nums()) v.push_back((int64_t)d);
    return v;
}

static std::vector<uint8_t> read_line_hex() {
    std::string line;
    std::getline(std::cin, line);
    std::vector<uint8_t> b;
    for (size_t i = 0; i + 1 < line.size(); i += 2) b.push_back((uint8_t)std::stoi(line.substr(i, 2), nullptr, 16));
    return b;
}

static void print_blob(const char* tag, const DetBlob& d) {
    std::printf("%s ", tag);
    nums({d.u, d.v, d.b, (double)d.n});
}

// the catch cores' state across lines
struct CatchCheck {
    std::unique_ptr<RobotConfig> robot;
    std::unique_ptr<Perception> perc;
    GameParams gp;
    std::unique_ptr<CatchBehavior> game;
    RobotView rv;
    std::unique_ptr<TrackView> track;
    SafetyZone zone;
    Detector det;
    std::unique_ptr<Frame> frame;
    std::vector<uint8_t> rgb;
    std::vector<std::string> logs;
};

static std::unique_ptr<SparseFrame> read_sparse(int w, int h) {
    auto ball = read_line_ints(), clutter = read_line_ints();
    return std::make_unique<SparseFrame>(w, h, ball, clutter);
}

static void game_param(GameParams& p, const std::string& k, std::istringstream& is) {
    double v;
    std::string s;
    if (k == "return_to" || k == "catch_mode") {
        is >> s;
        (k == "return_to" ? p.return_to : p.catch_mode) = s;
        return;
    }
    is >> v;
    if (k == "thrower") p.thrower[0] = v, is >> p.thrower[1];
    else if (k == "home") p.home[0] = v, is >> p.home[1];
    else if (k == "arena_center") p.arena_center[0] = v, is >> p.arena_center[1];
    else if (k == "arena_half") p.arena_half[0] = v, is >> p.arena_half[1];
    else if (k == "return_throws") p.return_throws = v != 0;
    else if (k == "kid") p.kid = v != 0;
    else if (k == "gate") p.gate = v != 0;
    else if (k == "ceiling") p.ceiling = v;
    else if (k == "learn_thrower") p.learn_thrower = v != 0;
    else throw std::runtime_error("game param " + k);
}

static void run_catch(CatchCheck& c, const std::string& core, const std::string& op, std::istringstream& is) {
    if (op == "config") {
        c.robot = std::make_unique<RobotConfig>(rest_of(is));
        if (core == "percep") c.perc = std::make_unique<Perception>(*c.robot);
        return;
    }
    static const RobotConfig none;                     // the detector needs no robot
    const RobotConfig& R = c.robot ? *c.robot : none;
    BallFlight fl(R.ball_mass, R.ball_radius, R.ball_cd, R.air_density, R.air_viscosity);
    auto v3 = [&]() {
        V3 v;
        is >> v[0] >> v[1] >> v[2];
        return v;
    };
    if (core == "catch") {
        double a, b, d;
        if (op == "rim" || op == "exit") {
            is >> a;
            auto r = op == "rim" ? R.rim_center(a) : R.exit_point(a);
            nums({r[0], r[1]});
        } else if (op == "speed" || op == "elev" || op == "tiltfor") {
            is >> a >> b;
            nums({op == "speed" ? R.speed_for(a, b) : op == "elev" ? R.elevation_at(a, b) : R.tilt_for(a, b)});
        } else if (op == "accel") {
            is >> a;
            nums({R.plan_accel(a != 0)});
        } else if (op == "top") {
            double y;
            is >> a >> b >> y >> d;
            nums({R.top_speed(a, b, y, d != 0)});
        } else if (op == "cross") {
            V3 p = v3(), v = v3();
            is >> d;
            auto h = fl.crossing_state(p, v, d);
            if (!h) std::printf("none\n");
            else nums({h->pos[0], h->pos[1], h->pos[2], h->vel[0], h->vel[1], h->vel[2], h->t});
        } else if (op == "apex") {
            V3 p = v3(), v = v3();
            nums({fl.apex(p, v)});
        } else if (op == "release") {
            V3 p = v3(), v = v3();
            is >> d;
            auto r = fl.release_point(p, v, d);
            if (!r) std::printf("none\n");
            else nums({r->first[0], r->first[1], r->first[2], r->second});
        } else if (op == "launch") {
            V3 e = v3();
            double ux, uy, el;
            is >> ux >> uy >> el;
            V3 t = v3();
            nums({fl.solve_launch_speed(e, ux, uy, el, t)});
        } else if (op == "zone") {
            int n;
            c.zone = SafetyZone();
            is >> c.zone.half_x >> c.zone.half_y >> c.zone.robot_radius >> c.zone.margin >> c.zone.cx >> c.zone.cy >> n;
            for (int i = 0; i < n; ++i) {
                Person p;
                is >> p.x >> p.y >> p.r;
                c.zone.people.push_back(p);
            }
        } else if (op == "choose") {
            double p0[2], v0[2], pc[2], T, acc, vmax, coast, ab, mv;
            is >> p0[0] >> p0[1] >> v0[0] >> v0[1] >> pc[0] >> pc[1] >> T >> acc >> vmax >> coast >> ab >> mv;
            auto ch = choose_intercept(p0, v0, pc, T, acc, vmax, c.zone, coast, ab, mv != 0);
            nums({ch.v_f, ch.dx, ch.dy, (double)ch.feasible, (double)ch.gated});
        } else if (op == "pyfloat" || op == "round") {
            std::string tok;                       // strtod, not >>: libstdc++'s stream can't read "nan"
            int nd = 0;
            is >> tok >> nd;
            a = std::strtod(tok.c_str(), nullptr);
            if (op == "pyfloat") {
                std::printf("%s\n", py_float(a).c_str());
                return;
            }
            std::printf("%s\n", py_float(py_round(a, nd)).c_str());
        }
    } else if (core == "percep") {
        Perception& P = *c.perc;
        if (op == "area") {
            double cx, cy, hx, hy;
            is >> cx >> cy >> hx >> hy;
            P.set_play_area(cx, cy, hx, hy);
        } else if (op == "pose") {
            double t, x, y, yaw, roll, pitch;
            is >> t >> x >> y >> yaw >> roll >> pitch;
            P.add_pose(t, x, y, yaw, roll, pitch);
        } else if (op == "frame") {
            double t;
            int has[2];
            is >> t >> has[0] >> has[1];
            std::unique_ptr<SparseFrame> fr[2];
            std::vector<const Frame*> frs;
            for (int k = 0; k < 2; ++k) {
                if (has[k]) {
                    auto wh = read_line_nums();
                    fr[k] = read_sparse((int)wh[0], (int)wh[1]);
                }
                frs.push_back(fr[k].get());
            }
            auto blobs = P.process(t, frs);
            std::printf("B %zu %ld %ld %ld %ld\n", blobs.size(), P.frames, P.detections, P.stereo, P.det.n_coarse);
            auto v = P.view();
            if (!v) {
                std::printf("V none\n");
                return;
            }
            std::printf("V %.17g %d %d", v->t, v->n, (int)v->ready);
            for (double x : v->x) std::printf(" %.17g", x);
            for (double x : v->P.a) std::printf(" %.17g", x);
            std::printf("\n");
            auto cr = v->crossing(v->t, P.robot.rim_center(0.0)[1]);
            if (!cr) std::printf("C none\n");
            else
                std::printf("C %.17g %.17g %.17g %.17g %.17g\n", cr->pos[0], cr->pos[1], cr->pos[2], cr->t_go,
                            std::sqrt(eig2_max(cr->cov[0], cr->cov[2], cr->cov[3])));
        }
    } else if (core == "game") {
        if (op == "param") {
            std::string k;
            is >> k;
            game_param(c.gp, k, is);
        } else if (op == "new") {
            c.game = std::make_unique<CatchBehavior>(R, c.gp, [&c](const std::string& s) { c.logs.push_back(s); });
        } else if (op == "rv") {
            RobotView& v = c.rv;
            int ready, held;
            is >> v.t >> v.pose[0] >> v.pose[1] >> v.pose[2] >> v.vel_body[0] >> v.vel_body[1] >> v.vel_body[2] >>
                v.v_cmd[0] >> v.v_cmd[1] >> v.tilt >> v.tilt_cmd >> v.fly_rpm[0] >> v.fly_rpm[1] >> v.fly_target_rpm >>
                ready >> held;
            v.fly_ready = ready, v.ball_held = held;
        } else if (op == "notrack") {
            c.track.reset();
        } else if (op == "track") {
            double t;
            int n, ready;
            is >> t >> n >> ready;
            std::vector<double> x(6);
            Mat P(6, 6);
            for (auto& e : x) is >> e;
            for (auto& e : P.a) is >> e;
            c.track = std::make_unique<TrackView>(c.game->flight, 0.5, t, x, P, n, ready != 0);
        } else if (op == "step") {
            double t;
            is >> t;
            c.logs.clear();
            CatchCommand m = c.game->step(t, c.rv, c.track.get());
            for (auto& s : c.logs) std::printf("L %s\n", s.c_str());
            std::printf("S %s %d %d %u ", c.game->state.c_str(), c.game->tosses, c.game->catches, m.fire_seq);
            nums({(double)m.drive_mode, m.target[0], m.target[1], m.target[2], m.v_end, m.t_brake, m.coast_s, m.a_brake,
                  m.tilt, m.t_tilt, m.tilt_after, m.fly_rpm});
            std::printf("J %s\n", c.game->last.dump().c_str());
        }
    } else if (core == "detect") {
        if (op == "sparse") {
            int w, h;
            is >> w >> h;
            c.frame = read_sparse(w, h);
        } else if (op == "rgb") {
            int w, h, bgr;
            is >> w >> h >> bgr;
            c.rgb = read_line_hex();
            c.frame = std::make_unique<RgbFrame>(c.rgb.data(), w, h, (long)w * 3, 3, bgr != 0);
        } else if (op == "detect") {
            double pred[3];
            bool has = (bool)(is >> pred[0] >> pred[1] >> pred[2]);
            auto d = c.det.detect(*c.frame, has ? pred : nullptr);
            if (!d) std::printf("none %ld\n", c.det.n_coarse);
            else print_blob("D", *d);
        } else if (op == "cands") {
            int n;
            is >> n;
            auto cs = c.det.candidates(*c.frame, n);
            std::printf("N %zu\n", cs.size());
            for (auto& d : cs) print_blob("D", d);
        }
    }
}

static void print_request(const Request& r) {
    std::printf("%d %d %d %d ", r.req_mode, (int)r.kid, r.drive_mode, (int)r.hold_yaw);
    for (double v : {r.a, r.b, r.c, r.v_end, r.a_cap, r.speed_cap, r.t_brake, r.coast_s, r.a_brake, r.tilt, r.t_tilt,
                     r.tilt_after, r.fly_rpm}) {
        num(v);
        std::printf(" ");
    }
    std::printf("%d\n", r.fire_seq);
}

// -- the arm cores (design.md 11): the STS3215 protocol, calibration, forward kinematics and the motion player --------
namespace {

std::vector<uint8_t> from_hex(const std::string& s) {
    std::vector<uint8_t> v;
    for (size_t i = 0; i + 1 < s.size(); i += 2) v.push_back((uint8_t)std::stoi(s.substr(i, 2), nullptr, 16));
    return v;
}

void print_hex(const std::vector<uint8_t>& v) {
    for (uint8_t b : v) std::printf("%02x", b);
}

// six servos answering SYNC_READ with fixed positions, recording SYNC_WRITE goals (a stand-in for the bus)
struct SimServos : sts::Port {
    std::vector<uint8_t> tx;
    sts::Parser parser;
    std::map<int, int> goals;
    void write(const uint8_t* d, size_t n) override {
        for (auto& p : parser.feed(d, n)) {
            if (p.code == sts::INST_SYNC_READ) {
                for (size_t i = 2; i < p.params.size(); ++i) {
                    int s = p.params[i];
                    std::vector<uint8_t> body;
                    for (int v : {2048 + 100 * s, sts::to_sm(-50, 15), sts::to_sm(-200, 10)})
                        body.push_back((uint8_t)(v & 0xFF)), body.push_back((uint8_t)(v >> 8));
                    body.push_back(120), body.push_back(31);
                    auto st = sts::status_packet((uint8_t)s, 0, body);
                    tx.insert(tx.end(), st.begin(), st.end());
                }
            } else if (p.code == sts::INST_SYNC_WRITE) {
                for (size_t i = 2; i + 6 < p.params.size() + 1; i += 7) goals[p.params[i]] = p.params[i + 1] | p.params[i + 2] << 8;
            } else if (p.code == sts::INST_PING || p.code == sts::INST_WRITE) {
                auto st = sts::status_packet(p.id, 0);
                tx.insert(tx.end(), st.begin(), st.end());
            }
        }
    }
    size_t read(uint8_t* buf, size_t cap, int) override {
        size_t n = std::min(cap, tx.size());
        std::copy(tx.begin(), tx.begin() + (long)n, buf);
        tx.erase(tx.begin(), tx.begin() + (long)n);
        return n;
    }
};

struct ArmCheck {
    std::unique_ptr<ArmFk> fk;
    sts::Parser parser;
    sts::JointCal cal;
    SimServos servos;
    ArmPlay play;
};

void run_arm(ArmCheck& c, const std::string& op, std::istringstream& is) {
    if (op == "cfg") {
        std::string path = rest_of(is);
        c.fk = std::make_unique<ArmFk>(path);
    } else if (op == "fk" || op == "tool" || op == "toolout") {
        Joints q{};
        for (auto& v : q) is >> v;
        if (op == "toolout") {
            std::printf("%d\n", c.fk->tool_out(q) ? 1 : 0);
        } else if (op == "tool") {
            for (double v : c.fk->tool(q)) std::printf("%.17g ", v);
            std::printf("\n");
        } else {
            for (auto& [name, T] : c.fk->fk(q)) {
                std::printf("%s", name.c_str());
                for (double v : T) std::printf(" %.17g", v);
                std::printf("\n");
            }
        }
    } else if (op == "quat") {
        Mat4 T{};
        for (auto& v : T) is >> v;
        auto q = quat_of(T);
        nums({q[0], q[1], q[2], q[3]});
    } else if (op == "pkt" || op == "spkt") {
        int sid, code;
        std::string h;
        is >> sid >> code >> h;
        auto p = from_hex(h);
        print_hex(op == "pkt" ? sts::packet((uint8_t)sid, (uint8_t)code, p) : sts::status_packet((uint8_t)sid, (uint8_t)code, p));
        std::printf("\n");
    } else if (op == "feed") {
        std::string h;
        is >> h;
        auto d = from_hex(h);
        for (auto& p : c.parser.feed(d.data(), d.size())) {
            std::printf("%d %d %d ", p.id, p.len, p.code);
            print_hex(p.params);
            std::printf(";");
        }
        std::printf(" %d\n", c.parser.errors);
    } else if (op == "sm" || op == "fsm") {
        int v, bit;
        is >> v >> bit;
        std::printf("%d\n", op == "sm" ? sts::to_sm(v, bit) : sts::from_sm(v, bit));
    } else if (op == "cal") {
        is >> c.cal.id >> c.cal.drive_mode >> c.cal.range_min >> c.cal.range_max;
    } else if (op == "rad") {
        int t;
        is >> t;
        nums({c.cal.to_rad(t)});
    } else if (op == "ticks") {
        double r;
        is >> r;
        std::printf("%d\n", c.cal.to_ticks(r));
    } else if (op == "nominal") {
        int id;
        double lo, hi;
        is >> id >> lo >> hi;
        auto n = sts::nominal_calibration(id, lo, hi);
        std::printf("%d %d\n", n.range_min, n.range_max);
    } else if (op == "bus") {                           // bus ping|write|read|goals ...
        std::string what;
        is >> what;
        sts::Bus bus(c.servos, 0.0, [] { return 0.0; });
        if (what == "ping") {
            int id;
            is >> id;
            std::printf("%d\n", bus.ping(id) ? 1 : 0);
        } else if (what == "write") {
            int id, v;
            std::string r;
            is >> id >> r >> v;
            std::printf("%d\n", bus.write(id, r, v) ? 1 : 0);
        } else if (what == "read") {
            std::vector<int> ids;
            for (int i; is >> i;) ids.push_back(i);
            for (auto& [id, s] : bus.sync_read_status(ids, sts::STATUS_LEN_V1))
                std::printf("%d %d %d %.17g %.17g %d %d;", id, s.position, s.speed, s.load, s.volts, s.temp_c, s.ok ? 1 : 0);
            std::printf("\n");
        } else {                                        // goals id:ticks ...
            std::vector<std::pair<int, int>> g;
            std::string tok;
            while (is >> tok) g.push_back({std::stoi(tok.substr(0, tok.find(':'))), std::stoi(tok.substr(tok.find(':') + 1))});
            bus.sync_write_goals(g);
            for (auto& [id, v] : c.servos.goals) std::printf("%d=%d ", id, v);
            std::printf("\n");
        }
    } else if (op == "play") {                          // play <0 quintic | 1 linear> <n>, then the n times, then n x 6 values
        int kind, n;
        is >> kind >> n;
        std::string l1, l2;
        std::getline(std::cin, l1);
        std::getline(std::cin, l2);
        std::istringstream a(l1), b(l2);
        std::vector<double> t(n);
        std::vector<Joints> q(n);
        for (auto& v : t) a >> v;
        for (auto& w : q)
            for (auto& v : w) b >> v;
        c.play = ArmPlay(kind ? ArmPlay::LINEAR : ArmPlay::QUINTIC, t, q);
    } else if (op == "sample") {
        double t;
        is >> t;
        auto q = c.play.sample(t);
        nums({q[0], q[1], q[2], q[3], q[4], q[5]});
    }
}

// the black box (blackbox.hpp) with a writer that can be stalled, as a stuck SD card would
struct BlackBoxCheck {
    std::mutex m;
    std::condition_variable cv;
    bool stalled = false;
    int blocked = 0;                     // the writer is waiting in a stalled write
    std::unique_ptr<BlackBox> bb;        // last: destroyed first (its writer uses the others)
};

void run_blackbox(BlackBoxCheck& c, const std::string& op, std::istringstream& is) {
    if (op == "cfg") {
        BlackBoxConfig cfg;
        is >> cfg.ring_bytes >> cfg.pre_s >> cfg.flush_ms;
        c.bb = std::make_unique<BlackBox>(cfg);
        c.bb->before_write = [&c] {
            std::unique_lock<std::mutex> lk(c.m);
            if (!c.stalled) return;
            ++c.blocked;
            c.cv.notify_all();
            c.cv.wait(lk, [&c] { return !c.stalled; });
            --c.blocked;
        };
    } else if (op == "waitstall") {      // until the writer is stuck in a write
        std::unique_lock<std::mutex> lk(c.m);
        c.cv.wait(lk, [&c] { return c.blocked > 0; });
    } else if (op == "sleep") {
        int ms;
        is >> ms;
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    } else if (op == "push") {
        int64_t t;
        int dir;
        std::string hex;
        is >> t >> dir >> hex;
        auto d = hex == "-" ? std::vector<uint8_t>() : from_hex(hex);
        std::printf("%d\n", (int)c.bb->push(t, (uint8_t)dir, d.data(), d.size()));
    } else if (op == "mark") {
        int64_t t;
        std::string text;
        is >> t >> text;
        c.bb->mark(t, text);
    } else if (op == "burst") {
        long n, len;
        int64_t t0, dt;
        is >> n >> len >> t0 >> dt;
        std::vector<uint8_t> d((size_t)len);
        long taken = 0;
        int64_t worst = 0;
        for (long i = 0; i < n; ++i) {
            for (long k = 0; k < len; ++k) d[(size_t)k] = (uint8_t)(i + k);
            auto a = std::chrono::steady_clock::now();
            taken += c.bb->push(t0 + i * dt, BB_RX, d.data(), d.size());
            worst = std::max<int64_t>(worst, std::chrono::duration_cast<std::chrono::nanoseconds>(
                                                 std::chrono::steady_clock::now() - a).count());
        }
        std::printf("%ld %ld %lld\n", taken, n - taken, (long long)worst);
    } else if (op == "start") {
        std::string path;
        double max_s;
        BlackBoxHeader h;
        is >> path >> max_s >> h.t_ros_ns;
        h.protocol_host = 11, h.protocol_mcu = 11, h.build = "testbuild", h.json = "{\"node\": \"core_check\"}";
        c.bb->start(path, h, max_s);
    } else if (op == "stop") {
        c.bb->stop();
    } else if (op == "sync") {
        c.bb->sync();
    } else if (op == "stall" || op == "unstall") {
        {
            std::lock_guard<std::mutex> g(c.m);
            c.stalled = op == "stall";
        }
        c.cv.notify_all();
    } else if (op == "status") {
        auto s = c.bb->status();
        std::printf("%d %d %llu %llu %llu %llu %llu %zu \"%s\"\n", (int)s.on, (int)s.enabled,
                    (unsigned long long)s.bytes, (unsigned long long)s.records, (unsigned long long)s.dropped,
                    (unsigned long long)s.dropped_bytes, (unsigned long long)s.pushed, s.ring_peak, s.error.c_str());
    }
}

// mcu_link's SD logger side (sd_fetch.hpp)
void run_sdfetch(SdFetch& f, const std::string& op, std::istringstream& is) {
    auto zlib_crc = [](const std::vector<uint8_t>& d) {
        uint32_t c = 0xFFFFFFFFu;
        for (uint8_t b : d) {
            c ^= b;
            for (int k = 0; k < 8; ++k) c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        }
        return ~c;
    };
    if (op == "start") {
        double now;
        std::string name, dir;
        uint32_t max_ms;
        is >> now >> name >> dir >> max_ms;
        f.record_start(name, dir, max_ms, now);
    } else if (op == "stop") {
        double now;
        is >> now;
        f.record_stop(now);
    } else if (op == "job") {
        SdJob j;
        int idx;
        is >> j.name >> j.dir >> idx >> j.part;
        j.index = (uint16_t)idx;
        j.closed = true;
        f.add_job(j);
    } else if (op == "info" || op == "data") {
        double now;
        std::string hex;
        is >> now >> hex;
        auto d = from_hex(hex);
        if (op == "info" && d.size() == sizeof(fw::LogInfoBody)) {
            fw::LogInfoBody b;
            std::memcpy(&b, d.data(), sizeof b);
            f.on_info(b, now);
        } else if (op == "data" && d.size() >= sizeof(fw::LogDataHead)) {
            fw::LogDataHead h;
            std::memcpy(&h, d.data(), sizeof h);
            if (h.len == d.size() - sizeof h) f.on_data(h, d.data() + sizeof h, now);
        }
    } else if (op == "mode") {
        int m;
        is >> m;
        f.on_mode((uint8_t)m, 0.0);
    } else if (op == "poll") {
        double now;
        is >> now;
        auto v = f.poll(now);
        std::string s;
        for (const auto& c : v) {
            const uint8_t* p = reinterpret_cast<const uint8_t*>(&c);
            char b[3];
            if (!s.empty()) s += ' ';
            for (size_t k = 0; k < sizeof c; ++k) std::snprintf(b, sizeof b, "%02x", p[k]), s += b;
        }
        std::printf("%s\n", s.empty() ? "-" : s.c_str());
    } else if (op == "newjobs") {
        for (const auto& j : f.take_new_jobs()) std::printf("%s %d %d\n", j.path().c_str(), j.index, j.part);
        std::printf("end\n");
    } else if (op == "done") {
        for (const auto& d : f.take_done()) {
            std::string note = d.note.empty() ? "-" : d.note;
            std::replace(note.begin(), note.end(), ' ', '_');
            std::printf("%d %s %zu %u %s\n", (int)d.ok, d.job.path().c_str(), d.data.size(), zlib_crc(d.data),
                        note.c_str());
        }
        std::printf("end\n");
    } else if (op == "status") {
        SdFetchStatus s = f.status();
        std::printf("%d %d %u %u %zu %d %llu %llu\n", (int)s.logger, (int)s.fetching, s.held, s.total, s.jobs,
                    (int)s.recording_wanted, (unsigned long long)s.done_ok, (unsigned long long)s.done_failed);
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::string core = argc > 1 ? argv[1] : "";
    ClockSync clock;
    HostLink link;
    ModeMux mux;
    HeadingShaper heading;
    ScanClock sclock;
    std::unique_ptr<rplidar::LidarStream> lidar;
    bool lidar_samples = true, lidar_anchors = true;
    CatchCheck cc;
    ArmCheck arm;
    DriveGuard guard;
    ClearGrid cgrid;
    LineConfig lcfg;
    Line lline;
    OmniFollow follow;
    Traction trac;
    BlackBoxCheck bbc;
    SdFetch sdf;
    std::string line;
    while (std::getline(std::cin, line)) {
        std::istringstream is(line);
        std::string op;
        if (!(is >> op)) continue;
        if (core == "sdfetch") {
            run_sdfetch(sdf, op, is);
            std::fflush(stdout);
            continue;
        }
        if (core == "blackbox") {
            run_blackbox(bbc, op, is);
            std::fflush(stdout);
            continue;
        }
        if (core == "traction") {
            TractionConfig& c = trac.cfg;
            if (op == "cfg") {
                int en;
                is >> en >> c.slip_trigger >> c.shortfall_trigger >> c.min_accel >> c.persist >> c.cut >> c.a_min >>
                    c.hold >> c.recover >> c.a_free >> c.filter_tau >> c.lag;
                c.enable = en != 0;
                double mg, lk, gt;
                if (is >> mg) c.margin = mg;
                if (is >> lk >> gt) c.leak = lk, c.grip_tau = gt;
            } else if (op == "mount") {
                double x, y, qx, qy, qz, qw;
                is >> x >> y >> qx >> qy >> qz >> qw;
                trac.set_imu_mount(x, y, qx, qy, qz, qw);
            } else if (op == "state") {
                double t, vx, vy, yaw, slip;
                int drv;
                is >> t >> vx >> vy >> yaw >> slip >> drv;
                trac.on_state(t, vx, vy, yaw, slip, drv != 0);
            } else if (op == "imu") {
                double t, q[4], g[3], a[3];
                is >> t >> q[0] >> q[1] >> q[2] >> q[3] >> g[0] >> g[1] >> g[2] >> a[0] >> a[1] >> a[2];
                trac.on_imu(t, q, g, a);
            } else if (op == "for") {
                double vx, vy, req;
                is >> vx >> vy >> req;
                nums({trac.a_cap_for(vx, vy, req)});
                std::fflush(stdout);
            } else if (op == "st") {
                TractionStatus s = trac.status();
                nums({s.cap, s.active ? 1.0 : 0.0, (double)s.events, s.a_cmd, s.a_meas, s.shortfall, s.imu ? 1.0 : 0.0,
                      s.slip});
                std::fflush(stdout);
            }
            continue;
        }
        if (core == "guard") {
            if (op == "cfg") {
                GuardConfig& c = guard.cfg;
                is >> c.radius >> c.buffer >> c.decel >> c.latency >> c.touch_speed >> c.self_margin;
                int slide;
                if (is >> slide) c.slide = slide != 0;
                double fan;
                if (is >> fan) c.fan_time = fan;
                double clear;
                if (is >> clear) c.clearance = clear;
            } else if (op == "brakes") {
                GuardConfig& c = guard.cfg;
                int nb;
                is >> c.decel_scale >> c.decel_max >> nb;
                c.decel_dirs.assign(nb, 0.0), c.decel_vals.assign(nb, 0.0);
                for (int i = 0; i < nb; ++i) is >> c.decel_dirs[i];
                for (int i = 0; i < nb; ++i) is >> c.decel_vals[i];
            } else if (op == "decel") {
                double ux, uy;
                is >> ux >> uy;
                nums({guard.cfg.decel_at(ux, uy)});
            } else if (op == "pts") {
                std::vector<double> v = read_line_nums();
                std::vector<GuardPoint> p;
                for (size_t i = 0; i + 1 < v.size(); i += 2) p.push_back({v[i], v[i + 1]});
                guard.set_points(p);
            } else if (op == "scan") {
                double a0, inc, rmin, rmax, gap;
                int full;
                is >> a0 >> inc >> rmin >> rmax >> gap >> full;
                std::vector<float> r;
                for (double x : read_line_nums()) r.push_back((float)x);
                int filled = 0;
                auto p = guard_scan_points(r, a0, inc, rmin, rmax, gap, full != 0, &filled);
                std::printf("%zu %d\n", p.size(), filled);
                guard.set_points(p);
            } else if (op == "free") {
                double ux, uy;
                is >> ux >> uy;
                num(guard.free_distance(ux, uy));
                std::printf("\n");
            } else if (op == "speed") {
                double f;
                is >> f;
                num(guard.allowed_speed(f));
                std::printf("\n");
            } else if (op == "limit") {
                double vx, vy, wz;
                is >> vx >> vy >> wz;
                GuardResult g = guard.limit(vx, vy, wz);
                nums({g.vx, g.vy, g.wz, g.limit, g.free, g.limited ? 1.0 : 0.0});
            } else if (op == "limitm") {
                double vx, vy, wz, mvx, mvy;
                is >> vx >> vy >> wz >> mvx >> mvy;
                GuardResult g = guard.limit_moving(vx, vy, wz, mvx, mvy);
                nums({g.vx, g.vy, g.wz, g.limit, g.free, g.limited ? 1.0 : 0.0});
            } else if (op == "safe") {
                double vx, vy, wz;
                is >> vx >> vy >> wz;
                std::printf("%d\n", guard.safe(vx, vy, wz) ? 1 : 0);
            }
        } else if (core == "line") {
            if (op == "grid") {
                int w, h;
                double res, ox, oy;
                is >> w >> h >> res >> ox >> oy;
                std::vector<double> v = read_line_nums();
                std::vector<uint8_t> occ(v.size());
                for (size_t i = 0; i < v.size(); ++i) occ[i] = v[i] != 0.0;
                cgrid = ClearGrid(occ, w, h, res, ox, oy);
            } else if (op == "at") {
                double x, y;
                is >> x >> y;
                nums({cgrid.at(x, y)});
            } else if (op == "free") {
                double x, y, ux, uy, r, mx;
                is >> x >> y >> ux >> uy >> r >> mx;
                nums({cgrid.free_along(x, y, ux, uy, r, mx)});
            } else if (op == "cfg") {
                is >> lcfg.v_max >> lcfg.a_acc >> lcfg.a_brake >> lcfg.a_lat >> lcfg.clear_min >> lcfg.max_shift >>
                    lcfg.guard_radius >> lcfg.guard_buffer >> lcfg.budget_ms;
                double sm, gf;
                if (is >> sm) lcfg.smooth = sm;
                if (is >> gf) lcfg.guard_floor = gf;
            } else if (op == "gspeed") {
                double f;
                is >> f;
                nums({guard_speed(f, lcfg)});
            } else if (op == "plan") {
                double vx, vy;
                is >> vx >> vy;
                std::vector<double> v = read_line_nums();
                std::vector<P2> pts;
                for (size_t i = 0; i + 1 < v.size(); i += 2) pts.push_back({v[i], v[i + 1]});
                lline = racing_line(pts, {vx, vy}, cgrid, lcfg);
                nums({lline.time, lline.time_plan, double(lline.pts.size()), double(lline.moves), double(lline.folded)});
                for (size_t i = 0; i < lline.pts.size(); ++i)
                    std::printf(i ? " %.17g %.17g" : "%.17g %.17g", lline.pts[i].x, lline.pts[i].y);
                std::putchar('\n');
                for (size_t i = 0; i < lline.vlim.size(); ++i) std::printf(i ? " %.17g" : "%.17g", lline.vlim[i]);
                std::putchar('\n');
                for (size_t i = 0; i < lline.v.size(); ++i) std::printf(i ? " %.17g" : "%.17g", lline.v[i]);
                std::putchar('\n');
            } else if (op == "follow") {
                double gy;
                is >> gy;
                FollowConfig fc;
                fc.v_max = lcfg.v_max, fc.a_brake = lcfg.a_brake, fc.a_lat = lcfg.a_lat;
                follow = OmniFollow(fc);
                follow.set_line(lline.pts, lline.vlim, gy);
            } else if (op == "facc") {
                is >> follow.cfg.a_acc >> follow.cfg.period;
            } else if (op == "step") {
                double x, y, yaw;
                is >> x >> y >> yaw;
                FollowCmd c = follow.step(x, y, yaw, 0.0, nullptr);
                nums({c.vx, c.vy, c.speed});
            }
        } else if (core == "clock") {
            if (op == "cfg") {
                ClockSyncConfig c;
                is >> c.echo_window_s >> c.pulse_window_s >> c.pulse_period_s >> c.edge_latency_ns >> c.refit_s;
                clock = ClockSync(c);
            } else if (op == "echo") {
                long long t1, t2, t3, t4;
                is >> t1 >> t2 >> t3 >> t4;
                clock.add(t1, t2, t3, t4);
            } else if (op == "pulse") {
                long long s, t;
                is >> s >> t;
                clock.add_mcu_pulse(s, t);
            } else if (op == "edge") {
                long long t;
                is >> t;
                clock.add_host_edge(t);
            } else if (op == "host") {
                long long t;
                is >> t;
                num(clock.to_host_s(t));
                std::printf("\n");
            } else if (op == "mcu") {
                double t;
                is >> t;
                std::printf("%lld\n", (long long)clock.to_mcu_us(t));
            } else if (op == "status") {
                std::printf("%s %lld %d %d %d %d %d\n", clock.mode().c_str(),
                            (long long)clock.rtt_ns.value_or(-1), clock.n_echo_used, clock.n_pulse_used,
                            clock.n_rejected, clock.n_resets, clock.n_paired);
            }
        } else if (core == "link") {
            if (op == "feed") {
                std::string hex;
                long long t;
                is >> hex >> t;
                std::vector<uint8_t> b;
                for (size_t i = 0; i + 1 < hex.size(); i += 2) b.push_back((uint8_t)std::stoi(hex.substr(i, 2), nullptr, 16));
                for (auto& m : link.feed(b.data(), b.size(), t)) {
                    std::printf("%c ", "SINT"[m.kind]);
                    num(m.t_host);
                    std::printf("\n");
                }
            } else if (op == "cmd") {
                long long t;
                int req_mode, kid, drive, hold, fire;
                Request r;
                is >> t >> req_mode >> kid >> drive >> hold >> r.a >> r.b >> r.c >> r.v_end >> r.a_cap >> r.speed_cap >>
                    r.t_brake >> r.coast_s >> r.a_brake >> r.tilt >> r.t_tilt >> r.tilt_after >> r.fly_rpm >> fire;
                r.req_mode = (uint8_t)req_mode, r.kid = kid, r.drive_mode = (uint8_t)drive, r.hold_yaw = hold;
                r.fire_seq = (uint16_t)fire;
                for (uint8_t x : link.encode(to_command(r, link.sync), t)) std::printf("%02x", x);
                std::printf("\n");
            } else if (op == "stats") {
                auto& s = link.stats;
                std::printf("%lld %lld %lld %lld %lld %lld %lld\n", (long long)s.frames, (long long)s.errors,
                            (long long)s.states, (long long)s.imus, (long long)s.infos, (long long)s.cmds,
                            (long long)s.times);
            }
        } else if (core == "mux") {
            if (op == "init") {
                std::string m;
                int k;
                is >> m >> k;
                mux = ModeMux(m, k);
            } else if (op == "set") {
                std::string m, msg;
                int k;
                is >> m >> k;
                bool ok = mux.set_mode(m, k < 0 ? std::nullopt : std::optional<bool>(k == 1), msg);
                std::printf("%d %s %d\n", (int)ok, mux.mode.c_str(), (int)mux.kid);
            } else if (op == "arm") {
                int a;
                is >> a;
                mux.arm_out = a;
            } else if (op == "caps") {
                is >> mux.arm_out_speed >> mux.arm_out_accel;
            } else if (op == "fire") {
                int s;
                is >> s;
                std::printf("%d\n", mux.fire((uint16_t)s));
            } else if (op == "req") {
                std::string k;
                is >> k;
                Twist2 tw{};
                Request th, wh;
                if (k == "t" || k == "p") is >> tw.vx >> tw.vy >> tw.wz;
                if (k == "h") {
                    int seq;
                    is >> th.tilt >> th.fly_rpm >> seq;
                    th.fire_seq = (uint16_t)seq;
                }
                if (k == "w") is >> wh.a >> wh.b >> wh.c >> wh.v_end >> wh.a_brake;     // + protocol 9's ramp
                print_request(mux.request(k == "t" ? &tw : nullptr, k == "h" ? &th : nullptr, k == "p" ? &tw : nullptr,
                                          k == "w" ? &wh : nullptr));
            } else if (op == "catch") {
                CatchCommand cm;
                int drive, fire;
                is >> drive >> cm.target[0] >> cm.target[1] >> cm.target[2] >> cm.v_end >> cm.t_brake >> cm.coast_s >>
                    cm.a_brake >> cm.tilt >> cm.t_tilt >> cm.tilt_after >> cm.fly_rpm >> fire;
                cm.drive_mode = (uint8_t)drive, cm.fire_seq = (uint16_t)fire;
                print_request(mux.request(cm));
            }
        } else if (core == "heading") {
            if (op == "cfg") {
                HeadingConfig c;
                is >> c.mode >> c.spin_rate >> c.turn_max >> c.lead >> c.period;
                heading = HeadingShaper(c);
            } else if (op == "odom") {
                double t, x, y, yaw, wz;
                is >> t >> x >> y >> yaw >> wz;
                heading.on_odom(t, x, y, yaw, wz);
            } else if (op == "plan") {
                double t, l;
                std::string g;
                is >> t >> l;
                std::optional<double> gy;
                if (is >> g && g != "none") gy = std::stod(g);
                heading.on_plan(t, l, gy);
            } else if (op == "edges") {
                int n;
                is >> n;
                std::vector<Edge> es(n);
                for (auto& e : es) is >> e.ax >> e.ay >> e.bx >> e.by >> e.height;
                heading.set_edges(es);
            } else if (op == "path") {
                int n;
                is >> n;
                std::vector<std::pair<double, double>> ps(n);
                for (auto& p : ps) is >> p.first >> p.second;
                heading.set_path(ps);
            } else if (op == "cmd" || op == "step") {
                double t, vx = 0, vy = 0, wz = 0;
                is >> t;
                std::optional<Cmd3> c;
                if (op == "cmd") {
                    is >> vx >> vy >> wz;
                    c = heading.on_cmd(t, vx, vy, wz);
                } else {
                    c = heading.step(t);
                }
                if (!c) {
                    std::printf("none\n");
                } else {
                    num(c->vx), std::printf(" "), num(c->vy), std::printf(" "), num(c->wz), std::printf("\n");
                }
            }
        } else if (core == "scan") {
            if (op == "floor") {
                size_t n;
                LidarCal cal;
                double roll, pitch, margin;
                is >> n >> cal.tan_tilt >> cal.azimuth >> cal.height >> roll >> pitch >> margin;
                auto a = read_line_nums(), r = read_line_nums();
                for (bool b : floor_mask(a, r, cal, roll, pitch, margin)) std::printf("%d", (int)b);
                std::printf("\n");
            } else if (op == "floorv") {           // each sample's roll and pitch
                size_t n;
                LidarCal cal;
                double margin, lx, ly;
                is >> n >> cal.tan_tilt >> cal.azimuth >> cal.height >> margin >> lx >> ly;
                auto a = read_line_nums(), r = read_line_nums(), roll = read_line_nums(), pitch = read_line_nums();
                for (bool b : floor_mask(a, r, cal, roll, pitch, margin, lx, ly)) std::printf("%d", (int)b);
                std::printf("\n");
            } else if (op == "tilt") {             // adds (t roll pitch triples), then reads at the query times
                double keep;
                is >> keep;
                auto add = read_line_nums(), q = read_line_nums();
                TiltHistory h(keep);
                for (size_t i = 0; i + 2 < add.size(); i += 3) h.add(add[i], add[i + 1], add[i + 2]);
                for (double t : q) {
                    auto rp = h.at(t);
                    num(rp.first), std::printf(" "), num(rp.second), std::printf(" ");
                }
                std::printf("\n");
            } else if (op == "deskew") {
                size_t n, n_out;
                int n_key;
                double lx, ly, t_ref, amin, inc, vx, vy, w, x0, y0, yaw0;
                is >> n >> lx >> ly >> t_ref >> amin >> inc >> n_key >> n_out >> vx >> vy >> w >> x0 >> y0 >> yaw0;
                auto a = read_line_nums(), r = read_line_nums(), ts = read_line_nums();
                auto pose = [&](double t) {
                    double yaw = std::fmod(yaw0 + w * t + kPi, 2 * kPi);
                    if (yaw < 0) yaw += 2 * kPi;
                    return Pose2{x0 + vx * t, y0 + vy * t, yaw - kPi};
                };
                for (double v : deskew(a, r, ts, pose, lx, ly, t_ref, amin, inc, n_out, n_key)) {
                    num(v);
                    std::printf(" ");
                }
                std::printf("\n");
            } else if (op == "sclock") {
                double lat;
                is >> lat;
                sclock = ScanClock(lat);
            } else if (op == "upd") {
                double s, st;
                is >> s >> st;
                num(sclock.update(s, st));
                std::printf(" ");
                num(sclock.T);
                std::printf("\n");
            }
        } else if (core == "lidar") {
            if (op == "cfg") {
                rplidar::StreamConfig c;
                int type;
                is >> type >> c.period_s >> c.baud >> c.latency_s >> c.bins >> lidar_samples >> lidar_anchors;
                c.ans_type = (uint8_t)type;
                lidar = std::make_unique<rplidar::LidarStream>(c);
            } else if (op == "feed") {
                double t;
                std::string hex;
                is >> t >> hex;
                auto bytes = from_hex(hex);
                auto turns = lidar->feed(bytes.data(), bytes.size(), t);
                if (lidar_samples)
                    for (size_t i = 0; i < lidar->samples.size(); ++i) {
                        const auto& s = lidar->samples[i];
                        std::printf("s %lld ", (long long)s.n);
                        nums({s.enc, s.angle, s.mm, (double)s.quality, (double)s.start, lidar->times[i]});
                    }
                if (lidar_anchors)
                    for (const auto& a : lidar->anchors) {
                        std::printf("a %lld %d ", (long long)a.n_end, (int)a.fresh);
                        nums({a.t, lidar->clock.residual(a)});
                    }
                for (const auto& tr : turns) {
                    std::printf("turn ");
                    nums({tr.stamp, tr.time_increment, tr.scan_time, (double)tr.samples, (double)tr.dropped, tr.fit_rms});
                    std::printf("r");
                    for (float r : tr.ranges) std::printf(" %.9g", (double)r);
                    std::printf("\n");
                }
            } else if (op == "stats") {
                const auto& d = lidar->dec;
                std::printf("stats ");
                nums({(double)d.bad, (double)d.packets, (double)d.lost, (double)d.breaks, (double)lidar->clock.lines,
                      lidar->clock.period, lidar->clock.ppm(), lidar->clock.spread, (double)lidar->turns.turns,
                      (double)lidar->turns.dropped});
            }
        } else if (core == "arm") {
            run_arm(arm, op, is);
        } else if (core == "catch" || core == "percep" || core == "game" || core == "detect") {
            run_catch(cc, core, op, is);
        }
        std::fflush(stdout);
    }
    return 0;
}
