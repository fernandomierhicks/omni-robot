// mcu_link: the host's end of the MCU link (design.md 5, 30), in C++ (the Python node was deleted Nov 7, 2026), the frames and bodies compiled from the firmware's own protocol.h. Runs on
// the robot (USB serial to the Teensy) and against the sim (TCP to the bridge).
//
// Publishes /mcu/state (200 Hz), /mcu/state_10hz, /mcu/samples (20 Hz, while someone listens), /odom (50 Hz), /tf
// odom -> base_link (publish_tf), /imu (every BNO085 sample, 100 Hz), /mcu/link and /mcu/clock (JSON, 1 Hz), /mcu/info (10 Hz),
// /mcu/time_ref (camera triggers and strobes). Subscribes /mcu/cmd (sent at `rate` Hz as the heartbeat; a request
// older than 0.3 s becomes a ramped stop), /sim/sync_edge (sync_source "topic"). Parameters: port ("tcp:host:port" |
// "serial:/dev/ttyACM0"), publish_tf, rate, sync_source (none | gpio | topic), sync_gpio ("/dev/gpiochip0:<line>"),
// sync_clock (realtime | monotonic | hte), edge_latency_us. Every MCU time is mapped through the clock map, never
// stamped on arrival (design.md 10).
// Traction control (Dec 1, traction.hpp): every STATE and IMU sample feeds it; while the wheels slip as the base speeds
// up, the VEL_BODY CMDs that speed it up carry a lower a_cap (never the ones that slow it). Its traction_* parameters
// are live; the console's Base settings arrive on /traction/config (latched JSON) and are set as those parameters;
// /traction/state (JSON, 10 Hz) says what it sees. The IMU's mount is TF's base_link -> imu_link.
// The black box (Dec 2, blackbox.hpp): every chunk read from the MCU and every frame written to it, with the host's
// time, pushed into a ring (no decoding, no DDS) that a low-priority thread writes to <blackbox_dir>/<name>.mcu.bin while
// the console's flight recorder runs (/mcu_link/record, latched JSON {"name": NAME} to start, {"name": ""} to stop; the
// console's recorder.py sends it), starting with the last blackbox_pre_s seconds kept in memory. A fault stop with no
// recording writes the pre-roll and blackbox_fault_s after it to <blackbox_dir>/faults/. /mcu/link's "blackbox" says
// what it's doing. Read a file on the PC with ros/tools/mcu_log.py.
// The MCU's SD flight log (Dec 2, protocol 12; sd_fetch.hpp, firmware/lib/omni_fw/sd_log.h): the same /mcu_link/record
// starts and stops the Teensy's own recording on its microSD card (sd_log, on by default); once it has closed the file and
// the robot is DISARMED at rest, the file comes over this link (chunked, CRC-checked, resumable; the MCU stops it the
// moment the robot arms) and is written beside the recording as <name>.sd.bin. While it comes the black box takes no
// bytes (they'd be the file's). A job not finished when mcu_link stops is finished at its next start (<name>.sd.pending).
// /mcu/link's "sd" says what the card and the transfer are doing. Read a file on the PC with ros/tools/sd_log.py.
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <thread>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "omni_cpp/blackbox.hpp"
#include "omni_cpp/gpio_edges.hpp"
#include "omni_cpp/host_link.hpp"
#include "omni_cpp/params.hpp"
#include "omni_cpp/sd_fetch.hpp"
#include "omni_cpp/json.hpp"
#include "omni_cpp/json_value.hpp"
#include "omni_cpp/traction.hpp"
#include "omni_interfaces/msg/mcu_command.hpp"
#include "omni_interfaces/msg/mcu_info.hpp"
#include "omni_interfaces/msg/mcu_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/time_reference.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace omni {

namespace {

constexpr double DEG = 3.14159265358979323846 / 180.0;
const char* const SAMPLE_COLS =
    "t,vx,vy,wz,v_cmd_x,v_cmd_y,w_cmd,slip,roll,pitch,yaw,c1,c2,c3,c4,w1,w2,w3,w4,i1,i2,i3,i4,tc_cap,tc_short";
constexpr size_t N_COLS = 25;                // readers find columns by name (the label), so new ones go at the end
constexpr uint8_t MCU_MODE_AUTO = 2;         // firmware.h McuMode MODE_AUTO

builtin_interfaces::msg::Time stamp_of(double t) {
    int64_t ns = std::llround(t * 1e9);
    builtin_interfaces::msg::Time s;
    s.sec = (int32_t)(ns / 1000000000);
    s.nanosec = (uint32_t)(ns % 1000000000);
    return s;
}

// TCP to the sim's bridge or the Teensy's USB serial port; reads wait at most 50 ms
class Transport {
public:
    explicit Transport(std::string spec) : spec_(std::move(spec)) {}
    ~Transport() { close(); }

    bool open(std::string& err) {
        auto colon = spec_.find(':');
        std::string kind = spec_.substr(0, colon), rest = colon == std::string::npos ? "" : spec_.substr(colon + 1);
        if (kind == "tcp") return open_tcp(rest, err);
        if (kind == "serial") return open_serial(rest, err);
        err = "unknown port " + spec_;
        return false;
    }

    // > 0 bytes, 0 nothing yet, < 0 lost
    ssize_t read(uint8_t* buf, size_t cap) {
        pollfd p{fd_, POLLIN, 0};
        int r = poll(&p, 1, 50);
        if (r == 0) return 0;
        if (r < 0) return errno == EINTR ? 0 : -1;
        if (p.revents & (POLLERR | POLLNVAL)) return -1;
        ssize_t n = tcp_ ? ::recv(fd_, buf, cap, 0) : ::read(fd_, buf, cap);
        if (n == 0) return (p.revents & POLLHUP) || tcp_ ? -1 : 0;     // a closed socket reads 0
        if (n < 0) return (errno == EAGAIN || errno == EINTR) ? 0 : -1;
        return n;
    }

    // the whole frame or false (the caller drops the link and reconnects: a fresh stream, so no half frame is
    // continued); a full buffer is waited on, WRITE_DEADLINE_MS for the frame, not spun on
    bool write(const uint8_t* d, size_t n) {
        static constexpr int WRITE_DEADLINE_MS = 50;
        auto t_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(WRITE_DEADLINE_MS);
        while (n) {
            ssize_t w = tcp_ ? ::send(fd_, d, n, MSG_NOSIGNAL) : ::write(fd_, d, n);
            if (w < 0) {
                if (errno == EINTR) continue;
                if (errno != EAGAIN && errno != EWOULDBLOCK) return false;
                auto left = std::chrono::duration_cast<std::chrono::milliseconds>(t_end - std::chrono::steady_clock::now());
                if (left.count() <= 0) {
                    errno = ETIMEDOUT;
                    return false;
                }
                pollfd p{fd_, POLLOUT, 0};
                if (poll(&p, 1, (int)left.count()) < 0 && errno != EINTR) return false;
                continue;
            }
            d += w, n -= (size_t)w;
        }
        return true;
    }

    void close() {
        if (fd_ >= 0) ::close(fd_);
        fd_ = -1;
    }

private:
    bool open_tcp(const std::string& hp, std::string& err) {
        auto c = hp.rfind(':');
        std::string host = hp.substr(0, c), port = hp.substr(c + 1);
        addrinfo hints{}, *res = nullptr;
        hints.ai_family = AF_UNSPEC;
        hints.ai_socktype = SOCK_STREAM;
        if (int e = getaddrinfo(host.c_str(), port.c_str(), &hints, &res)) {
            err = gai_strerror(e);
            return false;
        }
        int fd = socket(res->ai_family, res->ai_socktype | SOCK_CLOEXEC, res->ai_protocol);
        fcntl(fd, F_SETFL, O_NONBLOCK);
        int r = connect(fd, res->ai_addr, res->ai_addrlen);
        freeaddrinfo(res);
        if (r < 0 && errno == EINPROGRESS) {   // a 1 s connect timeout
            pollfd p{fd, POLLOUT, 0};
            int so = 0;
            socklen_t sl = sizeof so;
            if (poll(&p, 1, 1000) == 1 && getsockopt(fd, SOL_SOCKET, SO_ERROR, &so, &sl) == 0 && so == 0) r = 0;
            else errno = so ? so : ETIMEDOUT;
        }
        if (r < 0) {
            err = std::strerror(errno);
            ::close(fd);
            return false;
        }
        int one = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        fd_ = fd, tcp_ = true;
        return true;
    }

    bool open_serial(const std::string& dev, std::string& err) {
        int fd = ::open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) {
            err = dev + ": " + std::strerror(errno);
            return false;
        }
        termios t{};
        if (tcgetattr(fd, &t) == 0) {
            cfmakeraw(&t);
#ifdef B2000000
            cfsetspeed(&t, B2000000);          // the Teensy's native USB ignores it
#endif
            t.c_cc[VMIN] = 0, t.c_cc[VTIME] = 0;
            tcsetattr(fd, TCSANOW, &t);
        }
        fd_ = fd, tcp_ = false;
        return true;
    }

    std::string spec_;
    int fd_ = -1;
    bool tcp_ = false;
};

}  // namespace

class McuLink : public rclcpp::Node {
public:
    explicit McuLink(const rclcpp::NodeOptions& opt) : Node("mcu_link", opt) {
        namespace P = params;
        port_ = P::text(*this, "port", "tcp:127.0.0.1:5761", "the MCU: tcp:host:port (the sim's firmware) or a serial device");
        publish_tf_ = P::flag(*this, "publish_tf", true, "publish odom -> base_link from the MCU (false when the EKF does)", true);
        double rate = P::number(*this, "rate", 100.0, 20.0, 500.0, "Hz: CMDs to the MCU (its heartbeat)", true);
        cmd_timeout_ = P::number(*this, "cmd_timeout", 0.3, 0.05, 0.45,
                                 "s: no /mcu/cmd for this long -> send a ramped stop (below the MCU's own 0.5 s timeout)");
        live_ = std::make_unique<P::Live>(*this);
        live_->bind("cmd_timeout", &cmd_timeout_);
        declare_traction();
        ClockSyncConfig cc;
        cc.edge_latency_ns = (int64_t)(P::number(*this, "edge_latency_us", 0.0, 0.0, 10000.0,
                                                 "us: the GPIO edge's stamping latency, taken off each SYNC pulse", true) * 1000);
        link_ = std::make_unique<HostLink>(cc);
        sync_source_ = P::text(*this, "sync_source", "none", "the MCU clock map's pulses: none (USB echo only) | gpio | topic");
        auto sync_gpio = P::text(*this, "sync_gpio", "", "the SYNC_OUT pin (gpiochip:line) with sync_source:=gpio");
        auto sync_clock = P::text(*this, "sync_clock", "realtime", "the clock the GPIO edges are stamped on: realtime | monotonic | hte");
        tr_ = std::make_unique<Transport>(port_);
        declare_blackbox();

        p_state_ = create_publisher<omni_interfaces::msg::McuState>("/mcu/state", 50);
        p_state10_ = create_publisher<omni_interfaces::msg::McuState>("/mcu/state_10hz", 5);
        p_samples_ = create_publisher<std_msgs::msg::Float32MultiArray>("/mcu/samples", 5);
        p_odom_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 20);
        p_imu_ = create_publisher<sensor_msgs::msg::Imu>("/imu", 50);
        p_link_ = create_publisher<std_msgs::msg::String>("/mcu/link", 5);
        p_diag_ = create_publisher<std_msgs::msg::String>("/mcu/diag", 20);
        p_info_ = create_publisher<omni_interfaces::msg::McuInfo>("/mcu/info", 5);
        p_clock_ = create_publisher<std_msgs::msg::String>("/mcu/clock", 5);
        p_tref_ = create_publisher<sensor_msgs::msg::TimeReference>("/mcu/time_ref", 50);
        tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        sub_cmd_ = create_subscription<omni_interfaces::msg::McuCommand>(
            "/mcu/cmd", 10, [this](omni_interfaces::msg::McuCommand::ConstSharedPtr m) { on_cmd(*m); });
        p_traction_ = create_publisher<std_msgs::msg::String>("/traction/state", 5);
        sub_traction_ = create_subscription<std_msgs::msg::String>(
            "/traction/config", rclcpp::QoS(1).transient_local(),
            [this](std_msgs::msg::String::ConstSharedPtr m) { on_traction_config(m->data); });
        tf_buf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
        tf_listen_ = std::make_shared<tf2_ros::TransformListener>(*tf_buf_);
        t_mount_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(2.0), [this] { imu_mount(); });
        if (sync_source_ == "topic") {
            sub_edge_ = create_subscription<sensor_msgs::msg::TimeReference>(
                "/sim/sync_edge", 10, [this](sensor_msgs::msg::TimeReference::ConstSharedPtr m) {
                    on_sync_edge((int64_t)m->header.stamp.sec * 1000000000 + m->header.stamp.nanosec);
                });
        } else if (sync_source_ == "gpio") {
            auto c = sync_gpio.rfind(':');
            edges_ = std::make_unique<EdgeReader>(
                sync_gpio.substr(0, c), (unsigned)std::stoul(sync_gpio.substr(c + 1)), sync_clock,
                [this](int64_t t) { on_sync_edge(t); }, [this](const std::string& s) { RCLCPP_WARN(get_logger(), "%s", s.c_str()); });
            edges_->start();
        }
        t_send_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate), [this] { send(); });
        t_report_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0), [this] { report(); });
        if (sd_on_) sd_resume_pending();
        if (bb_ || sd_on_)
            sub_record_ = create_subscription<std_msgs::msg::String>(
                "/mcu_link/record", rclcpp::QoS(1).transient_local(),
                [this](std_msgs::msg::String::ConstSharedPtr m) { on_record(m->data); });
        reader_ = std::thread(&McuLink::read_loop, this);
    }

    ~McuLink() override {
        running_ = false;
        if (reader_.joinable()) reader_.join();
        if (edges_) edges_->stop();
        {
            std::lock_guard<std::mutex> g(io_mtx_);
            tr_->close();
        }
        bb_.reset();                     // the writer drains the ring and closes the file
        for (auto& t : sd_writers_)
            if (t.joinable()) t.join();
    }

private:
    double now_s() { return now().seconds(); }

    // -- commands out ----------------------------------------------------------------------------------------------
    void on_cmd(const omni_interfaces::msg::McuCommand& m) {
        Request r;
        r.req_mode = m.req_mode, r.kid = m.kid, r.drive_mode = m.drive_mode, r.hold_yaw = m.hold_yaw;
        r.a = m.a, r.b = m.b, r.c = m.c, r.v_end = m.v_end, r.a_cap = m.a_cap, r.speed_cap = m.speed_cap;
        r.t_brake = m.t_brake, r.coast_s = m.coast_s, r.a_brake = m.a_brake, r.tilt = m.tilt, r.t_tilt = m.t_tilt;
        r.tilt_after = m.tilt_after, r.fly_rpm = m.fly_rpm, r.fire_seq = m.fire_seq;
        std::lock_guard<std::mutex> g(mtx_);
        req_ = r;
        t_req_ = now_s();
    }

    // -- traction control (traction.hpp) ------------------------------------------------------------------------------
    void declare_traction() {
        namespace P = params;
        TractionConfig& c = traction_.cfg;
        // each live: the parameter writes the core's value under the link's lock (the reader thread uses it)
        auto num = [&](const char* name, double* v) {
            live_->on(name, [this, v](const rclcpp::Parameter& p) {
                std::lock_guard<std::mutex> g(mtx_);
                *v = p.as_double();
            });
        };
        c.enable = P::flag(*this, "traction", true, "traction control: a lower acceleration while the wheels slip "
                           "speeding up (the console's Base settings set it)");
        live_->on("traction", [this](const rclcpp::Parameter& p) {
            std::lock_guard<std::mutex> g(mtx_);
            traction_.cfg.enable = p.as_bool();
        });
        c.slip_trigger = P::number(*this, "traction_slip", 0.08, 0.01, 1.0,
                                   "m/s: the wheels' disagreement (STATE.slip) that is a wheel slipping while speeding up");
        num("traction_slip", &c.slip_trigger);
        c.shortfall_trigger = P::number(*this, "traction_shortfall", 0.2, 0.0, 2.0,
                                        "m/s: the wheels this far ahead of the body by the IMU is all wheels slipping "
                                        "(0 = the IMU unused)");
        num("traction_shortfall", &c.shortfall_trigger);
        c.leak = P::number(*this, "traction_leak", 0.5, 0.05, 5.0, "s: the wheels' lead over the body leaks away over this");
        num("traction_leak", &c.leak);
        c.grip_tau = P::number(*this, "traction_grip_tau", 0.1, 0.01, 1.0,
                               "s: the window the body's acceleration (the grip a cut caps to) is measured over");
        num("traction_grip_tau", &c.grip_tau);
        c.min_accel = P::number(*this, "traction_min_accel", 0.6, 0.1, 5.0,
                                "m/s^2: the triggers count only while the command asks at least this much");
        num("traction_min_accel", &c.min_accel);
        c.persist = P::number(*this, "traction_persist", 0.02, 0.0, 0.5, "s: a trigger must hold this long (a bump doesn't)");
        num("traction_persist", &c.persist);
        c.cut = P::number(*this, "traction_cut", 0.7, 0.1, 1.0, "a slip cuts the cap to this x the acceleration asked");
        num("traction_cut", &c.cut);
        c.margin = P::number(*this, "traction_margin", 0.9, 0.3, 1.0,
                             "with the IMU, a cut caps at most this x the acceleration the body really reaches");
        num("traction_margin", &c.margin);
        c.a_min = P::number(*this, "traction_a_min", 0.8, 0.1, 5.0, "m/s^2: the lowest the cap goes");
        num("traction_a_min", &c.a_min);
        c.hold = P::number(*this, "traction_hold", 0.3, 0.0, 5.0, "s: a cut holds this long (and cuts are this far apart)");
        num("traction_hold", &c.hold);
        c.recover = P::number(*this, "traction_recover", 2.0, 0.1, 50.0, "m/s^2 per s: then the cap rises this fast");
        num("traction_recover", &c.recover);
        c.a_free = P::number(*this, "traction_a_free", 4.5, 1.0, 10.0,
                             "m/s^2: a cap above this is none (the firmware's own adult limit is 2.8-4.3)");
        num("traction_a_free", &c.a_free);
        c.filter_tau = P::number(*this, "traction_filter_tau", 0.02, 0.005, 0.5,
                                 "s: low-pass of the commanded and measured accelerations");
        num("traction_filter_tau", &c.filter_tau);
        c.lag = P::number(*this, "traction_lag", 0.02, 0.0, 0.2, "s: the body follows the command this late (speed loop)");
        num("traction_lag", &c.lag);
    }

    // the console's Base settings (latched JSON: enable, slip, shortfall, a_min, recover): set as the parameters, so
    // ros2 param get and the Settings page's ROS list show what is in force
    void on_traction_config(const std::string& text) {
        static const std::pair<const char*, const char*> NUMS[] = {
            {"slip", "traction_slip"}, {"shortfall", "traction_shortfall"}, {"a_min", "traction_a_min"},
            {"recover", "traction_recover"}};
        std::vector<rclcpp::Parameter> ps;
        try {
            Json j = Json::parse(text);
            if (j.has("enable")) ps.emplace_back("traction", j["enable"].boolean());
            for (auto& [k, name] : NUMS)
                if (j.has(k) && j[k].is_number()) ps.emplace_back(name, j[k].num());
        } catch (const std::exception& e) {
            RCLCPP_WARN(get_logger(), "/traction/config: %s", e.what());
            return;
        }
        for (const auto& p : ps) {
            auto r = set_parameter(p);
            if (!r.successful)
                RCLCPP_WARN(get_logger(), "/traction/config: %s refused: %s", p.get_name().c_str(), r.reason.c_str());
        }
    }

    // TF's base_link -> imu_link (robot_frames: the measured mount, else the as-built estimate); until it is there the
    // shortfall is off and STATE.slip alone counts
    void imu_mount() {
        try {
            auto tr = tf_buf_->lookupTransform("base_link", "imu_link", tf2::TimePointZero);
            const auto& q = tr.transform.rotation;
            std::lock_guard<std::mutex> g(mtx_);
            if (!traction_.has_mount())
                RCLCPP_INFO(get_logger(), "traction: the IMU at (%.3f, %.3f) m on base_link", tr.transform.translation.x,
                            tr.transform.translation.y);
            traction_.set_imu_mount(tr.transform.translation.x, tr.transform.translation.y, q.x, q.y, q.z, q.w);
        } catch (const std::exception&) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 30000,
                                 "traction: no base_link -> imu_link yet: the wheels' slip only (no IMU shortfall)");
        }
    }

    void publish_traction(const TractionStatus& s) {
        JsonObject j;
        j.boolean("enabled", s.enabled).boolean("active", s.active).number("cap", s.cap, 2).number("slip", s.slip, 3)
            .number("a_cmd", s.a_cmd, 2).number("a_meas", s.a_meas, 2).number("shortfall", s.shortfall, 2)
            .boolean("imu", s.imu).integer("events", s.events).string("last", s.last)
            .number("t_last", s.t_last, 3).number("t", t_trac_, 3);
        std_msgs::msg::String m;
        m.data = j.str();
        p_traction_->publish(m);
    }

    // -- the black box (blackbox.hpp) ------------------------------------------------------------------------------
    void declare_blackbox() {
        namespace P = params;
        bool on = P::flag(*this, "blackbox", true, "the MCU black box: every byte to and from the MCU, written beside a "
                          "flight recording (and kept in memory for blackbox_pre_s)", true);
        std::string dir = P::text(*this, "blackbox_dir", "~/omni_data/recordings",
                                  "where recordings and fault dumps go (the console's recordings_dir; ~ = $HOME)");
        BlackBoxConfig c;
        c.ring_bytes = (size_t)P::integer(*this, "blackbox_ring_kb", 1024, 64, 65536,
                                          "kB: the ring between the link's threads and the writer (a full ring drops "
                                          "and counts; ~40 kB/s fills 1 MB in ~25 s of a stalled disk)", true) * 1024;
        c.pre_s = P::number(*this, "blackbox_pre_s", 60.0, 0.0, 600.0,
                            "s: the last this-many seconds kept in memory and written first when a recording or a "
                            "fault dump starts (0 = none: nothing is taken between recordings)", true);
        c.pre_bytes = (size_t)P::integer(*this, "blackbox_pre_mb", 16, 1, 256, "MB: at most this much pre-roll", true) << 20;
        c.flush_ms = (int)P::integer(*this, "blackbox_flush_ms", 100, 10, 1000, "ms: the writer drains the ring this often",
                                     true);
        bb_max_s_ = P::number(*this, "blackbox_max_s", 360.0, 10.0, 3600.0,
                              "s: a recording's file closes by itself after this (the console's recorder stops at 300)", true);
        bb_fault_s_ = P::number(*this, "blackbox_fault_s", 10.0, 0.0, 120.0,
                                "s: a fault stop with no recording writes the pre-roll and this long after it to "
                                "<blackbox_dir>/faults (0 = never)", true);
        bb_fault_keep_ = (int)P::integer(*this, "blackbox_fault_keep", 20, 1, 500,
                                         "fault dumps kept in <blackbox_dir>/faults (the oldest go)", true);
        if (dir.rfind("~", 0) == 0) {
            const char* home = std::getenv("HOME");
            dir = std::string(home ? home : "") + dir.substr(1);
        }
        bb_dir_ = dir;
        if (on) bb_ = std::make_unique<BlackBox>(c);
        bb_pre_s_ = c.pre_s;
        sd_on_ = P::flag(*this, "sd_log", true, "the MCU's SD flight log (protocol 12): started and stopped with each "
                         "recording, pulled over this link once the robot is disarmed and written beside it as "
                         "<name>.sd.bin", true);
    }

    // -- the MCU's SD flight log (sd_fetch.hpp) ---------------------------------------------------------------------
    // jobs a stopped mcu_link left: <dir>/<name>.sd.pending ("index part"), finished now
    void sd_resume_pending() {
        std::error_code ec;
        for (const auto& e : std::filesystem::directory_iterator(bb_dir_, ec)) {
            std::string f = e.path().filename().string();
            const std::string ext = ".pending";
            if (f.size() <= ext.size() || f.compare(f.size() - ext.size(), ext.size(), ext) != 0) continue;
            std::ifstream in(e.path());
            int index = 0, part = 1;
            if (!(in >> index >> part) || index <= 0) continue;
            std::string stem = f.substr(0, f.size() - ext.size());         // NAME.sd or NAME.sd-K
            auto k = stem.rfind(".sd");
            if (k == std::string::npos) continue;
            SdJob j;
            j.name = stem.substr(0, k), j.dir = bb_dir_, j.index = (uint16_t)index, j.part = part;
            std::lock_guard<std::mutex> g(sd_mtx_);
            sd_.add_job(j);
            RCLCPP_INFO(get_logger(), "SD log: %s not pulled yet (LOG%04d): pulled once the robot is disarmed",
                        j.path().c_str(), index);
        }
    }

    // the 1 Hz report's share: pending markers for new jobs, finished files written off the link's threads
    void sd_housekeeping() {
        std::vector<SdJob> jobs;
        std::vector<SdDone> done;
        {
            std::lock_guard<std::mutex> g(sd_mtx_);
            jobs = sd_.take_new_jobs();
            done = sd_.take_done();
        }
        for (const SdJob& j : jobs) {
            std::ofstream(j.pending()) << j.index << " " << j.part << "\n";
            RCLCPP_INFO(get_logger(), "SD log: the MCU records LOG%04d for %s", j.index, j.path().c_str());
        }
        for (SdDone& d : done) {
            if (!d.ok) {
                RCLCPP_WARN(get_logger(), "SD log: gave up %s (LOG%04d): %s", d.job.path().c_str(), d.job.index,
                            d.note.c_str());
                std::error_code ec;
                std::filesystem::remove(d.job.pending(), ec);
                continue;
            }
            auto log = get_logger();
            sd_writers_.emplace_back([d = std::move(d), log] {
                std::string tmp = d.job.path() + ".part";
                std::ofstream f(tmp, std::ios::binary);
                f.write(reinterpret_cast<const char*>(d.data.data()), (std::streamsize)d.data.size());
                f.close();
                std::error_code ec;
                if (!f) {
                    RCLCPP_ERROR(log, "SD log: couldn't write %s", tmp.c_str());
                    return;
                }
                std::filesystem::rename(tmp, d.job.path(), ec);
                std::filesystem::remove(d.job.pending(), ec);
                RCLCPP_INFO(log, "SD log: %s (%.1f MB)%s%s", d.job.path().c_str(), d.data.size() / 1e6,
                            d.note.empty() ? "" : "; ", d.note.c_str());
            });
        }
    }

    BlackBoxHeader bb_header(const std::string& why) {
        BlackBoxHeader h;
        h.protocol_host = fw::PROTOCOL_VERSION;
        {
            std::lock_guard<std::mutex> g(mtx_);
            if (link_->has_info) {
                h.protocol_mcu = link_->info.protocol;
                h.build = std::string(link_->info.build, strnlen(link_->info.build, sizeof link_->info.build));
            }
        }
        JsonObject j;
        j.string("node", get_fully_qualified_name()).string("port", port_).string("why", why).number("pre_s", bb_pre_s_, 1);
        h.json = j.str();
        h.t_ros_ns = now().nanoseconds();
        return h;
    }

    // the console's flight recorder (latched JSON): {"name": NAME[, "dir": DIR]} starts DIR/NAME.mcu.bin, {"name": ""} stops
    void on_record(const std::string& text) {
        std::string name, dir = bb_dir_;
        try {
            Json j = Json::parse(text);
            if (j.has("name")) name = j["name"].str();
            if (j.has("dir") && !j["dir"].str().empty()) dir = j["dir"].str();
        } catch (const std::exception& e) {
            RCLCPP_WARN(get_logger(), "/mcu_link/record: %s", e.what());
            return;
        }
        if (name.empty()) {
            if (!bb_rec_.empty()) RCLCPP_INFO(get_logger(), "black box: %s closed", bb_rec_.c_str());
            if (!bb_rec_.empty() && bb_) bb_->stop();
            bb_rec_.clear();
            if (sd_on_) {
                std::lock_guard<std::mutex> g(sd_mtx_);
                sd_.record_stop(now_s());
            }
            return;
        }
        bool ok = name.size() <= 120 &&
                  std::all_of(name.begin(), name.end(), [](char ch) { return std::isalnum((unsigned char)ch) || ch == '_' || ch == '-'; });
        if (!ok) {
            RCLCPP_WARN(get_logger(), "/mcu_link/record: bad name '%s'", name.c_str());
            return;
        }
        if (name == bb_rec_) return;                 // the same request again (a latched repeat)
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        bb_rec_ = name, bb_fault_ = false, bb_rec_t_ = now_s();
        if (bb_) {
            std::string path = dir + "/" + name + ".mcu.bin";
            bb_->start(path, bb_header("recording " + name), bb_max_s_);
            RCLCPP_INFO(get_logger(), "black box: recording %s (with the last %.0f s)", path.c_str(), bb_pre_s_);
        }
        if (sd_on_) {                                // the MCU's own log: it stops by itself after blackbox_max_s too
            std::lock_guard<std::mutex> g(sd_mtx_);
            sd_.record_start(name, dir, (uint32_t)(bb_max_s_ * 1000.0), now_s());
        }
    }

    // a fault stop's dump: started from the 1 Hz report (the disk work off the reader thread), the pre-roll covers the wait
    void fault_dump() {
        if (!bb_) return;
        // a recording that closed by itself (its max_s, a failed open): no longer one, so fault dumps may start
        if (!bb_rec_.empty() && now_s() - bb_rec_t_ > 5.0 && !bb_->status().on) bb_rec_.clear();
        if (!bb_fault_pending_.exchange(false) || bb_fault_s_ <= 0 || !bb_rec_.empty()) return;
        if (bb_->status().on) return;                // a fault dump is still being written: it has this one
        std::string dir = bb_dir_ + "/faults";
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        std::vector<std::filesystem::path> old;
        for (const auto& e : std::filesystem::directory_iterator(dir, ec))
            if (e.path().extension() == ".bin") old.push_back(e.path());
        std::sort(old.begin(), old.end());
        for (size_t i = 0; i + (size_t)bb_fault_keep_ <= old.size(); ++i) std::filesystem::remove(old[i], ec);
        char stamp[32];
        std::time_t tt = std::time(nullptr);
        std::tm tm{};
        localtime_r(&tt, &tm);
        std::strftime(stamp, sizeof stamp, "%Y-%m-%d_%H%M%S", &tm);
        std::string path = dir + "/" + stamp + "_fault-stop.mcu.bin";
        bb_fault_ = true;
        bb_->start(path, bb_header("fault stop"), bb_fault_s_ + 1.0);   // + up to 1 s of this tick's wait
        RCLCPP_WARN(get_logger(), "black box: the fault stop's last %.0f s and next %.0f s to %s", bb_pre_s_, bb_fault_s_,
                    path.c_str());
    }

    void bb_mark(const std::string& text) {
        if (bb_) bb_->mark(now().nanoseconds(), text);
    }

    static bool finite(const Request& r) {
        for (double x : {r.a, r.b, r.c, r.v_end, r.a_cap, r.speed_cap, r.t_brake, r.coast_s, r.a_brake, r.tilt, r.t_tilt,
                         r.tilt_after, r.fly_rpm})
            if (!std::isfinite(x)) return false;
        return true;
    }

    void send() {
        if (!connected_) return;
        double now = now_s();
        std::vector<uint8_t> data;
        int64_t t_tx = 0;
        {
            std::lock_guard<std::mutex> g(mtx_);
            Request r = req_;
            if (now - t_req_ > cmd_timeout_) {  // nobody is asking: a ramped stop, still armed
                Request s;
                s.req_mode = req_.req_mode == fw::REQ_AUTO ? fw::REQ_AUTO : fw::REQ_DISARM;
                s.kid = req_.kid, s.fire_seq = req_.fire_seq;
                r = s;
            }
            if (!finite(r)) {                   // the MCU would drop it (and time out): send a ramped stop instead
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "/mcu/cmd with a non-finite value: stopping");
                Request s;
                s.req_mode = r.req_mode == fw::REQ_AUTO ? fw::REQ_AUTO : fw::REQ_DISARM;
                s.kid = r.kid, s.fire_seq = r.fire_seq;
                r = s;
            }
            if (link_->has_info && link_->info.protocol != fw::PROTOCOL_VERSION) {
                // other firmware: never arm it (it drops our CMDs anyway; this says why in the log)
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                      "MCU protocol %u, this host speaks %u: not arming (flash matching firmware)",
                                      (unsigned)link_->info.protocol, (unsigned)fw::PROTOCOL_VERSION);
                Request s;
                s.kid = r.kid;
                r = s;
            }
            // traction control: a request that speeds the base up while the wheels slip gets the lower cap
            if (r.drive_mode == fw::DRIVE_VEL_BODY) r.a_cap = traction_.a_cap_for(r.a, r.b, r.a_cap);
            t_tx = this->now().nanoseconds();
            data = link_->encode(to_command(r, link_->sync), t_tx);
        }
        if (bb_) bb_->push(t_tx, BB_TX, data.data(), data.size());      // the black box: O(1), never the disk
        // the SD logger's commands (start / stop, a transfer's GET and ACKs), after the CMD
        if (sd_on_) {
            std::vector<fw::LogCmdBody> lc;
            {
                std::lock_guard<std::mutex> g(sd_mtx_);
                lc = sd_.poll(now);
            }
            if (!lc.empty()) {
                std::lock_guard<std::mutex> g(mtx_);
                for (const auto& c : lc) {
                    auto f = link_->encode_log(c);
                    data.insert(data.end(), f.begin(), f.end());
                }
            }
        }
        std::lock_guard<std::mutex> g(io_mtx_);
        if (connected_ && !tr_->write(data.data(), data.size())) {
            RCLCPP_WARN(get_logger(), "MCU link write: %s", std::strerror(errno));
            connected_ = false;
        }
    }

    // -- the drive motors' and CAN1's health (DIAG, protocol 11, Dec 1) ---------------------------------------------
    // /mcu/diag (JSON, 10 Hz) for the console; a log line in words when something is off: which motor went quiet and
    // for how long, whether the others kept answering, what the CAN controller saw, and that the MCU's loop and its
    // link to this computer were alive
    void on_diag(const fw::DiagBody& d) {
        static const char* const W[4] = {"FL", "RL", "RR", "FR"};   // the firmware's wheel order (kinematics)
        static const char* const E[6] = {"bit-0", "bit-1", "ACK", "CRC", "form", "stuff"};
        static const char* const F[3] = {"error active", "error passive", "BUS OFF"};
        int nw = d.n_wheels > 4 ? 4 : d.n_wheels;
        auto arr = [](const uint16_t* v, int n) {
            std::string a = "[";
            for (int i = 0; i < n; ++i) a += (i ? ", " : "") + std::to_string(v[i]);
            return a + "]";
        };
        JsonObject j;
        j.integer("t_mcu_us", (int64_t)d.t_mcu_us).raw("rx_frames", arr(d.rx_frames, nw))
            .raw("max_gap_ms", arr(d.max_gap_ms, nw)).raw("gap_now_ms", arr(d.gap_now_ms, nw))
            .raw("silent_events", arr(d.silent_events, nw)).raw("can_err_ticks", arr(d.can_err_ticks, 6))
            .integer("tec", d.tec).integer("rec", d.rec).integer("fltconf", d.fltconf).integer("bus_off", d.bus_off)
            .integer("rx_overrun", d.rx_overrun).integer("tx_full", d.tx_full).integer("rx_other", d.rx_other)
            .integer("rx_total", d.rx_total).integer("tick_max_us", d.tick_max_us).integer("cmd_age_ms", d.cmd_age_ms)
            .integer("reset_cause", d.reset_cause).string("reset_text", reset_text(d.reset_cause));
        if (!diag_seen_ || d.t_mcu_us < last_diag_t_) {               // a boot: say why the MCU (re)started
            {
                std::lock_guard<std::mutex> g(mtx_);
                last_reset_ = reset_text(d.reset_cause);
            }
            RCLCPP_WARN(get_logger(), "MCU up %.1f s; it last reset because of: %s (SRC_SRSR 0x%x)", d.t_mcu_us * 1e-6,
                        reset_text(d.reset_cause).c_str(), d.reset_cause);
        }
        last_diag_t_ = d.t_mcu_us;
        std_msgs::msg::String m;
        m.data = j.str();
        p_diag_->publish(m);

        bool newly_silent = false;
        for (int i = 0; i < nw; ++i)
            if (diag_seen_ && d.silent_events[i] > diag_silent_[i]) newly_silent = true;
        int errs = 0;
        for (int k = 0; k < 6; ++k) errs += d.can_err_ticks[k];
        int worst_gap = 0;
        for (int i = 0; i < nw; ++i) worst_gap = std::max<int>(worst_gap, d.max_gap_ms[i]);
        bool odd = newly_silent || worst_gap > 20 || errs || d.fltconf || d.rx_overrun || d.tx_full ||
                   (diag_seen_ && d.bus_off > diag_bus_off_);
        double now = this->now().seconds();
        if (odd && (newly_silent || now - t_diag_log_ >= 1.0)) {
            t_diag_log_ = now;
            std::string w;
            for (int i = 0; i < nw; ++i) {
                char b[96];
                bool quiet = d.max_gap_ms[i] > 20;
                std::snprintf(b, sizeof b, "%s%s %u frames%s", i ? ", " : "", W[i], d.rx_frames[i],
                              quiet ? "" : "");
                w += b;
                if (quiet) {
                    std::snprintf(b, sizeof b, " (QUIET %u ms%s)", d.max_gap_ms[i],
                                  d.silent_events[i] > diag_silent_[i] && diag_seen_ ? ", went silent" : "");
                    w += b;
                }
            }
            std::string e;
            for (int k = 0; k < 6; ++k)
                if (d.can_err_ticks[k]) e += (e.empty() ? "" : ", ") + std::to_string(d.can_err_ticks[k]) + " " + E[k];
            char tail[256];
            std::snprintf(tail, sizeof tail,
                          "; bus %s, TEC %u REC %u%s%s; lost frames %u, TX queue full %u, other ids %u; MCU loop max "
                          "%.1f ms, last CMD %s",
                          F[d.fltconf > 2 ? 2 : d.fltconf], d.tec, d.rec, e.empty() ? "" : ", errors in ticks: ",
                          e.c_str(), d.rx_overrun, d.tx_full, d.rx_other, d.tick_max_us * 1e-3,
                          d.cmd_age_ms == 0xFFFF ? "none yet" : (std::to_string(d.cmd_age_ms) + " ms ago").c_str());
            RCLCPP_WARN(get_logger(), "CAN health (last 100 ms): %s%s", w.c_str(), tail);
        }
        for (int i = 0; i < nw; ++i) diag_silent_[i] = d.silent_events[i];
        diag_bus_off_ = d.bus_off;
        diag_seen_ = true;
    }

    // -- messages in -----------------------------------------------------------------------------------------------
    void read_loop() {
        uint8_t buf[65536];
        while (running_ && rclcpp::ok()) {
            if (!connected_) {
                std::string err;
                {
                    std::lock_guard<std::mutex> g(io_mtx_);
                    tr_->close();
                    if (tr_->open(err)) {
                        connected_ = true;
                        RCLCPP_INFO(get_logger(), "MCU link up on %s", port_.c_str());
                        bb_mark("link up on " + port_);
                    }
                }
                if (!connected_) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "MCU link %s: %s", port_.c_str(), err.c_str());
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                }
                continue;
            }
            ssize_t n = tr_->read(buf, sizeof buf);
            if (n < 0) {
                int e = errno;
                std::string why = e ? std::strerror(e) : "closed";
                // the device itself went away (ENODEV / ENOTTY / EIO / ENOENT on a USB serial port): the MCU reset or
                // re-enumerated, or its USB cable or power dropped (Dec 1: a Teensy restarting every ~3 s read as
                // "Inappropriate ioctl for device")
                bool gone = e == ENODEV || e == ENOTTY || e == EIO || e == ENOENT || e == ENXIO;
                std::string what = gone ? "the MCU's USB device disappeared (it reset, or its USB cable or power "
                                          "dropped): " + why
                                        : why;
                {
                    std::lock_guard<std::mutex> g(mtx_);
                    last_error_ = what, ++drops_, after_drop_ = true;
                }
                RCLCPP_WARN(get_logger(), "MCU link lost: %s", what.c_str());
                bb_mark("link lost: " + what);
                connected_ = false;
                continue;
            }
            if (n == 0) continue;
            std::vector<Message> msgs;
            int64_t t_rx;
            {
                std::lock_guard<std::mutex> g(mtx_);
                t_rx = this->now().nanoseconds();
                msgs = link_->feed(buf, (size_t)n, t_rx);
            }
            // the black box: O(1), never the disk. Not while an SD log transfer runs (its bytes are the file's)
            if (bb_ && !sd_xfer_.load(std::memory_order_relaxed)) bb_->push(t_rx, BB_RX, buf, (size_t)n);
            for (const Message& m : msgs) {
                if (m.kind == Message::LOG_INFO || m.kind == Message::LOG_DATA || m.kind == Message::STATE) {
                    if (!sd_on_ && m.kind != Message::STATE) continue;
                    double t = now_s();
                    std::lock_guard<std::mutex> g(sd_mtx_);
                    if (m.kind == Message::LOG_INFO) sd_.on_info(m.log_info, t);
                    else if (m.kind == Message::LOG_DATA) sd_.on_data(m.log_head, m.log_data, t);
                    else sd_.on_mode(m.state.mode, t);
                    bool x = sd_.transferring();
                    if (x != sd_xfer_.load(std::memory_order_relaxed)) {
                        sd_xfer_ = x;
                        bb_mark(x ? "SD log transfer: the black box pauses" : "SD log transfer ended");
                    }
                    if (m.kind != Message::STATE) continue;
                }
                if (m.kind == Message::STATE) on_state(m.state, m.t_host);
                else if (m.kind == Message::IMU) on_imu(m.imu, m.t_host);
                else if (m.kind == Message::INFO) on_info(m.info, m.t_host);
                else if (m.kind == Message::DIAG) on_diag(m.diag);
                else on_time(m.time, m.t_host);
            }
        }
    }

    // -- time sync (design.md 10) ----------------------------------------------------------------------------------
    void on_sync_edge(int64_t t_ns) {
        {
            std::lock_guard<std::mutex> g(mtx_);
            link_->add_sync_edge(t_ns);
        }
        if (bb_) bb_->push(t_ns, BB_EDGE, nullptr, 0);
    }

    void on_time(const fw::TimeBody& e, double t_host) {
        if ((e.kind != fw::TE_CAM_TRIGGER && e.kind != fw::TE_CAM_STROBE) || std::isnan(t_host)) return;
        sensor_msgs::msg::TimeReference m;
        m.header.stamp = stamp_of(t_host);
        m.time_ref.sec = (int32_t)(e.t_mcu_us / 1000000);
        m.time_ref.nanosec = (uint32_t)((e.t_mcu_us % 1000000) * 1000);
        m.source = e.kind == fw::TE_CAM_TRIGGER ? "cam_trigger:" + std::to_string(e.seq)
                                                : "cam_strobe:" + std::to_string(e.seq) + ":" + std::to_string(e.value);
        p_tref_->publish(m);
    }

    void on_info(const fw::InfoBody& i, double t_host) {
        omni_interfaces::msg::McuInfo m;
        if (!std::isnan(t_host)) m.header.stamp = stamp_of(t_host);
        m.protocol = i.protocol;
        m.build = std::string(i.build, strnlen(i.build, sizeof i.build));
        m.rc_ok = i.rc_ok, m.rc_manual = i.rc_manual;
        for (int k = 0; k < 8; ++k) m.rc[k] = (float)(i.rc[k] / 1000.0);
        for (int k = 0; k < 4; ++k) m.motor_temp_c[k] = i.dm_t_rotor[k], m.driver_temp_c[k] = i.dm_t_mos[k];
        m.i_bus = i.i_bus;
        m.v_12 = i.v_12, m.i_12 = i.i_12;        // protocol 13: the 12 V and 19 V rails (the INA3221's CH2, CH3)
        m.v_19 = i.v_19, m.i_19 = i.i_19;
        p_info_->publish(m);
    }

    void on_state(const fw::StateBody& s, double t_host) {
        if (std::isnan(t_host)) return;
        ++n_state_;
        std::string mode = mode_name(s.mode);
        {
            std::lock_guard<std::mutex> g(mtx_);
            // its clock went back: the MCU restarted since the last STATE (watchdog, a crash, power or USB)
            if (has_state_ && s.t_mcu_us < last_state_.t_mcu_us) {     // its clock never goes back but at a reset
                ++mcu_restarts_;
                RCLCPP_WARN(get_logger(), "MCU restarted (restart %d): its clock went back from %.1f s to %.1f s. A reset by "
                            "its watchdog, a crash, or a power or USB dropout; it boots DISARMED",
                            mcu_restarts_, last_state_.t_mcu_us * 1e-6, s.t_mcu_us * 1e-6);
            } else if (has_state_ && after_drop_) {
                // back after a drop and its clock went on: the MCU never stopped, only its USB connection did
                ++usb_only_drops_;
                RCLCPP_WARN(get_logger(), "MCU link back: the MCU kept running (its clock went on, %.1f s), so only its USB "
                            "connection dropped (%d so far): the cable, the hub, or a power or ground disturbance on "
                            "the USB lines", s.t_mcu_us * 1e-6, usb_only_drops_);
            }
            after_drop_ = false;
            last_state_ = s, has_state_ = true;
            int ev = traction_.status().events;
            traction_.on_state(s.t_mcu_us * 1e-6, s.v_cmd_x, s.v_cmd_y, s.yaw, s.slip,
                               s.mode == MCU_MODE_AUTO && s.drive_mode == fw::DRIVE_VEL_BODY);
            trac_ = traction_.status();
            t_trac_ = s.t_mcu_us * 1e-6;
            if (trac_.events > ev)
                RCLCPP_INFO(get_logger(), "traction: %s while speeding up: acceleration capped at %.1f m/s^2",
                            trac_.last.c_str(), trac_.cap);
        }
        if (n_state_ % 20 == 0) publish_traction(trac_);
        constexpr uint16_t FAULT_STOP_BIT = 1u << 8;       // firmware.h F_FAULT_STOP (host_link FAULT_NAMES[8])
        if ((s.faults & FAULT_STOP_BIT) && !(last_faults_ & FAULT_STOP_BIT)) {
            // the fault stop's cause (firmware.h: held in the faults and dm_err while it latches)
            std::string f, w;
            for (auto& x : fault_names(s.faults)) f += (f.empty() ? "" : ", ") + x;
            for (int i = 0; i < 4; ++i)
                if (s.dm_err[i] >= 8) w += (w.empty() ? "" : ", ") + std::string("wheel ") + std::to_string(i + 1) +
                                           " (FL RL RR FR order) code " + std::to_string(s.dm_err[i]);
            RCLCPP_WARN(get_logger(), "MCU fault stop: %s%s%s", f.c_str(), w.empty() ? "" : "; ", w.c_str());
            bb_mark("fault stop: " + f + (w.empty() ? "" : "; " + w));
            bb_fault_pending_ = true;                    // report() starts a dump if nothing is recording
        }
        last_faults_ = s.faults;
        if (mode != last_mode_) {
            std::string f;
            for (auto& x : fault_names(s.faults)) f += (f.empty() ? "" : ", ") + x;
            RCLCPP_INFO(get_logger(), "MCU mode %s (faults: %s)", mode.c_str(), f.empty() ? "none" : f.c_str());
            last_mode_ = mode;
        }
        omni_interfaces::msg::McuState m;
        m.header.stamp = stamp_of(t_host);
        m.header.frame_id = "odom";
        m.t_mcu_us = s.t_mcu_us;
        m.mode = mode;
        m.profile = s.profile ? "kid" : "adult";
        m.drive_mode = s.drive_mode;
        m.feed_state = feed_state_name(s.feed_state);
        m.faults = fault_names(s.faults);
        for (int k = 0; k < 4; ++k) m.dm_err[k] = s.dm_err[k];
        m.x = s.x, m.y = s.y, m.yaw = s.yaw, m.vx = s.vx, m.vy = s.vy, m.wz = s.wz, m.slip = s.slip;
        m.roll = s.roll, m.pitch = s.pitch, m.v_cmd_x = s.v_cmd_x, m.v_cmd_y = s.v_cmd_y, m.w_cmd = s.w_cmd;
        m.fly_rpm[0] = s.fly_rpm[0], m.fly_rpm[1] = s.fly_rpm[1];
        m.fly_target_rpm = s.fly_target_rpm;
        m.fly_ready = s.fly_ready;
        m.tilt = s.tilt, m.tilt_cmd = s.tilt_cmd;
        m.ball_held = s.beams & 1;
        m.feed_exit_beam = s.beams & 2;
        m.fire_seq_done = s.fire_seq_done, m.fire_rejected = s.fire_rejected;
        m.v_bus = s.v_bus;
        for (int k = 0; k < 4; ++k)
            m.wheel_cmd[k] = s.wheel_cmd[k], m.wheel_vel[k] = s.wheel_vel[k], m.wheel_cur[k] = s.wheel_cur[k];
        m.rc_ok = s.rc_ok, m.rc_direct = s.rc_direct;            // protocol 10: mode_manager drives from the sticks
        for (int k = 0; k < 8; ++k) m.rc[k] = (float)(s.rc[k] / 1000.0);
        {
            std::lock_guard<std::mutex> g(mtx_);
            m.sync_rtt_ms = link_->sync.rtt_ns.value_or(0) * 1e-6;
        }
        p_state_->publish(m);
        if (n_state_ % 20 == 0) p_state10_->publish(m);
        if (n_state_ % 40 == 0) {              // 5 Hz: is the Base tab listening (samples start at once)
            want_samples_ = p_samples_->get_subscription_count() > 0;
            if (!want_samples_) samples_.clear();
        }
        if (want_samples_) {
            if (!has_t0_) t0_ = s.t_mcu_us, has_t0_ = true;
            for (double v : {(double)(s.t_mcu_us - t0_) * 1e-6, (double)s.vx, (double)s.vy, (double)s.wz,
                             (double)s.v_cmd_x, (double)s.v_cmd_y, (double)s.w_cmd, (double)s.slip, (double)s.roll,
                             (double)s.pitch, (double)s.yaw})
                samples_.push_back((float)v);
            for (int i = 0; i < 4; ++i) samples_.push_back(s.wheel_cmd[i]);      // c1..c4: each wheel asked (rad/s)
            for (int i = 0; i < 4; ++i) samples_.push_back(s.wheel_vel[i]);      // w1..w4: and measured
            for (int i = 0; i < 4; ++i) samples_.push_back(s.wheel_cur[i]);      // i1..i4: each motor's current (A)
            samples_.push_back((float)trac_.cap);                                // tc_cap: traction's cap (0 none)
            samples_.push_back((float)trac_.shortfall);                          // tc_short: what it sees, m/s^2
            if (n_state_ % 10 == 0) publish_samples();
        }
        if (n_state_ % 4) return;
        // odometry at 50 Hz, with a covariance that grows with speed and slip (as v10's bridge, estimator.EKF)
        double sp = std::hypot((double)s.vx, (double)s.vy);
        double sv = 0.01 + 0.02 * sp + 3.0 * s.slip;
        double sw = 0.02 + 0.05 * std::fabs((double)s.wz) + 3.0 * s.slip;
        const double T = 0.02, big = 1e3;
        odom_var_[0] += (sv * T) * (sv * T), odom_var_[1] += (sv * T) * (sv * T), odom_var_[2] += (sw * T) * (sw * T);
        nav_msgs::msg::Odometry o;
        o.header = m.header;
        o.child_frame_id = "base_link";
        o.pose.pose.position.x = s.x, o.pose.pose.position.y = s.y;
        double qz = std::sin((double)s.yaw / 2), qw = std::cos((double)s.yaw / 2);
        o.pose.pose.orientation.z = qz, o.pose.pose.orientation.w = qw;
        const double pv[6] = {odom_var_[0], odom_var_[1], big, big, big, odom_var_[2]};
        const double tv[6] = {sv * sv, sv * sv, big, big, big, sw * sw};
        for (int k = 0; k < 6; ++k) o.pose.covariance[k * 7] = pv[k], o.twist.covariance[k * 7] = tv[k];
        o.twist.twist.linear.x = s.vx, o.twist.twist.linear.y = s.vy, o.twist.twist.angular.z = s.wz;
        p_odom_->publish(o);
        if (publish_tf_) {
            geometry_msgs::msg::TransformStamped tr;
            tr.header = m.header;
            tr.child_frame_id = "base_link";
            tr.transform.translation.x = s.x, tr.transform.translation.y = s.y;
            tr.transform.rotation.z = qz, tr.transform.rotation.w = qw;
            tf_->sendTransform(tr);
        }
    }

    void on_imu(const fw::ImuBody& i, double t_host) {
        if (std::isnan(t_host)) return;
        sensor_msgs::msg::Imu m;
        m.header.stamp = stamp_of(t_host);
        m.header.frame_id = "imu_link";
        m.orientation.w = i.quat[0], m.orientation.x = i.quat[1], m.orientation.y = i.quat[2], m.orientation.z = i.quat[3];
        const double rp = (0.5 * DEG) * (0.5 * DEG);     // roll / pitch (est), yaw drifts (game rotation vector)
        m.orientation_covariance = {rp, 0, 0, 0, rp, 0, 0, 0, (1.0 * DEG) * (1.0 * DEG)};
        m.angular_velocity.x = i.gyro[0], m.angular_velocity.y = i.gyro[1], m.angular_velocity.z = i.gyro[2];
        const double g = 0.01 * DEG * std::sqrt(200.0), b = 0.5 / 60 * DEG;      // BNO085 (est, as sensors.py)
        const double sg = g * g + b * b;
        m.angular_velocity_covariance = {sg, 0, 0, 0, sg, 0, 0, 0, sg};
        m.linear_acceleration.x = i.accel[0], m.linear_acceleration.y = i.accel[1], m.linear_acceleration.z = i.accel[2];
        const double na = 150e-6 * 9.81 * std::sqrt(200.0);
        const double sa = na * na + 0.1 * 0.1;
        m.linear_acceleration_covariance = {sa, 0, 0, 0, sa, 0, 0, 0, sa};
        p_imu_->publish(m);
        const double q[4] = {i.quat[0], i.quat[1], i.quat[2], i.quat[3]};
        const double gy[3] = {i.gyro[0], i.gyro[1], i.gyro[2]}, ac[3] = {i.accel[0], i.accel[1], i.accel[2]};
        std::lock_guard<std::mutex> lk(mtx_);
        traction_.on_imu(i.t_mcu_us * 1e-6, q, gy, ac);
    }

    void publish_samples() {
        size_t n = samples_.size() / N_COLS;
        if (!n) return;
        std_msgs::msg::Float32MultiArray m;
        m.layout.dim.resize(2);
        m.layout.dim[0].label = "rows", m.layout.dim[0].size = (uint32_t)n, m.layout.dim[0].stride = (uint32_t)samples_.size();
        m.layout.dim[1].label = SAMPLE_COLS, m.layout.dim[1].size = N_COLS, m.layout.dim[1].stride = N_COLS;
        m.data.swap(samples_);
        samples_.clear();
        p_samples_->publish(m);
    }

    void report() {
        fault_dump();
        if (sd_on_) sd_housekeeping();
        JsonObject d, c;
        {
            std::lock_guard<std::mutex> g(mtx_);
            const LinkStats& st = link_->stats;
            d.boolean("connected", connected_).string("port", port_).integer("states", st.states)
                .integer("drops", drops_).integer("mcu_restarts", mcu_restarts_).string("last_reset", last_reset_)
                .integer("usb_only_drops", usb_only_drops_);
            if (last_error_.empty()) d.null("last_error");
            else d.string("last_error", last_error_);
            d
                .integer("imus", st.imus).integer("cmds", st.cmds).integer("errors", st.errors)
                .number("rtt_ms", link_->sync.rtt_ns.value_or(0) * 1e-6, 3);
            if (has_state_) {
                d.string("mode", mode_name(last_state_.mode)).strings("faults", fault_names(last_state_.faults))
                    .integer("mcu_rx_errors", last_state_.rx_errors)
                    .integer("mcu_cmd_rejected", last_state_.cmd_rejected)
                    .integer("mcu_tick_late", last_state_.tick_late)
                    .integer("mcu_tick_max_us", last_state_.tick_max_us);
            } else {
                d.null("mode").null("faults").null("mcu_rx_errors").null("mcu_cmd_rejected").null("mcu_tick_late")
                    .null("mcu_tick_max_us");
            }
            d.integer("infos", st.infos);
            if (link_->has_info) d.integer("protocol", link_->info.protocol);
            else d.null("protocol");
            d.integer("protocol_host", fw::PROTOCOL_VERSION);
            if (link_->has_info)
                d.string("fw_build", std::string(link_->info.build, strnlen(link_->info.build, sizeof link_->info.build)));
            else d.null("fw_build");
            std_msgs::msg::String cs;
            cs.data = link_->sync.status_json(sync_source_);
            p_clock_->publish(cs);
        }
        if (bb_) {                                   // the black box: what the console's recorder shows and keeps
            BlackBoxStatus b = bb_->status();
            JsonObject j;
            j.boolean("on", b.on).string("kind", !b.on ? "" : bb_fault_ ? "fault" : "recording")
                .string("name", bb_rec_).string("path", b.path).number("t", b.t, 1)
                .integer("bytes", (int64_t)b.bytes).integer("records", (int64_t)b.records)
                .integer("dropped", (int64_t)b.dropped).integer("pushed", (int64_t)b.pushed)
                .integer("ring_peak", (int64_t)b.ring_peak).number("pre_s", b.pre_s_held, 1).string("error", b.error);
            d.raw("blackbox", j.str());
        } else {
            d.null("blackbox");
        }
        if (sd_on_) {                                // the MCU's SD flight log: the card, the recording, the transfer
            SdFetchStatus s;
            {
                std::lock_guard<std::mutex> g(sd_mtx_);
                s = sd_.status();
            }
            static const char* const CARD[3] = {"none", "ready", "error"};
            static const char* const ST[3] = {"idle", "recording", "stopping"};
            JsonObject j;
            j.boolean("logger", s.logger).string("card", s.logger ? CARD[s.mcu.card % 3] : "")
                .string("state", s.logger ? ST[s.mcu.state % 3] : "").integer("index", s.mcu.index)
                .integer("bytes", s.mcu.size).integer("records", s.mcu.records).integer("dropped", s.mcu.dropped)
                .integer("ring_peak", s.mcu.ring_peak).integer("ring_cap", s.mcu.ring_cap)
                .integer("stall_ms", s.mcu.stall_ms).integer("block_ms", s.mcu.block_ms)
                .boolean("ready", s.mcu.prepared != 0).string("error", s.last_error).integer("jobs", (int64_t)s.jobs)
                .boolean("fetching", s.fetching).string("fetch_name", s.fetch_name).integer("held", s.held)
                .integer("total", s.total).integer("pulled", (int64_t)s.done_ok)
                .integer("given_up", (int64_t)s.done_failed);
            d.raw("sd", j.str());
        } else {
            d.null("sd");
        }
        std_msgs::msg::String ls;
        ls.data = d.str();
        p_link_->publish(ls);
    }

    std::unique_ptr<BlackBox> bb_;     // null with blackbox:=false
    std::string bb_dir_, bb_rec_;      // where files go; the recording's name ("" none)
    bool bb_fault_ = false;            // the open file is a fault dump
    std::atomic<bool> bb_fault_pending_{false};
    double bb_max_s_ = 360.0, bb_fault_s_ = 10.0, bb_pre_s_ = 60.0, bb_rec_t_ = 0.0;
    int bb_fault_keep_ = 20;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_record_;
    bool sd_on_ = true;                // the MCU's SD flight log (sd_log)
    SdFetch sd_;                       // under sd_mtx_: the reader thread feeds it, the send timer polls it
    std::mutex sd_mtx_;
    std::atomic<bool> sd_xfer_{false}; // a transfer runs: the black box pauses
    std::vector<std::thread> sd_writers_;
    std::string port_, sync_source_, last_mode_;
    bool publish_tf_ = true;
    double cmd_timeout_ = 0.3;
    std::unique_ptr<params::Live> live_;
    std::unique_ptr<HostLink> link_;
    std::unique_ptr<Transport> tr_;
    std::unique_ptr<EdgeReader> edges_;
    std::mutex mtx_;              // the link (its clock map), the request, the last state
    std::mutex io_mtx_;           // the transport's open / close / write
    std::atomic<bool> connected_{false}, running_{true};
    std::thread reader_;
    Request req_;
    double t_req_ = -1e18;
    fw::StateBody last_state_{};
    bool has_state_ = false;
    std::string last_error_;           // why the link last dropped (in words)
    int drops_ = 0, mcu_restarts_ = 0, usb_only_drops_ = 0;
    bool after_drop_ = false;          // the next STATE tells a restart (its clock went back) from a USB-only drop
    uint16_t last_faults_ = 0;
    int64_t n_state_ = 0;
    bool want_samples_ = false, has_t0_ = false;
    uint64_t t0_ = 0;
    std::vector<float> samples_;
    double odom_var_[3] = {0, 0, 0};
    Traction traction_;                // under mtx_: fed by the reader thread, read by send()
    TractionStatus trac_;              // its status at the last STATE (the reader thread's copy)
    double t_trac_ = 0.0;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr p_traction_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_traction_;
    std::shared_ptr<tf2_ros::Buffer> tf_buf_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listen_;
    rclcpp::TimerBase::SharedPtr t_mount_;

    rclcpp::Publisher<omni_interfaces::msg::McuState>::SharedPtr p_state_, p_state10_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr p_samples_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr p_odom_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr p_imu_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr p_link_, p_clock_, p_diag_;
    // DIAG's log: what changed since the last one, at most a line a second unless a motor newly went silent
    uint16_t diag_silent_[4]{}, diag_bus_off_ = 0;
    bool diag_seen_ = false;
    uint64_t last_diag_t_ = 0;
    std::string last_reset_;           // why the MCU last reset, in words (DIAG reset_cause)
    static std::string reset_text(uint32_t bits) {
        static const char* const T[9] = {"power-on or the reset pin", "a CPU lockup or software reset (a crash)", "",
                                         "a user reset", "its watchdog (the loop stalled 0.5 s)", "JTAG", "JTAG software",
                                         "watchdog 3", "over-temperature"};
        static const char* const ST[9] = {"", "reading USB from this computer", "reading CAN", "polling the IMU",
                                          "reading the other inputs", "the core's tick", "writing the outputs (CAN, "
                                          "serial buses)", "sending USB to this computer", "idle between ticks"};
        static const char* const PH[8] = {"off", "streaming", "waiting out a silence", "pulsing its reset",
                                          "waiting for it to come back from reset", "configuring its accelerometer",
                                          "waiting for its first data", "waiting to retry"};
        std::string s;
        for (int b = 0; b < 9; ++b)
            if ((bits & (1u << b)) && T[b][0]) s += (s.empty() ? "" : ", ") + std::string(T[b]);
        uint32_t st = (bits >> 16) & 0xFF, ph = (bits >> 24) & 0xFF;
        if (st && st < 9) {
            s += std::string(s.empty() ? "" : "; ") + "the loop was " + ST[st];
            if (st == 3 && ph < 8) s += std::string(" (the IMU ") + PH[ph] + ")";
        }
        return s.empty() ? "unknown" : s;
    }
    double t_diag_log_ = -1e9;
    rclcpp::Publisher<omni_interfaces::msg::McuInfo>::SharedPtr p_info_;
    rclcpp::Publisher<sensor_msgs::msg::TimeReference>::SharedPtr p_tref_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    rclcpp::Subscription<omni_interfaces::msg::McuCommand>::SharedPtr sub_cmd_;
    rclcpp::Subscription<sensor_msgs::msg::TimeReference>::SharedPtr sub_edge_;
    rclcpp::TimerBase::SharedPtr t_send_, t_report_;
};

}  // namespace omni

RCLCPP_COMPONENTS_REGISTER_NODE(omni::McuLink)
