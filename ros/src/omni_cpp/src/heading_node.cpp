// heading_node: which way the robot faces while Nav2 drives (the core is heading.cpp), in C++.
// Sits between Nav2's velocity smoother and its collision monitor.
//
// Subscribes cmd_vel_shape (the smoother's output), /odometry/filtered (yaw and turn rate), /plan (the path left, and its
// last pose's orientation: the goal's heading, turned into the odom frame through TF's latest map -> odom).
// line_topic (the follower's racing line, latched): forward / axis face the path's way (heading.cpp path_course), the
// line when it ends at the plan's goal, else the plan, into odom at 5 Hz (Dec 2: facing each command's direction
// wiggled on slam_toolbox's pose steps).
// Publishes cmd_vel_smoothed: when agnostic each input unchanged, else the shaped command at `rate` Hz while Nav2's
// command is fresh. Parameters heading (agnostic | forward | spinning), spin_rate (rad/s), turn_max (rad/s), lead (s),
// rate (Hz), yaw_accel (rad/s^2); the console sets heading, spin_rate and turn_max at runtime. Wall time (steady clock):
// it needs no stamps.
//
// Square crossings (heading.cpp; Nov 27): the floor's edges for the core, in the odom frame every 0.2 s: the map's
// (/terrain/edges, std_msgs/String JSON from the console: {"frame", "edges": [{"points": [[x, y], ...], "height"}]})
// and, where Nav2's plan within cross_plan_look m crosses into or out of a STEP or LOW region of the height map's
// classes (/floor_obstacles/classes, class x 20), a 0.5 m edge across that spot, its normal from the region's local
// gradient, cross_height high (the class gives no height). A STEP (a level step, a ridge) counts; a LOW region (small
// things, toys) only with grid_low on and when it fills GRID_LOW_MIN of the 5 x 5 cells round the spot: the depth
// noise's LOW cells on a bare floor kept a crossing active 29% of a course tour and 17-25% of a home Explore, two
// thirds of it asking for a turn off the course (Nov 27, g8, he_n3 / he_f3 / he_f4), so grid_low is off by default. Parameters cross, cross_height, grid_edges, cross_plan_look.
// Publishes /heading/crossing (std_msgs/String JSON, with each edge update while any edge is near): the square heading
// it turns to (odom, rad; null: none), the edges given (odom: ax, ay, bx, by, height, source map | grid).
#include <chrono>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "omni_cpp/heading.hpp"
#include "omni_cpp/json_value.hpp"
#include "omni_cpp/params.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace omni {

constexpr int GRID_LOW_MIN = 6;                         // of the 25 cells round a LOW crossing (see the header)

class HeadingNode : public rclcpp::Node {
public:
    explicit HeadingNode(const rclcpp::NodeOptions& opt) : Node("heading_node", opt) {
        HeadingConfig c;
        namespace P = params;
        c.mode = P::text(*this, "heading", c.mode, "which way the robot faces on Nav2's path: agnostic | forward | axis | spinning",
                         false);
        c.spin_rate = P::number(*this, "spin_rate", c.spin_rate, -12.6, 12.6, "rad/s: spinning's turn rate (negative: clockwise)");
        c.turn_max = P::number(*this, "turn_max", c.turn_max, 0.1, 12.6, "rad/s: forward's top turn rate");
        c.lead = P::number(*this, "lead", c.lead, 0.0, 0.5, "s from here to the firmware acting on the command");
        c.yaw_accel = P::number(*this, "yaw_accel", c.yaw_accel, 0.5, 15.0, "rad/s^2: the turn rate's ramp");
        c.cross = P::flag(*this, "cross", c.cross, "turn the body square to floor edges on the way (live)");
        c.cross_height = P::number(*this, "cross_height", c.cross_height, 0.0, 0.1, "m: edges at least this high (live)");
        grid_edges_ = P::flag(*this, "grid_edges", true, "also the steps and ridges the height map sees on the plan (live)");
        grid_low_ = P::flag(*this, "grid_low", false, "and its low things (toys; noisy on a bare floor) (live)");
        c.goal_brake = P::number(*this, "goal_brake", c.goal_brake, 0.0, 5.0,
                                 "m/s^2: braking for the goal, every mode (0 = off) (live)");
        c.course_tau = P::number(*this, "course_tau", c.course_tau, 0.0, 3.0,
                                 "s: with no path, forward / axis face Nav2's velocity low-passed over this (0 = each command's) (live)");
        c.course_look = P::number(*this, "course_look", c.course_look, 0.2, 3.0,
                                  "m: forward / axis face the path's chord this far on from the nearest point (live)");
        c.course_look_time = P::number(*this, "course_look_time", c.course_look_time, 0.0, 3.0,
                                       "s of the speed: the chord at least this long (live)");
        c.path_reach = P::number(*this, "path_reach", c.path_reach, 0.1, 3.0,
                                 "m: the path gives the course while the robot is within this of it (live)");
        plan_look_ = P::number(*this, "cross_plan_look", 2.0, 0.2, 6.0, "m of Nav2's plan searched for them (live)");
        double rate = P::number(*this, "rate", 50.0, 5.0, 500.0, "Hz: the shaper's cycle", true);
        c.period = 1.0 / rate;
        if (!heading_mode_ok(c.mode)) throw std::invalid_argument("heading: one of agnostic, forward, axis, spinning");
        core_ = HeadingShaper(c);
        tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
        tfl_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
        params_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& ps) {
            rcl_interfaces::msg::SetParametersResult res;
            res.successful = true;
            for (auto& p : ps) {
                if (p.get_name() == "heading") {
                    std::string v = p.as_string();
                    if (!heading_mode_ok(v)) {
                        res.successful = false;
                        res.reason = "heading: one of agnostic, forward, spinning";
                        return res;
                    }
                    if (v != core_.cfg.mode) RCLCPP_INFO(get_logger(), "heading %s", v.c_str());
                    core_.cfg.mode = v;
                } else if (p.get_name() == "cross") {
                    core_.cfg.cross = p.as_bool();
                } else if (p.get_name() == "grid_edges") {
                    grid_edges_ = p.as_bool();
                } else if (p.get_name() == "grid_low") {
                    grid_low_ = p.as_bool();
                } else if (p.get_name() == "goal_brake") {
                    core_.cfg.goal_brake = p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? (double)p.as_int()
                                                                                                  : p.as_double();
                } else if (p.get_name() == "cross_height" || p.get_name() == "cross_plan_look") {
                    double v = p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? (double)p.as_int() : p.as_double();
                    (p.get_name() == "cross_height" ? core_.cfg.cross_height : plan_look_) = v;
                } else if (p.get_name() == "course_tau" || p.get_name() == "course_look" ||
                           p.get_name() == "course_look_time" || p.get_name() == "path_reach") {
                    double v = p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? (double)p.as_int() : p.as_double();
                    auto& c = core_.cfg;
                    (p.get_name() == "course_tau" ? c.course_tau : p.get_name() == "course_look" ? c.course_look
                     : p.get_name() == "course_look_time" ? c.course_look_time : c.path_reach) = v;
                } else if (p.get_name() == "yaw_accel") {
                    core_.cfg.yaw_accel = p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? (double)p.as_int()
                                                                                                 : p.as_double();
                } else if (p.get_name() == "spin_rate" || p.get_name() == "turn_max" || p.get_name() == "lead") {
                    double v = p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? (double)p.as_int() : p.as_double();
                    (p.get_name() == "spin_rate" ? core_.cfg.spin_rate : p.get_name() == "turn_max" ? core_.cfg.turn_max
                                                                                                   : core_.cfg.lead) = v;
                }
            }
            return res;
        });
        pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_smoothed", 10);
        s_cmd_ = create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel_shape", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
                publish(core_.on_cmd(t(), m->linear.x, m->linear.y, m->angular.z));
            });
        s_odom_ = create_subscription<nav_msgs::msg::Odometry>(
            "/odometry/filtered", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
                const auto& q = m->pose.pose.orientation;
                double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                core_.on_odom(t(), m->pose.pose.position.x, m->pose.pose.position.y, yaw, m->twist.twist.angular.z);
            });
        s_plan_ = create_subscription<nav_msgs::msg::Path>("/plan", 1, [this](nav_msgs::msg::Path::ConstSharedPtr m) {
            double len = 0;
            for (size_t i = 1; i < m->poses.size(); ++i)
                len += std::hypot(m->poses[i].pose.position.x - m->poses[i - 1].pose.position.x,
                                  m->poses[i].pose.position.y - m->poses[i - 1].pose.position.y);
            core_.on_plan(t(), len, goal_yaw(*m));
            plan_frame_ = m->header.frame_id.empty() ? "map" : m->header.frame_id;
            plan_.clear();
            for (const auto& p : m->poses) plan_.push_back({p.pose.position.x, p.pose.position.y});
        });
        rclcpp::QoS latched(1);
        latched.transient_local().reliable();
        std::string line_topic = P::text(*this, "line_topic", "/FastFollow/line",
                                         "omni::OmniFollower's racing line (latched): the course when it is the goal's",
                                         true);
        s_line_ = create_subscription<nav_msgs::msg::Path>(line_topic, latched, [this](nav_msgs::msg::Path::ConstSharedPtr m) {
            line_frame_ = m->header.frame_id.empty() ? "map" : m->header.frame_id;
            line_.clear();
            for (const auto& p : m->poses) line_.push_back({p.pose.position.x, p.pose.position.y});
        });
        s_edges_ = create_subscription<std_msgs::msg::String>(
            "/terrain/edges", latched, [this](std_msgs::msg::String::ConstSharedPtr m) { on_edges(m->data); });
        s_classes_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/floor_obstacles/classes", 1, [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) { classes_ = m; });
        p_cross_ = create_publisher<std_msgs::msg::String>("/heading/crossing", 5);
        edge_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] { update_edges(); });
        timer_ = create_wall_timer(std::chrono::duration<double>(c.period), [this] {
            double now = t();
            if (core_.active(now) && now - core_.t_out > 0.015) {      // not right after an input's own publish
                auto c = core_.step(now);
                if (c) publish(*c);
            }
        });
        RCLCPP_INFO(get_logger(), "heading %s", c.mode.c_str());
    }

private:
    void on_edges(const std::string& text) {
        try {
            Json j = Json::parse(text);
            edges_frame_ = j.get("frame").is_null() ? "map" : j["frame"].str();
            map_edges_.clear();
            const Json& es = j.get("edges");
            for (size_t k = 0; k < es.size(); ++k) {
                auto pts = es[k].get("points").rows();
                double h = es[k].get("height").is_null() ? 0.0 : es[k]["height"].num();
                for (size_t i = 1; i < pts.size(); ++i)
                    if (pts[i - 1].size() >= 2 && pts[i].size() >= 2)
                        map_edges_.push_back({pts[i - 1][0], pts[i - 1][1], pts[i][0], pts[i][1], h});
            }
            RCLCPP_INFO(get_logger(), "%zu floor edge segments from the map", map_edges_.size());
        } catch (const std::exception& e) {
            RCLCPP_WARN(get_logger(), "/terrain/edges: %s", e.what());
        }
    }

    // where the plan crosses into or out of a raised region (STEP, LOW) of the height map's classes: edges (map frame)
    std::vector<Edge> grid_crossings(double rx, double ry) const {
        std::vector<Edge> out;
        const auto& g = *classes_;
        int W = (int)g.info.width, H = (int)g.info.height;
        double res = g.info.resolution, ox = g.info.origin.position.x, oy = g.info.origin.position.y;
        auto raised = [&](int i, int j) {
            if (i < 0 || j < 0 || i >= H || j >= W) return false;
            int c = g.data[(size_t)i * W + j] / 20;
            return c == 2 || (grid_low_ && c == 3);         // STEP, LOW (height_map.py)
        };
        auto cell = [&](double x, double y) {
            return std::pair<int, int>{(int)std::floor((y - oy) / res), (int)std::floor((x - ox) / res)};
        };
        size_t k0 = 0;
        double best = 1e18;
        for (size_t k = 0; k < plan_.size(); ++k) {
            double d = std::hypot(plan_[k].first - rx, plan_[k].second - ry);
            if (d < best) best = d, k0 = k;
        }
        if (best > 1.0) return out;                         // a plan from elsewhere
        double along = 0.0;
        auto c0 = cell(plan_[k0].first, plan_[k0].second);
        bool prev = raised(c0.first, c0.second);
        for (size_t k = k0 + 1; k < plan_.size() && along < plan_look_ && out.size() < 3; ++k) {
            double x = plan_[k].first, y = plan_[k].second;
            along += std::hypot(x - plan_[k - 1].first, y - plan_[k - 1].second);
            auto c = cell(x, y);
            bool now = raised(c.first, c.second);
            if (now == prev) continue;
            prev = now;
            double gx = 0, gy = 0;                          // the region's gradient over 5 x 5 cells: its normal
            int cnt = 0;
            bool step = false;
            for (int di = -2; di <= 2; ++di)
                for (int dj = -2; dj <= 2; ++dj)
                    if (raised(c.first + di, c.second + dj)) {
                        gx += dj, gy += di, ++cnt;
                        int ii = c.first + di, jj = c.second + dj;
                        step = step || g.data[(size_t)ii * W + jj] / 20 == 2;
                    }
            if (!step && cnt < GRID_LOW_MIN) continue;      // a lone noise cell, not a thing
            double dx = x - plan_[k - 1].first, dy = y - plan_[k - 1].second, dl = std::max(1e-9, std::hypot(dx, dy));
            double n = std::hypot(gx, gy);
            double nx = n > 1.0 ? gx / n : dx / dl, ny = n > 1.0 ? gy / n : dy / dl;
            out.push_back({x - ny * 0.25, y + nx * 0.25, x + ny * 0.25, y - nx * 0.25, core_.cfg.cross_height});
        }
        return out;
    }

    void update_edges() {
        std::vector<Edge> es;
        size_t n_map = 0;
        try {
            if (!map_edges_.empty()) {
                auto tr = tf_->lookupTransform("odom", edges_frame_, tf2::TimePointZero);
                for (const auto& e : map_edges_) es.push_back(to_odom(tr, e));
                n_map = es.size();
            }
            if (grid_edges_ && classes_ && !plan_.empty()) {
                auto tr = tf_->lookupTransform("odom", plan_frame_, tf2::TimePointZero);
                auto rb = tf_->lookupTransform(plan_frame_, "base_link", tf2::TimePointZero);
                for (const auto& e : grid_crossings(rb.transform.translation.x, rb.transform.translation.y))
                    es.push_back(to_odom(tr, e));
            }
        } catch (const std::exception&) {
        }
        core_.set_edges(es);
        update_path();
        double now = t();
        auto want = core_.crossing_target(now);
        if (!want && !was_crossing_) return;
        was_crossing_ = (bool)want;
        Json j = Json::object(), arr = Json::array();
        j.set("want", want ? Json(*want) : Json());
        for (size_t k = 0; k < es.size(); ++k) {
            Json e = Json::floats({es[k].ax, es[k].ay, es[k].bx, es[k].by, es[k].height});
            e.push(Json(k < n_map ? "map" : "grid"));
            arr.push(e);
        }
        j.set("edges", arr);
        std_msgs::msg::String m;
        m.data = j.dump();
        p_cross_->publish(m);
    }

    // the path being driven, for the course (heading.cpp): the follower's racing line when it ends at the plan's goal
    // (the line of this goal), else NavFn's plan; into the odom frame through TF's latest map -> odom
    void update_path() {
        bool use_line = line_.size() >= 2 && !plan_.empty() &&
                        std::hypot(line_.back().first - plan_.back().first, line_.back().second - plan_.back().second) < 0.1;
        const auto& src = use_line ? line_ : plan_;
        const std::string& frame = use_line ? line_frame_ : plan_frame_;
        std::vector<std::pair<double, double>> pts;
        if (src.size() >= 2) {
            try {
                auto tr = tf_->lookupTransform("odom", frame, tf2::TimePointZero);
                const auto& q = tr.transform.rotation;
                double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                double c = std::cos(yaw), s = std::sin(yaw), tx = tr.transform.translation.x, ty = tr.transform.translation.y;
                pts.reserve(src.size());
                for (const auto& p : src) pts.push_back({c * p.first - s * p.second + tx, s * p.first + c * p.second + ty});
            } catch (const std::exception&) {
                pts.clear();
            }
        }
        core_.set_path(std::move(pts));
    }

    static Edge to_odom(const geometry_msgs::msg::TransformStamped& tr, const Edge& e) {
        const auto& q = tr.transform.rotation;
        double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        double c = std::cos(yaw), s = std::sin(yaw), tx = tr.transform.translation.x, ty = tr.transform.translation.y;
        return {c * e.ax - s * e.ay + tx, s * e.ax + c * e.ay + ty, c * e.bx - s * e.by + tx, s * e.bx + c * e.by + ty,
                e.height};
    }

    // the plan's last pose's heading (NavFn gives it the goal's orientation) in the odom frame, if TF has map -> odom
    std::optional<double> goal_yaw(const nav_msgs::msg::Path& m) {
        if (m.poses.empty()) return std::nullopt;
        auto yaw_of = [](const geometry_msgs::msg::Quaternion& q) {
            return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        };
        const auto& q = m.poses.back().pose.orientation;
        if (q.x == 0.0 && q.y == 0.0 && q.z == 0.0 && q.w == 0.0) return std::nullopt;
        std::string frame = m.header.frame_id.empty() ? "map" : m.header.frame_id;
        try {
            auto tr = tf_->lookupTransform("odom", frame, tf2::TimePointZero);
            return yaw_of(q) + yaw_of(tr.transform.rotation);
        } catch (const std::exception&) {
            return std::nullopt;
        }
    }

    static double t() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    void publish(const Cmd3& c) {
        geometry_msgs::msg::Twist m;
        m.linear.x = c.vx, m.linear.y = c.vy, m.angular.z = c.wz;
        pub_->publish(m);
    }

    HeadingShaper core_;
    bool grid_edges_ = true, grid_low_ = false, was_crossing_ = false;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr p_cross_;
    double plan_look_ = 2.0;
    std::string plan_frame_ = "map", edges_frame_ = "map";
    std::vector<std::pair<double, double>> plan_, line_;
    std::string line_frame_ = "map";
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr s_line_;
    std::vector<Edge> map_edges_;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr classes_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr s_edges_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr s_classes_;
    rclcpp::TimerBase::SharedPtr edge_timer_;
    std::shared_ptr<tf2_ros::Buffer> tf_;
    std::shared_ptr<tf2_ros::TransformListener> tfl_;
    OnSetParametersCallbackHandle::SharedPtr params_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr s_cmd_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr s_odom_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr s_plan_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace omni

RCLCPP_COMPONENTS_REGISTER_NODE(omni::HeadingNode)
