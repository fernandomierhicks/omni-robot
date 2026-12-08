// omni::OmniFollower: a Nav2 controller plugin, the holonomic path follower of omni_follow.hpp (Nov 27; the console's
// Fast mode on a full map picks it per goal, nav2.yaml "FastFollow"). It takes Nav2's plan (into the robot's pose's
// frame through TF), caps the speed at tight spots from the local costmap (clear_costs / clear_speeds: the inflation's
// cost at a point of the plan ahead -> a top speed there), honours Nav2's speed limit (/speed_limit) and returns the
// velocity in the robot's body frame. Collisions are the lidar guard's (mode_manager); Nav2's goal and progress
// checkers work as for any controller. Parameters (<name>.): v_max, a_brake, a_lat, la_time, la_min, la_max,
// goal_kp, goal_turn_dist, turn_kp, turn_max, clear_costs, clear_speeds, lead_time, track_kp, track_max (a line).
// The racing line (Nov 27, racing_line.hpp; line true): on a new goal, or when Nav2's replanned route leaves the line
// by line_replan m (a door shut, a thing in the way) or the robot does, the plan is turned into the fastest line
// through the global costmap (line_costmap_topic: the saved map, its no-go zones and what the lidar marked; lethal
// and unknown cells are obstacles), and the follower drives that (omni_follow set_line); otherwise it keeps the line
// it has (Nav2 replans about every second along the same route) unless something now blocks it: every cycle the
// next line_check m of the line are checked on the local costmap (the lidar's marks at 5 Hz; inscribed or lethal
// cost, or line_check_cost and above where the line's own grid was free: something new beside the line, Dec 4) and,
// with each plan, the rest of it on the global costmap; a blocked line is rebuilt from Nav2's newest plan
// (NavFn plans round what the lidar marked), at once if that plan is newer than the line, else from the next one.
// Its parameters: a_acc, line_clear_min,
// line_max_shift, line_budget_ms, guard_radius / guard_buffer / guard_decel / guard_latency (the lidar guard's law
// as the line budgets it: mode_manager's guard_* plus a margin), line_speed_mask_topic / line_speed_scale (the
// console's speed zones, Nav2's SpeedFilter mask: data x scale m/s, 0 none: the line brakes before them), loc_cap_topic
// (Dec 7: omni_slam loc_monitor's /localization/speed_cap, Float32 m/s, 0 none: SLAM late or correcting a lot; the lower
// of it and Nav2's /speed_limit is the follower's limit while it is fresh, loc_cap_timeout; mode_manager enforces it too).
// <name>/line (nav_msgs/Path, latched): the line; <name>/state (std_msgs/String JSON, each cycle): x, y, s, off, v,
// vlim, why.
// Everything runs in the plan's frame (map); the robot's pose comes through TF.
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "omni_cpp/omni_follow.hpp"
#include "omni_cpp/racing_line.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace omni {

class OmniFollower : public nav2_core::Controller {
public:
    void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
                   std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
        node_ = parent;
        auto n = parent.lock();
        name_ = name, tf_ = tf, costmap_ = costmap;
        FollowConfig c;
        auto num = [&](const std::string& k, double def) {
            nav2_util::declare_parameter_if_not_declared(n, name + "." + k, rclcpp::ParameterValue(def));
            return n->get_parameter(name + "." + k).as_double();
        };
        c.v_max = num("v_max", c.v_max);
        c.a_brake = num("a_brake", c.a_brake);
        c.a_lat = num("a_lat", c.a_lat);
        c.la_time = num("la_time", c.la_time);
        c.la_min = num("la_min", c.la_min);
        c.la_max = num("la_max", c.la_max);
        c.goal_kp = num("goal_kp", c.goal_kp);
        c.goal_turn_dist = num("goal_turn_dist", c.goal_turn_dist);
        c.turn_kp = num("turn_kp", c.turn_kp);
        c.turn_max = num("turn_max", c.turn_max);
        c.lead_time = num("lead_time", c.lead_time);
        c.track_kp = num("track_kp", c.track_kp);
        c.track_max = num("track_max", c.track_max);
        nav2_util::declare_parameter_if_not_declared(n, name + ".clear_costs",
                                                     rclcpp::ParameterValue(std::vector<double>{200.0, 240.0, 253.0}));
        nav2_util::declare_parameter_if_not_declared(n, name + ".clear_speeds",
                                                     rclcpp::ParameterValue(std::vector<double>{1.0, 0.5, 0.25}));
        clear_costs_ = n->get_parameter(name + ".clear_costs").as_double_array();
        clear_speeds_ = n->get_parameter(name + ".clear_speeds").as_double_array();
        if (clear_costs_.size() != clear_speeds_.size()) throw std::invalid_argument(name + ": clear_costs and clear_speeds differ in length");
        core_ = OmniFollow(c);
        v_max_ = c.v_max;
        auto flag = [&](const std::string& k, bool def) {
            nav2_util::declare_parameter_if_not_declared(n, name + "." + k, rclcpp::ParameterValue(def));
            return n->get_parameter(name + "." + k).as_bool();
        };
        auto text = [&](const std::string& k, const std::string& def) {
            nav2_util::declare_parameter_if_not_declared(n, name + "." + k, rclcpp::ParameterValue(def));
            return n->get_parameter(name + "." + k).as_string();
        };
        line_on_ = flag("line", true);
        lc_.v_max = c.v_max, lc_.a_brake = c.a_brake, lc_.a_lat = c.a_lat;
        lc_.a_acc = num("a_acc", lc_.a_acc);
        core_.cfg.a_acc = lc_.a_acc;       // the follower's own rise limit too (the smooth profile)
        core_.cfg.period = num("period", core_.cfg.period);
        lc_.clear_min = num("line_clear_min", lc_.clear_min);
        lc_.max_shift = num("line_max_shift", lc_.max_shift);
        lc_.budget_ms = num("line_budget_ms", lc_.budget_ms);
        lc_.smooth = num("line_smooth", lc_.smooth);
        lc_.guard_floor = num("line_guard_floor", lc_.guard_floor);
        lc_.guard_radius = num("guard_radius", lc_.guard_radius);
        lc_.guard_buffer = num("guard_buffer", lc_.guard_buffer);
        lc_.guard_decel = num("guard_decel", lc_.guard_decel);
        lc_.guard_latency = num("guard_latency", lc_.guard_latency);
        replan_dev_ = num("line_replan", replan_dev_);
        check_dist_ = num("line_check", check_dist_);
        check_cost_ = (int)num("line_check_cost", check_cost_);
        std::string topic = text("line_costmap_topic", "/global_costmap/costmap");
        s_grid_ = n->create_subscription<nav_msgs::msg::OccupancyGrid>(
            topic, rclcpp::QoS(1).transient_local().reliable(), [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {
                std::lock_guard<std::mutex> lk(grid_mx_);
                grid_msg_ = m;
            });
        p_line_ = n->create_publisher<nav_msgs::msg::Path>(name + "/line", rclcpp::QoS(1).transient_local());
        p_state_ = n->create_publisher<std_msgs::msg::String>(name + "/state", 10);
        zone_scale_ = num("line_speed_scale", zone_scale_);
        std::string ztopic = text("line_speed_mask_topic", "/speed_filter_mask");
        s_zone_ = n->create_subscription<nav_msgs::msg::OccupancyGrid>(
            ztopic, rclcpp::QoS(1).transient_local().reliable(), [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {
                std::lock_guard<std::mutex> lk(grid_mx_);
                zone_msg_ = m;
            });
        std::string ltopic = text("loc_cap_topic", "/localization/speed_cap");
        loc_timeout_ = num("loc_cap_timeout", loc_timeout_);
        if (!ltopic.empty())
            s_loc_ = n->create_subscription<std_msgs::msg::Float32>(ltopic, 5, [this](std_msgs::msg::Float32::ConstSharedPtr m) {
                loc_cap_ = m->data;
                t_loc_ = clock_->now().seconds();
            });
        logger_ = n->get_logger();
        params_ = n->add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& ps) {
            rcl_interfaces::msg::SetParametersResult r;
            r.successful = true;
            for (const auto& p : ps) {
                const std::string& k = p.get_name();
                if (k.rfind(name_ + ".", 0) != 0 || p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) continue;
                double v = p.as_double();
                std::string f = k.substr(name_.size() + 1);
                FollowConfig& c = core_.cfg;
                if (f == "v_max") {
                    if (std::fabs(v - lc_.v_max) > 1e-6) goal_ = {1e9, 1e9};   // Nav2's next plan makes a new line
                    c.v_max = v, v_max_ = v, lc_.v_max = v;
                }
                else if (f == "a_brake") c.a_brake = v, lc_.a_brake = v, goal_ = {1e9, 1e9};   // a new line too
                else if (f == "a_lat") c.a_lat = v, lc_.a_lat = v, goal_ = {1e9, 1e9};
                else if (f == "a_acc") c.a_acc = v, lc_.a_acc = v, goal_ = {1e9, 1e9};
                else if (f == "la_time") c.la_time = v;
                else if (f == "la_min") c.la_min = v;
                else if (f == "la_max") c.la_max = v;
                else if (f == "goal_kp") c.goal_kp = v;
                else if (f == "lead_time") c.lead_time = v;
                else if (f == "track_kp") c.track_kp = v;
                else if (f == "track_max") c.track_max = v;
                else if (f == "line_budget_ms") lc_.budget_ms = v;
                else if (f == "line_smooth") lc_.smooth = v;
                else if (f == "line_guard_floor") lc_.guard_floor = v;
                else if (f == "line_clear_min") lc_.clear_min = v;
                else if (f == "line_max_shift") lc_.max_shift = v;
            }
            return r;
        });
    }
    void cleanup() override {}
    void activate() override { p_line_->on_activate(), p_state_->on_activate(); }
    void deactivate() override { p_line_->on_deactivate(), p_state_->on_deactivate(); }

    void setPlan(const nav_msgs::msg::Path& path) override { plan_ = path; plan_dirty_ = true; }

    geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped& pose,
                                                             const geometry_msgs::msg::Twist& vel,
                                                             nav2_core::GoalChecker*) override {
        if (plan_.poses.empty()) throw std::runtime_error("OmniFollower: no plan");
        // the robot in the plan's frame (map), and the way from it to the local costmap's frame (the clearance caps)
        const std::string& pf = plan_.header.frame_id;
        geometry_msgs::msg::TransformStamped to_plan, to_cm;
        try {
            to_plan = tf_->lookupTransform(pf, pose.header.frame_id, tf2::TimePointZero);
            to_cm = tf_->lookupTransform(costmap_->getGlobalFrameID(), pf, tf2::TimePointZero);
        } catch (const std::exception& e) {
            throw std::runtime_error(std::string("OmniFollower: ") + e.what());
        }
        double ty = tf2::getYaw(to_plan.transform.rotation), tc = std::cos(ty), ts = std::sin(ty);
        double px = pose.pose.position.x, py = pose.pose.position.y;
        double x = tc * px - ts * py + to_plan.transform.translation.x;
        double y = ts * px + tc * py + to_plan.transform.translation.y;
        double yaw = tf2::getYaw(pose.pose.orientation) + ty;
        if (plan_dirty_) {
            std::vector<P2> pts;
            pts.reserve(plan_.poses.size());
            for (const auto& p : plan_.poses) pts.push_back({p.pose.position.x, p.pose.position.y});
            double goal_yaw = tf2::getYaw(plan_.poses.back().pose.orientation);
            double cy = std::cos(yaw), sy = std::sin(yaw);
            P2 v0{cy * vel.linear.x - sy * vel.linear.y, sy * vel.linear.x + cy * vel.linear.y};
            use_plan(pts, goal_yaw, x, y, v0, pf);
            plan_dirty_ = false;
        }
        double gy = tf2::getYaw(to_cm.transform.rotation), gc = std::cos(gy), gs = std::sin(gy);
        double gx0 = to_cm.transform.translation.x, gy0 = to_cm.transform.translation.y;
        auto* cm = costmap_->getCostmap();
        auto cap = [&](double qx, double qy) {
            unsigned int mx, my;
            if (!cm->worldToMap(gc * qx - gs * qy + gx0, gs * qx + gc * qy + gy0, mx, my)) return core_.cfg.v_max;
            double cost = cm->getCost(mx, my), v = core_.cfg.v_max;
            if (cost >= 255.0) return v;               // unknown: the plan's own business
            for (size_t k = 0; k < clear_costs_.size(); ++k)
                if (cost >= clear_costs_[k]) v = std::min(v, clear_speeds_[k]);
            return v;
        };
        if (core_.is_line() && line_blocked_local(cm, gc, gs, gx0, gy0)) {
            if (!want_line_)
                RCLCPP_INFO(logger_, "racing line: blocked ahead (the local costmap): a new line from Nav2's plan");
            want_line_ = true;
            if (rclcpp::Time(plan_.header.stamp) != line_plan_stamp_) {   // a newer plan than the line's: use it now
                std::vector<P2> pts;
                for (const auto& p : plan_.poses) pts.push_back({p.pose.position.x, p.pose.position.y});
                double cy0 = std::cos(yaw), sy0 = std::sin(yaw);
                P2 v0{cy0 * vel.linear.x - sy0 * vel.linear.y, sy0 * vel.linear.x + cy0 * vel.linear.y};
                use_plan(pts, tf2::getYaw(plan_.poses.back().pose.orientation), x, y, v0, pf);
            }
        }
        double limit = speed_limit_;                   // Nav2's, and the localization's while fresh (0: none)
        float lc = loc_cap_;
        if (lc > 0.0f && clock_->now().seconds() - t_loc_ < loc_timeout_ && (limit <= 0.0 || lc < limit))
            limit = lc;
        FollowCmd f = core_.step(x, y, yaw, limit, cap);
        if (p_state_->is_activated()) {
            std_msgs::msg::String st;
            char buf[256];
            std::snprintf(buf, sizeof buf,
                          "{\"x\": %.3f, \"y\": %.3f, \"s\": %.2f, \"off\": %.3f, \"v\": %.3f, \"vlim\": %.3f, "
                          "\"left\": %.2f, \"limit\": %.2f, \"why\": \"%s\"}",
                          x, y, f.s, f.off, f.speed, f.vlim, f.goal_dist, limit, f.why.c_str());
            st.data = buf;
            p_state_->publish(st);
        }
        geometry_msgs::msg::TwistStamped out;
        out.header.frame_id = costmap_->getBaseFrameID();
        out.header.stamp = pose.header.stamp;
        double cy = std::cos(yaw), sy = std::sin(yaw);
        out.twist.linear.x = cy * f.vx + sy * f.vy;
        out.twist.linear.y = -sy * f.vx + cy * f.vy;
        out.twist.angular.z = f.wz;
        return out;
    }

    void setSpeedLimit(const double& limit, const bool& percentage) override {
        if (limit <= 0.0 || limit >= 100.0 * (percentage ? 1.0 : 1e9)) speed_limit_ = 0.0;
        else speed_limit_ = percentage ? limit / 100.0 * v_max_ : limit;
    }

private:
    static double dist_to(const std::vector<P2>& line, P2 p) {
        double best = 1e18;
        for (size_t j = 0; j + 1 < line.size(); ++j) {
            double ex = line[j + 1].x - line[j].x, ey = line[j + 1].y - line[j].y, L2 = ex * ex + ey * ey;
            double u = L2 > 1e-12 ? std::clamp(((p.x - line[j].x) * ex + (p.y - line[j].y) * ey) / L2, 0.0, 1.0) : 0.0;
            best = std::min(best, std::hypot(line[j].x + u * ex - p.x, line[j].y + u * ey - p.y));
        }
        return best;
    }

    // the line's next line_check m on the local costmap (from 0.3 m ahead: the robot's own cell): inscribed or lethal
    bool line_blocked_local(nav2_costmap_2d::Costmap2D* cm, double gc, double gs, double gx0, double gy0) const {
        const auto& L = core_.points();
        size_t k0 = core_.nearest();
        double s = 0.0;
        for (size_t k = k0 + 1; k < L.size() && s <= check_dist_; ++k) {
            s += std::hypot(L[k].x - L[k - 1].x, L[k].y - L[k - 1].y);
            if (s < 0.3) continue;
            unsigned int mx, my;
            if (!cm->worldToMap(gc * L[k].x - gs * L[k].y + gx0, gs * L[k].x + gc * L[k].y + gy0, mx, my)) break;
            unsigned char c = cm->getCost(mx, my);
            if (c == nav2_costmap_2d::NO_INFORMATION) continue;
            if (c >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) return true;
            // Dec 4 (v13 final: a person stopped 0.3 m beside the line; the robot kept the line and grazed their legs at
            // 0.9 m/s): something nearer the line than line_check_cost's distance that the grid the line was built on
            // didn't have (so a doorway it was planned through never counts)
            if (c >= check_cost_ && grid_keep_) {
                const auto& i = grid_keep_->info;
                int cx = (int)std::floor((L[k].x - i.origin.position.x) / i.resolution);
                int cy = (int)std::floor((L[k].y - i.origin.position.y) / i.resolution);
                if (cx >= 0 && cy >= 0 && cx < (int)i.width && cy < (int)i.height) {
                    int8_t was = grid_keep_->data[cy * i.width + cx];
                    // Nav2's OccupancyGrid: costs 1..252 -> 1 + 97 (c - 1) / 251, inscribed 99, lethal 100
                    if (was >= 0 && was < 1 + 97 * (check_cost_ - 1) / 251) return true;
                }
            }
        }
        return false;
    }

    // the rest of the line on the newest global costmap: a cell at inscribed or lethal (99 / 100)
    bool line_blocked_global() {
        nav_msgs::msg::OccupancyGrid::ConstSharedPtr m;
        {
            std::lock_guard<std::mutex> lk(grid_mx_);
            m = grid_msg_;
        }
        if (!m || m->info.resolution <= 0.0) return false;
        const auto& i = m->info;
        const auto& L = core_.points();
        for (size_t k = core_.nearest() + 3; k < L.size(); ++k) {
            int cx = (int)std::floor((L[k].x - i.origin.position.x) / i.resolution);
            int cy = (int)std::floor((L[k].y - i.origin.position.y) / i.resolution);
            if (cx < 0 || cy < 0 || cx >= (int)i.width || cy >= (int)i.height) continue;
            if (m->data[cy * i.width + cx] >= 99) return true;
        }
        return false;
    }

    // a new plan from Nav2: keep the line while the route is the same, else make a new one (or drive the plan)
    void use_plan(const std::vector<P2>& pts, double goal_yaw, double x, double y, P2 v0, const std::string& frame) {
        P2 goal = pts.back();
        bool same_goal = core_.is_line() && std::hypot(goal.x - goal_.x, goal.y - goal_.y) < 0.05 &&
                         std::fabs(goal_yaw - goal_yaw_) < 0.05;
        if (line_on_ && same_goal) {
            bool off = want_line_ || dist_to(core_.points(), {x, y}) > replan_dev_;
            for (size_t k = 0; k < pts.size() && !off; k += 5) off = dist_to(core_.points(), pts[k]) > replan_dev_;
            if (!off && line_blocked_global()) {
                off = true;
                RCLCPP_INFO(logger_, "racing line: blocked (the global costmap): a new line from Nav2's plan");
            }
            if (!off) return;                           // the same route, still clear: keep the line
        }
        want_line_ = false;
        line_plan_stamp_ = rclcpp::Time(plan_.header.stamp);
        goal_ = goal, goal_yaw_ = goal_yaw;
        nav_msgs::msg::OccupancyGrid::ConstSharedPtr m, zm;
        {
            std::lock_guard<std::mutex> lk(grid_mx_);
            m = grid_msg_, zm = zone_msg_;
        }
        if (!line_on_ || !m || m->header.frame_id != frame) {
            if (line_on_)
                RCLCPP_WARN_THROTTLE(logger_, *clock_, 10000, "OmniFollower: no costmap in %s: following the plan",
                                     frame.c_str());
            core_.set_path(pts, goal_yaw);
            return;
        }
        if (m.get() != grid_built_) {                  // the costmap changed since the last line: its clearances
            const auto& info = m->info;
            std::vector<uint8_t> occ(m->data.size());
            for (size_t i = 0; i < occ.size(); ++i) occ[i] = (m->data[i] >= 100 || m->data[i] < 0) ? 1 : 0;
            grid_ = ClearGrid(occ, info.width, info.height, info.resolution, info.origin.position.x,
                              info.origin.position.y);
            grid_built_ = m.get();
            grid_keep_ = m;
        }
        auto t0 = std::chrono::steady_clock::now();
        std::function<double(double, double)> zone;
        if (zm && zm->header.frame_id == frame && zm->info.resolution > 0.0) {
            double sc = zone_scale_;
            zone = [zm, sc](double qx, double qy) {
                const auto& i = zm->info;
                int cx = (int)std::floor((qx - i.origin.position.x) / i.resolution);
                int cy = (int)std::floor((qy - i.origin.position.y) / i.resolution);
                if (cx < 0 || cy < 0 || cx >= (int)i.width || cy >= (int)i.height) return 0.0;
                int8_t d = zm->data[cy * i.width + cx];
                return d > 0 ? d * sc : 0.0;
            };
        }
        Line ln = racing_line(pts, v0, grid_, lc_, zone);
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        core_.set_line(ln.pts, ln.vlim, goal_yaw);
        RCLCPP_INFO(logger_, "racing line: %.1f m, %.2f s by the model (the plan %.2f s), %d moves, %.0f ms",
                    ln.pts.size() > 1 ? (ln.pts.size() - 1) * lc_.ds : 0.0, ln.time, ln.time_plan, ln.moves, ms);
        nav_msgs::msg::Path path;
        path.header.frame_id = frame;
        path.header.stamp = plan_.header.stamp;
        for (const auto& p : ln.pts) {
            geometry_msgs::msg::PoseStamped ps;
            ps.header = path.header;
            ps.pose.position.x = p.x, ps.pose.position.y = p.y;
            ps.pose.orientation.w = 1.0;
            path.poses.push_back(ps);
        }
        if (p_line_->is_activated()) p_line_->publish(path);
    }

    rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
    std::string name_;
    std::shared_ptr<tf2_ros::Buffer> tf_;
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr params_;
    OmniFollow core_;
    nav_msgs::msg::Path plan_;
    bool plan_dirty_ = false;
    // the racing line
    bool line_on_ = true;
    LineConfig lc_;
    double replan_dev_ = 0.5;
    double check_dist_ = 4.0;                      // m of the line ahead checked on the local costmap each cycle
    int check_cost_ = 190;                         // local cost (inflation) a new obstacle near the line must reach (253: off)
    bool want_line_ = false;                       // the line is blocked: the next plan makes a new one
    rclcpp::Time line_plan_stamp_{0, 0, RCL_ROS_TIME};   // the plan the line came from
    P2 goal_{1e9, 1e9};
    double goal_yaw_ = 0.0;
    std::mutex grid_mx_;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_msg_, grid_keep_;
    const nav_msgs::msg::OccupancyGrid* grid_built_ = nullptr;
    ClearGrid grid_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr s_grid_;
    rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr p_line_;
    rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr p_state_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr s_zone_;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr zone_msg_;
    double zone_scale_ = 0.01;
    rclcpp::Logger logger_ = rclcpp::get_logger("omni_follower");
    rclcpp::Clock::SharedPtr clock_ = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
    double speed_limit_ = 0.0, v_max_ = 3.5;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr s_loc_;
    std::atomic<float> loc_cap_{0.0f};            // written by the subscription, read by the controller
    std::atomic<double> t_loc_{-1e9};
    double loc_timeout_ = 1.0;
    std::vector<double> clear_costs_, clear_speeds_;
};

}  // namespace omni

PLUGINLIB_EXPORT_CLASS(omni::OmniFollower, nav2_core::Controller)
