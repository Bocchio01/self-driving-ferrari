#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "ferrari_planning/hybrid_astar.hpp"
#include "ferrari_planning/path_direction.hpp"

using namespace ferrari_planning;

namespace
{
    double yawOf(const geometry_msgs::msg::Quaternion &q)
    {
        return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }

    CostGrid toCostGrid(const nav_msgs::msg::OccupancyGrid &msg)
    {
        CostGrid grid;
        grid.width = static_cast<int>(msg.info.width);
        grid.height = static_cast<int>(msg.info.height);
        grid.resolution = msg.info.resolution;
        grid.origin_x = msg.info.origin.position.x;
        grid.origin_y = msg.info.origin.position.y;
        grid.data = msg.data;
        return grid;
    }

    CostGrid crop(const CostGrid &grid, double min_x, double min_y, double max_x, double max_y)
    {
        int x0 = static_cast<int>(std::floor((min_x - grid.origin_x) / grid.resolution));
        int y0 = static_cast<int>(std::floor((min_y - grid.origin_y) / grid.resolution));
        int x1 = static_cast<int>(std::ceil((max_x - grid.origin_x) / grid.resolution));
        int y1 = static_cast<int>(std::ceil((max_y - grid.origin_y) / grid.resolution));
        x0 = std::clamp(x0, 0, grid.width);
        x1 = std::clamp(x1, 0, grid.width);
        y0 = std::clamp(y0, 0, grid.height);
        y1 = std::clamp(y1, 0, grid.height);

        CostGrid out;
        out.resolution = grid.resolution;
        out.width = x1 - x0;
        out.height = y1 - y0;
        out.origin_x = grid.origin_x + x0 * grid.resolution;
        out.origin_y = grid.origin_y + y0 * grid.resolution;
        out.data.resize(static_cast<size_t>(std::max(out.width, 0)) * std::max(out.height, 0));
        for (int y = 0; y < out.height; ++y)
        {
            std::copy_n(grid.data.begin() + static_cast<size_t>(y0 + y) * grid.width + x0, out.width, out.data.begin() + static_cast<size_t>(y) * out.width);
        }
        return out;
    }
}

class GlobalPlannerNode : public rclcpp::Node
{
public:
    GlobalPlannerNode() : Node("global_planner_node")
    {
        map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
        base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
        crop_margin_ = this->declare_parameter<double>("crop_margin", 5.0);
        max_failures_ = this->declare_parameter<int>("max_failures", 3);

        params_.wheelbase = this->declare_parameter<double>("wheelbase", params_.wheelbase);
        params_.max_steering_angle = this->declare_parameter<double>("max_steering_angle", params_.max_steering_angle);
        params_.step = this->declare_parameter<double>("step", params_.step);
        params_.goal_tolerance = this->declare_parameter<double>("goal_tolerance", params_.goal_tolerance);
        params_.use_goal_yaw = this->declare_parameter<bool>("use_goal_yaw", params_.use_goal_yaw);
        params_.goal_yaw_tolerance = this->declare_parameter<double>("goal_yaw_tolerance", params_.goal_yaw_tolerance);
        params_.steering_margin = this->declare_parameter<double>("steering_margin", params_.steering_margin);
        params_.cost_weight = this->declare_parameter<double>("cost_weight", params_.cost_weight);
        params_.max_expansions = this->declare_parameter<int>("max_expansions", params_.max_expansions);
        params_.reverse_penalty = this->declare_parameter<double>("reverse_penalty", params_.reverse_penalty);
        params_.switch_penalty = this->declare_parameter<double>("switch_penalty", params_.switch_penalty);
        relaxed_goal_tolerance_ = this->declare_parameter<double>("relaxed_goal_tolerance", 0.3);
        relaxed_goal_yaw_tolerance_ = this->declare_parameter<double>("relaxed_goal_yaw_tolerance", M_PI / 6.0);
        this->declare_parameter<bool>("allow_reverse", true);
        odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
        scan_timeout_s_ = this->declare_parameter<double>("costmap_timeout_s", 0.5);
        obstacle_memory_s_ = this->declare_parameter<double>("obstacle_memory_s", 8.0);
        replan_confirm_s_ = this->declare_parameter<double>("replan_confirm_s", 1.0);
        reroute_length_ratio_ = this->declare_parameter<double>("reroute_length_ratio", 0.7);
        const double period = this->declare_parameter<double>("check_period_s", 0.5);
        periodic_replan_s_ = this->declare_parameter<double>("periodic_replan_s", 10.0);
        deviation_replan_m_ = this->declare_parameter<double>("deviation_replan_m", 0.6);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("global_path", rclcpp::QoS(1).transient_local());
        costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>("global_costmap", rclcpp::QoS(1).transient_local(), [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
                                                                              { costmap_ = toCostGrid(*msg); });
        scan_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>("local_costmap", 1, [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
                                                                          {
                                                                              scan_ = toCostGrid(*msg);
                                                                              scan_time_ = this->now(); });
        goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>("goal_pose", 1, std::bind(&GlobalPlannerNode::goalCallback, this, std::placeholders::_1));
        timer_ = this->create_wall_timer(std::chrono::duration<double>(period), std::bind(&GlobalPlannerNode::plan, this));
    }

private:
    void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        geometry_msgs::msg::PoseStamped in_map = *msg;
        if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_)
        {
            try
            {
                geometry_msgs::msg::PoseStamped latest = *msg;
                latest.header.stamp = builtin_interfaces::msg::Time();
                in_map = tf_buffer_->transform(latest, map_frame_, tf2::durationFromSec(0.2));
            }
            catch (const tf2::TransformException &e)
            {
                RCLCPP_WARN(get_logger(), "Cannot express the goal in %s: %s", map_frame_.c_str(), e.what());
                return;
            }
        }
        goal_ = PlannerPose{in_map.pose.position.x, in_map.pose.position.y, yawOf(in_map.pose.orientation)};
        target_ = *goal_;
        shift_reported_ = false;
        relaxed_ = false;
        failures_ = 0;
        path_.clear();
        remembered_.clear();
        blocked_since_.reset();
        RCLCPP_DEBUG(get_logger(), "New goal (%.2f, %.2f) in %s", goal_->x, goal_->y, map_frame_.c_str());
        plan();
    }

    void publishPath(const std::vector<PlannerPose> &poses)
    {
        nav_msgs::msg::Path path;
        path.header.stamp = this->now();
        path.header.frame_id = map_frame_;
        for (const auto &p : poses)
        {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = path.header;
            pose.pose.position.x = p.x;
            pose.pose.position.y = p.y;
            pose.pose.orientation.z = std::sin(0.5 * p.yaw);
            pose.pose.orientation.w = std::cos(0.5 * p.yaw);
            path.poses.push_back(pose);
        }
        path_pub_->publish(path);
    }

    HybridAStarParams relaxedParams(double shift) const
    {
        HybridAStarParams relaxed = params_;
        relaxed.goal_tolerance = std::max(params_.goal_tolerance, relaxed_goal_tolerance_ - shift);
        relaxed.goal_yaw_tolerance = std::max(params_.goal_yaw_tolerance, relaxed_goal_yaw_tolerance_);
        relaxed.steering_samples_per_side = 1;
        relaxed.xy_resolution = 0.15;
        relaxed.yaw_bins = 36;
        relaxed.max_expansions = 3 * params_.max_expansions;
        return relaxed;
    }

    bool addScanObstacles(CostGrid &grid)
    {
        if (!scan_.valid() || (this->now() - scan_time_).seconds() >= scan_timeout_s_)
        {
            return false;
        }

        geometry_msgs::msg::TransformStamped t;
        try
        {
            t = tf_buffer_->lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero);
        }
        catch (const tf2::TransformException &)
        {
            return false;
        }

        const double yaw = yawOf(t.transform.rotation);
        const double c = std::cos(yaw), s = std::sin(yaw);
        const double tx = t.transform.translation.x, ty = t.transform.translation.y;

        const double half_x = 0.5 * scan_.width * scan_.resolution, half_y = 0.5 * scan_.height * scan_.resolution;
        const double center_x = scan_.origin_x + half_x, center_y = scan_.origin_y + half_y;
        const double map_x = tx + c * center_x - s * center_y, map_y = ty + s * center_x + c * center_y;
        const double reach = std::hypot(half_x, half_y);

        const int x0 = std::max(0, static_cast<int>(std::floor((map_x - reach - grid.origin_x) / grid.resolution)));
        const int y0 = std::max(0, static_cast<int>(std::floor((map_y - reach - grid.origin_y) / grid.resolution)));
        const int x1 = std::min(grid.width, static_cast<int>(std::ceil((map_x + reach - grid.origin_x) / grid.resolution)));
        const int y1 = std::min(grid.height, static_cast<int>(std::ceil((map_y + reach - grid.origin_y) / grid.resolution)));

        for (int y = y0; y < y1; ++y)
        {
            for (int x = x0; x < x1; ++x)
            {
                const double dx = grid.origin_x + (x + 0.5) * grid.resolution - tx;
                const double dy = grid.origin_y + (y + 0.5) * grid.resolution - ty;
                const int cost = scan_.cost(c * dx + s * dy, -s * dx + c * dy);
                auto &cell = grid.data[static_cast<size_t>(y) * grid.width + x];
                cell = static_cast<int8_t>(std::max<int>(cell, cost));
                if (cost >= params_.lethal_threshold)
                {
                    remembered_[cellKey(grid, x, y)] = this->now();
                }
            }
        }
        return true;
    }

    static long long cellKey(const CostGrid &grid, int x, int y)
    {
        const long long wx = std::llround(grid.origin_x / grid.resolution) + x;
        const long long wy = std::llround(grid.origin_y / grid.resolution) + y;
        return (wx << 32) ^ (wy & 0xffffffffLL);
    }

    bool addRememberedObstacles(CostGrid &grid)
    {
        const rclcpp::Time now = this->now();
        const long long x0 = std::llround(grid.origin_x / grid.resolution);
        const long long y0 = std::llround(grid.origin_y / grid.resolution);
        for (auto it = remembered_.begin(); it != remembered_.end();)
        {
            if ((now - it->second).seconds() > obstacle_memory_s_)
            {
                it = remembered_.erase(it);
                continue;
            }
            const long long x = (it->first >> 32) - x0;
            const long long y = static_cast<int32_t>(it->first & 0xffffffffLL) - y0;
            if (x >= 0 && y >= 0 && x < grid.width && y < grid.height)
            {
                auto &cell = grid.data[static_cast<size_t>(y) * grid.width + x];
                cell = static_cast<int8_t>(std::max<int>(cell, std::ceil(params_.lethal_threshold)));
            }
            ++it;
        }
        return !remembered_.empty();
    }

    size_t nearestIndex(const PlannerPose &pose) const
    {
        const auto closer = [&](const PlannerPose &a, const PlannerPose &b)
        { return std::hypot(a.x - pose.x, a.y - pose.y) < std::hypot(b.x - pose.x, b.y - pose.y); };
        return std::distance(path_.begin(), std::min_element(path_.begin(), path_.end(), closer));
    }

    static double lengthFrom(const std::vector<PlannerPose> &path, size_t first)
    {
        double length = 0.0;
        for (size_t i = first + 1; i < path.size(); ++i)
        {
            length += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
        }
        return length;
    }

    bool collides(const CostGrid &grid, const PlannerPose &pose) const
    {
        const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
        return std::any_of(params_.footprint_offsets.begin(), params_.footprint_offsets.end(), [&](double offset)
                           { return grid.cost(pose.x + c * offset, pose.y + s * offset) >= params_.lethal_threshold; });
    }

    enum class Replan
    {
        none,
        periodic,
        required
    };

    Replan replanNeeded(const CostGrid &grid, const PlannerPose &start)
    {
        if (path_.empty())
        {
            return Replan::required;
        }

        const PlannerPose &nearest = path_[nearestIndex(start)];
        if (std::hypot(nearest.x - start.x, nearest.y - start.y) > deviation_replan_m_)
        {
            return Replan::required;
        }

        const bool start_collides = collides(grid, start);
        const bool blocked = std::any_of(path_.begin() + nearestIndex(start), path_.end(), [&](const PlannerPose &p)
                                         {
                                             const bool escaping = start_collides && std::hypot(p.x - start.x, p.y - start.y) < params_.start_clearance_radius;
                                             return !escaping && collides(grid, p); });
        if (blocked)
        {
            if (!blocked_since_)
            {
                blocked_since_ = this->now();
            }
            return (this->now() - *blocked_since_).seconds() >= replan_confirm_s_ ? Replan::required : Replan::none;
        }
        blocked_since_.reset();

        const bool due = !manoeuvring_ && (this->now() - last_plan_time_).seconds() >= periodic_replan_s_;
        return due ? Replan::periodic : Replan::none;
    }

    PlanResult search(const CostGrid &grid, const PlannerPose &start)
    {
        const double margin = crop_margin_;
        const CostGrid local = crop(grid, std::min(start.x, goal_->x) - margin, std::min(start.y, goal_->y) - margin, std::max(start.x, goal_->x) + margin, std::max(start.y, goal_->y) + margin);

        target_ = nearestFreePose(local, *goal_, start, params_).value_or(*goal_);
        const double shift = std::hypot(target_.x - goal_->x, target_.y - goal_->y);
        if (shift > 0.0 && !shift_reported_)
        {
            shift_reported_ = true;
            RCLCPP_WARN(get_logger(), "Goal too close to an obstacle: stopping %.0f cm from it", 100.0 * shift);
        }
        PlanResult result;
        if (!relaxed_)
        {
            result = planHybridAStar(local, start, target_, params_);
        }
        if (!result.success)
        {
            result = planHybridAStar(local, start, target_, relaxedParams(shift));
            if (result.success && !relaxed_)
            {
                relaxed_ = true;
                const PlannerPose &end = result.path.back();
                RCLCPP_WARN(get_logger(), "No exact path to the goal: arriving %.0f cm and %.0f degrees off", 100.0 * std::hypot(end.x - goal_->x, end.y - goal_->y), 180.0 / M_PI * std::abs(std::remainder(end.yaw - goal_->yaw, 2.0 * M_PI)));
            }
        }
        return result;
    }

    void plan()
    {
        if (!goal_ || !costmap_.valid())
        {
            return;
        }

        PlannerPose start;
        try
        {
            const auto t = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
            start = {t.transform.translation.x, t.transform.translation.y, yawOf(t.transform.rotation)};
        }
        catch (const tf2::TransformException &e)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "No pose in %s: %s", map_frame_.c_str(), e.what());
            return;
        }

        const auto reached = [&](const PlannerPose &pose)
        {
            const bool yaw_reached = !params_.use_goal_yaw || std::abs(std::remainder(start.yaw - pose.yaw, 2.0 * M_PI)) <= params_.goal_yaw_tolerance;
            return std::hypot(start.x - pose.x, start.y - pose.y) <= params_.goal_tolerance && yaw_reached;
        };
        if (reached(target_) || (relaxed_ && !path_.empty() && reached(path_.back())))
        {
            RCLCPP_DEBUG(get_logger(), "Goal reached");
            goal_.reset();
            path_.clear();
            return;
        }

        CostGrid live = costmap_;
        const bool scanned = addScanObstacles(live);
        const bool remembered = addRememberedObstacles(live);
        const Replan replan = replanNeeded(live, start);
        if (replan == Replan::none)
        {
            return;
        }

        params_.allow_reverse = this->get_parameter("allow_reverse").as_bool();

        const auto t0 = std::chrono::steady_clock::now();
        PlanResult result = search(live, start);
        if (!result.success && (scanned || remembered))
        {
            result = search(costmap_, start);
        }
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

        last_plan_time_ = this->now();
        blocked_since_.reset();
        if (replan == Replan::periodic && (!result.success || lengthFrom(result.path, 0) > reroute_length_ratio_ * lengthFrom(path_, nearestIndex(start))))
        {
            return;
        }
        if (result.success)
        {
            failures_ = 0;
            path_ = result.path;
            manoeuvring_ = segmentEnds(path_).size() > 1 || (path_.size() > 1 && motionDirection(path_[0], path_[1]) < 0);
            publishPath(result.path);
            RCLCPP_DEBUG(get_logger(), "Planned %zu poses in %.0f ms (%d expansions)", result.path.size(), ms, result.expansions);
        }
        else
        {
            ++failures_;
            relaxed_ = false;
            path_.clear();
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "No path to the goal (%d expansions, %.0f ms)", result.expansions, ms);
            if (failures_ >= max_failures_)
            {
                RCLCPP_WARN(get_logger(), "Giving up on the goal after %d failed searches", failures_);
                publishPath({});
                goal_.reset();
            }
        }
    }

    std::string map_frame_, base_frame_, odom_frame_;
    CostGrid scan_;
    rclcpp::Time scan_time_{0, 0, RCL_ROS_TIME};
    double scan_timeout_s_ = 0.5;
    std::unordered_map<long long, rclcpp::Time> remembered_;
    std::optional<rclcpp::Time> blocked_since_;
    double obstacle_memory_s_ = 8.0;
    double replan_confirm_s_ = 1.0;
    double reroute_length_ratio_ = 0.7;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr scan_sub_;
    double crop_margin_ = 5.0;
    int max_failures_ = 3;
    int failures_ = 0;
    HybridAStarParams params_;
    CostGrid costmap_;
    std::optional<PlannerPose> goal_;
    PlannerPose target_;
    bool shift_reported_ = false;
    bool relaxed_ = false;
    double relaxed_goal_tolerance_ = 0.3;
    double relaxed_goal_yaw_tolerance_ = M_PI / 6.0;
    std::vector<PlannerPose> path_;
    bool manoeuvring_ = false;
    rclcpp::Time last_plan_time_{0, 0, RCL_ROS_TIME};
    double periodic_replan_s_ = 10.0;
    double deviation_replan_m_ = 0.6;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GlobalPlannerNode>());
    rclcpp::shutdown();
    return 0;
}
