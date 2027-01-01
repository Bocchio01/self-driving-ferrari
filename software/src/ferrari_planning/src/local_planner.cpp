#include <algorithm>
#include <chrono>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>

#include "ferrari_planning/local_planner.hpp"
#include "ferrari_planning/path_direction.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>

LocalPlannerNode::LocalPlannerNode(const rclcpp::NodeOptions &options)
    : Node("local_planner_node", options),
      closest_path_index_(0)
{
    this->lookahead_distance_ = this->declare_parameter<double>("lookahead_distance", 2.5);
    this->point_spacing_ = this->declare_parameter<double>("point_spacing", 0.1);
    double update_rate_hz = this->declare_parameter<double>("update_rate_hz", 10.0);

    this->local_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("local_path", 10);
    this->global_path_sub_ = this->create_subscription<nav_msgs::msg::Path>("global_path", rclcpp::QoS(1).transient_local(), std::bind(&LocalPlannerNode::globalPathCallback, this, std::placeholders::_1));
    this->odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("odom", 10, std::bind(&LocalPlannerNode::odomCallback, this, std::placeholders::_1));
    this->clearance_pub_ = this->create_publisher<std_msgs::msg::Float32>("clearance", 10);
    this->scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS(), std::bind(&LocalPlannerNode::scanCallback, this, std::placeholders::_1));

    this->odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    body_.front = this->declare_parameter<double>("body_front", body_.front);
    body_.rear = this->declare_parameter<double>("body_rear", body_.rear);
    body_.width = this->declare_parameter<double>("body_width", body_.width);
    this->clearance_margin_ = this->declare_parameter<double>("clearance_margin", clearance_margin_);
    this->stop_margin_m_ = this->declare_parameter<double>("stop_margin_m", stop_margin_m_);
    this->scan_memory_s_ = this->declare_parameter<double>("scan_memory_s", scan_memory_s_);
    this->scan_timeout_s_ = this->declare_parameter<double>("scan_timeout_s", scan_timeout_s_);
    this->tf_tolerance_s_ = this->declare_parameter<double>("tf_tolerance_s", tf_tolerance_s_);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    auto timer_period = std::chrono::duration<double>(1.0 / update_rate_hz);
    timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
        std::bind(&LocalPlannerNode::publishLocalPath, this));
}

void LocalPlannerNode::globalPathCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
    global_path_ = *msg;
    closest_path_index_ = 0;
    segment_ = 0;

    std::vector<ferrari_planning::PlannerPose> poses;
    poses.reserve(global_path_.poses.size());
    for (const auto &pose : global_path_.poses)
    {
        poses.push_back(plannerPose(pose));
    }
    segment_ends_ = ferrari_planning::segmentEnds(poses);
}

ferrari_planning::PlannerPose LocalPlannerNode::plannerPose(const geometry_msgs::msg::PoseStamped &pose) const
{
    return {pose.pose.position.x, pose.pose.position.y, tf2::getYaw(pose.pose.orientation)};
}

void LocalPlannerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    odom_ = *msg;
}

void LocalPlannerNode::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    const rclcpp::Time mid_sweep = rclcpp::Time(msg->header.stamp) + rclcpp::Duration::from_seconds(0.5 * msg->scan_time);
    geometry_msgs::msg::TransformStamped t;
    try
    {
        t = tf_buffer_->lookupTransform(odom_frame_, msg->header.frame_id, mid_sweep, rclcpp::Duration::from_seconds(0.05));
    }
    catch (const tf2::TransformException &late)
    {
        try
        {
            t = tf_buffer_->lookupTransform(odom_frame_, msg->header.frame_id, tf2::TimePointZero);
        }
        catch (const tf2::TransformException &e)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "Cannot place the scan in %s: %s", odom_frame_.c_str(), e.what());
            return;
        }
        if (std::abs((mid_sweep - rclcpp::Time(t.header.stamp)).seconds()) > tf_tolerance_s_)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "Cannot place the scan in %s: %s", odom_frame_.c_str(), late.what());
            return;
        }
    }

    const double yaw = tf2::getYaw(t.transform.rotation);
    std::vector<ferrari_planning::Point> points;
    points.reserve(msg->ranges.size());
    for (size_t i = 0; i < msg->ranges.size(); ++i)
    {
        const double range = msg->ranges[i];
        if (std::isfinite(range) && range >= msg->range_min && range <= msg->range_max)
        {
            const double angle = yaw + msg->angle_min + i * msg->angle_increment;
            points.push_back({t.transform.translation.x + range * std::cos(angle), t.transform.translation.y + range * std::sin(angle)});
        }
    }

    const rclcpp::Time now = this->now();
    scans_.emplace_back(now, std::move(points));
    while ((now - scans_.front().first).seconds() > scan_memory_s_)
    {
        scans_.pop_front();
    }
}

void LocalPlannerNode::stopBeforeObstacles(nav_msgs::msg::Path &path)
{
    std::vector<ferrari_planning::Point> points;
    for (const auto &scan : scans_)
    {
        points.insert(points.end(), scan.second.begin(), scan.second.end());
    }

    std::vector<ferrari_planning::PlannerPose> poses;
    poses.reserve(path.poses.size());
    for (const auto &pose : path.poses)
    {
        poses.push_back(plannerPose(pose));
    }

    geometry_msgs::msg::PoseStamped car;
    car.pose = odom_.pose.pose;
    size_t count = ferrari_planning::clearPrefix(poses, plannerPose(car), points, body_, clearance_margin_);

    std_msgs::msg::Float32 clearance;
    clearance.data = std::numeric_limits<float>::infinity();
    for (size_t i = 0; i < count && i * point_spacing_ <= 0.6; ++i)
    {
        clearance.data = std::min(clearance.data, static_cast<float>(ferrari_planning::bodyGap(poses[i], points, body_)));
    }
    clearance_pub_->publish(clearance);

    if (count == poses.size())
    {
        return;
    }
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Path blocked: stopping before the obstacle");
    const size_t margin = static_cast<size_t>(std::ceil(stop_margin_m_ / std::max(point_spacing_, 1e-3) - 1e-6));
    if (count > margin + 2)
    {
        count -= margin;
    }
    path.poses.resize(count < 2 ? 0 : count);
}

bool LocalPlannerNode::globalPathInOdomFrame(nav_msgs::msg::Path &path)
{
    if (path.header.frame_id.empty() || path.header.frame_id == odom_frame_)
    {
        return true;
    }

    geometry_msgs::msg::TransformStamped t;
    try
    {
        t = tf_buffer_->lookupTransform(odom_frame_, path.header.frame_id, tf2::TimePointZero);
    }
    catch (const tf2::TransformException &e)
    {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "Cannot express the global path in %s: %s", odom_frame_.c_str(), e.what());
        return false;
    }

    const double yaw = tf2::getYaw(t.transform.rotation);
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (auto &pose : path.poses)
    {
        const double x = pose.pose.position.x, y = pose.pose.position.y;
        pose.pose.position.x = t.transform.translation.x + c * x - s * y;
        pose.pose.position.y = t.transform.translation.y + s * x + c * y;
        const double pose_yaw = tf2::getYaw(pose.pose.orientation) + yaw;
        pose.pose.orientation.z = std::sin(0.5 * pose_yaw);
        pose.pose.orientation.w = std::cos(0.5 * pose_yaw);
        pose.header.frame_id = odom_frame_;
    }
    path.header.frame_id = odom_frame_;
    return true;
}

void LocalPlannerNode::publishLocalPath()
{
    if (global_path_.poses.empty())
    {
        RCLCPP_DEBUG_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "Global path is empty. Cannot compute local path.");
        if (!local_path_.poses.empty())
        {
            local_path_.header.stamp = this->now();
            local_path_.poses.clear();
            local_path_pub_->publish(local_path_);
        }
        return;
    }

    nav_msgs::msg::Path transformed = global_path_;
    if (!globalPathInOdomFrame(transformed))
    {
        return;
    }
    if (scans_.empty() || (this->now() - scans_.back().first).seconds() > scan_timeout_s_)
    {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "No recent LiDAR scan: stopping");
        local_path_.header = transformed.header;
        local_path_.header.stamp = this->now();
        local_path_.poses.clear();
        local_path_pub_->publish(local_path_);
        return;
    }
    const nav_msgs::msg::Path stored = global_path_;
    global_path_ = transformed;
    local_path_ = getLocalPath(lookahead_distance_, point_spacing_);
    global_path_ = stored;
    stopBeforeObstacles(local_path_);

    local_path_pub_->publish(local_path_);
}

void LocalPlannerNode::updateClosestIndex()
{
    if (global_path_.poses.empty())
        return;

    const std::size_t forward_window = 60;
    const std::size_t backward_window = 10;
    const double fallback_distance = 1.0;

    const std::size_t segment_begin = segment_ == 0 ? 0 : segment_ends_[segment_ - 1];
    std::size_t search_start = std::max(segment_begin, (closest_path_index_ > backward_window) ? (closest_path_index_ - backward_window) : 0);
    std::size_t search_end = std::min(segment_ends_[segment_] + 1, closest_path_index_ + forward_window);

    double min_distance = std::numeric_limits<double>::max();
    std::size_t best_index = closest_path_index_;

    // Search only within the local window
    for (std::size_t i = search_start; i < search_end; ++i)
    {
        double distance = std::hypot(global_path_.poses[i].pose.position.x - odom_.pose.pose.position.x,
                                     global_path_.poses[i].pose.position.y - odom_.pose.pose.position.y);
        if (distance < min_distance)
        {
            min_distance = distance;
            best_index = i;
        }
    }

    // Fallback if the car is lost (e.g., spawned elsewhere or window lagged behind)
    if (min_distance > fallback_distance)
    {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "Vehicle lost from local window. Triggering global search.");
        min_distance = std::numeric_limits<double>::max();
        for (std::size_t i = 0; i < global_path_.poses.size(); ++i)
        {
            double distance = std::hypot(global_path_.poses[i].pose.position.x - odom_.pose.pose.position.x,
                                         global_path_.poses[i].pose.position.y - odom_.pose.pose.position.y);
            if (distance < min_distance)
            {
                min_distance = distance;
                best_index = i;
            }
        }
        segment_ = 0;
        while (segment_ + 1 < segment_ends_.size() && best_index > segment_ends_[segment_])
        {
            ++segment_;
        }
    }

    closest_path_index_ = best_index;

    const double cusp_tolerance = 0.08;
    while (segment_ + 1 < segment_ends_.size() && closest_path_index_ + 2 >= segment_ends_[segment_])
    {
        const std::size_t end = segment_ends_[segment_];
        const auto last = plannerPose(global_path_.poses[end]);
        const int direction = ferrari_planning::motionDirection(plannerPose(global_path_.poses[end - 1]), last);
        const double remaining = direction * ((last.x - odom_.pose.pose.position.x) * std::cos(last.yaw) + (last.y - odom_.pose.pose.position.y) * std::sin(last.yaw));
        if (remaining > cusp_tolerance)
        {
            break;
        }
        closest_path_index_ = end;
        ++segment_;
    }
}

const nav_msgs::msg::Path LocalPlannerNode::getLocalPath(double lookahead_distance, double point_spacing)
{
    local_path_.header = global_path_.header;
    local_path_.header.stamp = this->now();
    local_path_.poses.clear();

    if (global_path_.poses.empty())
    {
        return local_path_;
    }

    updateClosestIndex();

    // Ensure we have a starting point
    local_path_.poses.push_back(global_path_.poses[closest_path_index_]);

    double accumulated_distance = 0.0;
    double next_target_distance = point_spacing;

    // Iterate through the global path segments starting from the closest point
    const std::size_t segment_end = segment_ends_[segment_];
    for (std::size_t i = closest_path_index_; i < segment_end; ++i)
    {
        const auto &current_pose = global_path_.poses[i];
        const auto &next_pose = global_path_.poses[i + 1];

        double segment_distance = std::hypot(next_pose.pose.position.x - current_pose.pose.position.x,
                                             next_pose.pose.position.y - current_pose.pose.position.y);

        // WHILE loop allows us to drop multiple points if one segment is very long
        while (accumulated_distance + segment_distance >= next_target_distance)
        {
            if (next_target_distance > lookahead_distance)
            {
                // We reached the lookahead distance, exit immediately
                return local_path_;
            }

            double ratio = (next_target_distance - accumulated_distance) / segment_distance;

            geometry_msgs::msg::PoseStamped interpolated_pose;
            interpolated_pose.header = current_pose.header;

            // Position interpolation
            interpolated_pose.pose.position.x = current_pose.pose.position.x + ratio * (next_pose.pose.position.x - current_pose.pose.position.x);
            interpolated_pose.pose.position.y = current_pose.pose.position.y + ratio * (next_pose.pose.position.y - current_pose.pose.position.y);

            // Orientation interpolation (SLERP)
            tf2::Quaternion q_start, q_end;
            tf2::fromMsg(current_pose.pose.orientation, q_start);
            tf2::fromMsg(next_pose.pose.orientation, q_end);

            tf2::Quaternion q_interp = q_start.slerp(q_end, ratio);
            interpolated_pose.pose.orientation = tf2::toMsg(q_interp);

            local_path_.poses.push_back(interpolated_pose);

            // Queue up the next distance target
            next_target_distance += point_spacing;
        }

        // Advance to the next segment on the global path
        accumulated_distance += segment_distance;

        // Safety check to exit loop if we've accumulated enough distance
        if (accumulated_distance >= lookahead_distance)
        {
            break;
        }
    }

    if (accumulated_distance < lookahead_distance)
    {
        const auto &end_pose = global_path_.poses[segment_end];
        const auto &last = local_path_.poses.back().pose.position;
        if (std::hypot(end_pose.pose.position.x - last.x, end_pose.pose.position.y - last.y) > 0.02)
        {
            local_path_.poses.push_back(end_pose);
        }
    }

    return local_path_;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LocalPlannerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}