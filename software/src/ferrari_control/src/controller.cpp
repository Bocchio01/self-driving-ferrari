#include <algorithm>
#include <chrono>

#include "ferrari_control/controller.hpp"
#include "ferrari_control/trajectory_utils.hpp"

Controller::Controller(const std::string &cmd_pub_name, const std::string &node_name, const rclcpp::NodeOptions &options)
    : rclcpp_lifecycle::LifecycleNode(node_name, options),
      cmd_pub_name_(cmd_pub_name)
{
    max_steering_angle_ = this->declare_parameter<double>("max_steering_angle", 0.3448);
    max_speed_ = this->declare_parameter<double>("max_speed", 1.0);
    max_lateral_acceleration_ = this->declare_parameter<double>("max_lateral_acceleration", 3.0);
    max_longitudinal_acceleration_ = this->declare_parameter<double>("max_longitudinal_acceleration", 1.5);
    max_longitudinal_deceleration_ = this->declare_parameter<double>("max_longitudinal_deceleration", 1.0);
    wheelbase_ = this->declare_parameter<double>("wheelbase", 0.218);
    track_width_ = this->declare_parameter<double>("track_width", 0.135);
    wheel_diameter_ = this->declare_parameter<double>("wheel_diameter", 0.0575);
    wheel_thickness_ = this->declare_parameter<double>("wheel_thickness", 0.025);

    input_timeout_s_ = this->declare_parameter<double>("input_timeout_s", 0.5);
    speed_lookahead_time_ = this->declare_parameter<double>("speed_lookahead_time", 0.2);

    this->declare_parameter<double>("steering_delay_s", 0.0);

    double control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", 50.0);
    control_period_ = std::chrono::duration<double>(1.0 / control_rate_hz_);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("/localization/odom", 10, std::bind(&Controller::odomCallback, this, std::placeholders::_1));
    local_trajectory_sub_ = this->create_subscription<ferrari_planning::msg::Trajectory>("/planning/local_trajectory", 10, std::bind(&Controller::localTrajectoryCallback, this, std::placeholders::_1));
    applied_cmd_sub_ = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>("/vehicle/ackermann_cmd", 10, [this](const ackermann_msgs::msg::AckermannDriveStamped::SharedPtr msg)
                                                                                           { applied_steering_ = msg->drive.steering_angle; });
}

geometry_msgs::msg::Pose Controller::predictedPose()
{
    const double delay = this->get_parameter("steering_delay_s").as_double();
    const auto now = this->now();
    if (delay > 0.0 && steering_time_.nanoseconds() > 0)
    {
        steering_estimate_ = applied_steering_ + (steering_estimate_ - applied_steering_) * std::exp(-(now - steering_time_).seconds() / delay);
    }
    steering_time_ = now;
    return ferrari_control::trajectory_utils::predictPose(odom_.pose.pose, odom_.twist.twist.linear.x, steering_estimate_, applied_steering_, wheelbase_, delay);
}

double Controller::speedCommand(double target)
{
    if (std::abs(target) <= 0.01)
    {
        speed_command_ = 0.0;
    }
    else
    {
        const double previous = speed_command_.value_or(odom_.twist.twist.linear.x);
        const double next = ferrari_control::trajectory_utils::rampSpeedCommand(previous, target, max_longitudinal_acceleration_, max_longitudinal_deceleration_, control_period_.count());
        speed_command_ = std::clamp(next, -max_speed_, max_speed_);
    }
    return *speed_command_;
}

void Controller::publishCmd(ackermann_msgs::msg::AckermannDriveStamped msg)
{
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_link";
    cmd_pub_->publish(msg);
}

void Controller::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    odom_ = *msg;
    last_odom_time_ = this->now();
}

void Controller::localTrajectoryCallback(const ferrari_planning::msg::Trajectory::SharedPtr msg)
{
    std::lock_guard<std::mutex> lk(local_trajectory_mutex_);
    local_trajectory_ = *msg;
    last_trajectory_time_ = this->now();
}

bool Controller::inputsFresh()
{
    const auto now = this->now();
    const auto timeout = rclcpp::Duration::from_seconds(input_timeout_s_);
    return last_odom_time_.nanoseconds() > 0 && last_trajectory_time_.nanoseconds() > 0 &&
           (now - last_odom_time_) <= timeout && (now - last_trajectory_time_) <= timeout;
}

LifecycleNodeInterface::CallbackReturn Controller::on_configure(const rclcpp_lifecycle::State &)
{
    if (!param_callback_handle_)
    {
        param_callback_handle_ = this->add_on_set_parameters_callback(std::bind(&Controller::onParamsChanged, this, std::placeholders::_1));
    }

    cmd_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(cmd_pub_name_, 10);
    control_timer_ = this->create_wall_timer(control_period_, std::bind(&Controller::computeControlCommand, this));
    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

LifecycleNodeInterface::CallbackReturn Controller::on_activate(const rclcpp_lifecycle::State &)
{
    cmd_pub_->on_activate();
    is_active_ = true;
    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

LifecycleNodeInterface::CallbackReturn Controller::on_deactivate(const rclcpp_lifecycle::State &)
{
    is_active_ = false;
    cmd_pub_->on_deactivate();
    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

LifecycleNodeInterface::CallbackReturn Controller::on_cleanup(const rclcpp_lifecycle::State &)
{
    cmd_pub_.reset();
    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

LifecycleNodeInterface::CallbackReturn Controller::on_shutdown(const rclcpp_lifecycle::State &)
{
    cmd_pub_.reset();
    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rcl_interfaces::msg::SetParametersResult Controller::onParamsChanged(const std::vector<rclcpp::Parameter> &parameters)
{
    (void)parameters;

    rcl_interfaces::msg::SetParametersResult result;
    result.successful = false;
    result.reason = "Parameter change not handled in base Controller class.";
    return result;
}
