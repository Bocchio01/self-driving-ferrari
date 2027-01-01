#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/float32.hpp>
#include <ferrari_planning/msg/trajectory.hpp>

#include <limits>

class TrajectoryGeneratorNode : public rclcpp::Node
{
public:
    explicit TrajectoryGeneratorNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
    void localPathCallback(const nav_msgs::msg::Path::SharedPtr msg);

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr local_path_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr clearance_sub_;
    rclcpp::Publisher<ferrari_planning::msg::Trajectory>::SharedPtr trajectory_pub_;

    double max_steering_angle_;
    double max_speed_;
    double max_reverse_speed_;
    double max_lateral_acceleration_;
    double max_longitudinal_acceleration_;
    double max_longitudinal_deceleration_;
    double min_speed_;
    double slow_clearance_;
    double clearance_ = std::numeric_limits<double>::infinity();
};
