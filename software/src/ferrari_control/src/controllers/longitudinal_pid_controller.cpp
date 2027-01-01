#include <algorithm>
#include <rclcpp/executors/single_threaded_executor.hpp>

#include "ferrari_control/trajectory_utils.hpp"
#include "ferrari_control/controllers/longitudinal_pid_controller.hpp"

LongitudinalPidControllerNode::LongitudinalPidControllerNode(const rclcpp::NodeOptions &options)
    : Controller("longitudinal_pid_cmd", "longitudinal_pid_controller_node", options)
{
}

void LongitudinalPidControllerNode::computeControlCommand()
{
    std::lock_guard<std::mutex> lock(local_trajectory_mutex_);
    if (!is_active_ || !inputsFresh())
    {
        speed_command_.reset();
        return;
    }

    const double current_velocity = odom_.twist.twist.linear.x;
    const double target_velocity = ferrari_control::trajectory_utils::velocityAhead(local_trajectory_, odom_.pose.pose, std::abs(current_velocity) * speed_lookahead_time_);

    ackermann_msgs::msg::AckermannDriveStamped cmd;
    cmd.header.stamp = this->now();
    cmd.header.frame_id = "base_link";
    cmd.drive.speed = speedCommand(target_velocity);

    publishCmd(cmd);
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::executors::SingleThreadedExecutor exe;
    std::shared_ptr<LongitudinalPidControllerNode> node = std::make_shared<LongitudinalPidControllerNode>();
    exe.add_node(node->get_node_base_interface());
    exe.spin();

    rclcpp::shutdown();
    return 0;
}