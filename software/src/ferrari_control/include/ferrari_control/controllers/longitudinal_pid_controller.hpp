#pragma once

#include "ferrari_control/controller.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>

class LongitudinalPidControllerNode : public Controller
{
public:
    explicit LongitudinalPidControllerNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    void computeControlCommand() override;
};
