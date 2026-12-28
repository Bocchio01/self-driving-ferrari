#pragma once

#include <memory>
#include <vector>
#include <Eigen/Dense>
#include <std_msgs/msg/float64.hpp>

#include "ferrari_control/controller.hpp"
#include "ferrari_control/solvers/mpc_solver.hpp"
#include "ferrari_vehicle/ackermann_models/kinematic_acceleration.hpp"

class MpcControllerNode : public Controller
{
public:
    explicit MpcControllerNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

protected:
    void computeControlCommand() override;
    LifecycleNodeInterface::CallbackReturn on_configure(const rclcpp_lifecycle::State &state) override;

    std::vector<Eigen::VectorXd> buildReferenceTrajectory(
        const vehicle_models::ackermann::kinematic_acceleration::Model::StateVector &current_state,
        const geometry_msgs::msg::Pose &pose,
        const ferrari_planning::msg::Trajectory &trajectory) const;

private:
    rcl_interfaces::msg::SetParametersResult onParamsChanged(const std::vector<rclcpp::Parameter> &parameters) override;

    std::unique_ptr<MpcSolver> mpc_solver_;
    vehicle_models::ackermann::kinematic_acceleration::Model model_;
    Eigen::Vector2d last_cmd_{Eigen::Vector2d::Zero()};

    int Np_, Nc_;
    double friction_coefficient_;
    double gravity_;
};
