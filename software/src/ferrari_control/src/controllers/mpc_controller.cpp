#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>

#include "ferrari_control/controllers/mpc_controller.hpp"
#include "ferrari_control/trajectory_utils.hpp"

using namespace vehicle_models;
using namespace vehicle_models::ackermann;

namespace
{
    constexpr double kDefaultGravity = 9.81;
} // namespace

MpcControllerNode::MpcControllerNode(const rclcpp::NodeOptions &options)
    : Controller("mpc_cmd", "mpc_controller_node", options),
      model_(kinematic_acceleration::Params{})
{
    Np_ = this->declare_parameter<int>("prediction_horizon", 15);
    Nc_ = this->declare_parameter<int>("control_horizon", 5);
    friction_coefficient_ = this->declare_parameter<double>("friction_coefficient", 1.0);
    gravity_ = this->declare_parameter<double>("gravity", kDefaultGravity);
    this->declare_parameter<std::vector<double>>("Q", {30.0, 30.0, 3.0, 5.0});
    this->declare_parameter<std::vector<double>>("QN", {30.0, 30.0, 3.0, 5.0});
    this->declare_parameter<std::vector<double>>("R", {0.5, 1.0});
    this->declare_parameter<std::vector<double>>("S", {1.0, 5.0});
}

LifecycleNodeInterface::CallbackReturn MpcControllerNode::on_configure(const rclcpp_lifecycle::State &state)
{
    auto ret = Controller::on_configure(state);
    if (ret != LifecycleNodeInterface::CallbackReturn::SUCCESS)
        return ret;

    kinematic_acceleration::Params params;
    params.wheelbase = wheelbase_;
    params.max_steer = max_steering_angle_;
    params.max_accel = std::max(max_longitudinal_acceleration_, max_longitudinal_deceleration_);
    model_ = kinematic_acceleration::Model(params);

    auto q_param = this->get_parameter("Q").as_double_array();
    auto qn_param = this->get_parameter("QN").as_double_array();
    auto r_param = this->get_parameter("R").as_double_array();
    auto s_param = this->get_parameter("S").as_double_array();

    Eigen::VectorXd Q = Eigen::Map<Eigen::VectorXd>(q_param.data(), q_param.size());
    Eigen::VectorXd QN = Eigen::Map<Eigen::VectorXd>(qn_param.data(), qn_param.size());
    Eigen::VectorXd R = Eigen::Map<Eigen::VectorXd>(r_param.data(), r_param.size());
    Eigen::VectorXd S = Eigen::Map<Eigen::VectorXd>(s_param.data(), s_param.size());
    mpc_solver_ = std::make_unique<MpcSolver>(4, 2, Np_, Nc_);
    mpc_solver_->setCosts(Q, R, QN, S);
    const Eigen::VectorXd unbounded = Eigen::VectorXd::Constant(4, 1e6);
    mpc_solver_->setBounds(-unbounded, unbounded, Eigen::Vector2d(-max_longitudinal_deceleration_, -max_steering_angle_), Eigen::Vector2d(max_longitudinal_acceleration_, max_steering_angle_));

    if (!mpc_solver_->initialize())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to init OSQP workspace for the MPC.");
        return LifecycleNodeInterface::CallbackReturn::FAILURE;
    }

    last_cmd_.setZero();
    return LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

std::vector<Eigen::VectorXd> MpcControllerNode::buildReferenceTrajectory(
    const kinematic_acceleration::Model::StateVector &current_state, const geometry_msgs::msg::Pose &pose, const ferrari_planning::msg::Trajectory &trajectory) const
{
    std::vector<Eigen::VectorXd> x_ref;

    // 1. Ask the utility namespace for the temporally aligned raw points
    auto horizon_points = ferrari_control::trajectory_utils::getResampledSpatioTemporalHorizon(
        trajectory,
        pose,
        control_period_.count(), // You MUST pass dt so the solver scales the distances properly
        Np_);

    // 2. Handle the fallback if no path exists
    if (horizon_points.empty())
    {
        for (int k = 0; k <= Np_; ++k)
        {
            Eigen::VectorXd ref(4);
            ref << current_state(0), current_state(1), current_state(2), 0.0;
            x_ref.push_back(ref);
        }
        return x_ref;
    }

    // 3. Map the generic TrajectoryPoints to this specific MPC's Eigen formulation
    for (size_t k = 0; k < horizon_points.size(); ++k)
    {
        const auto &pt = horizon_points[k];
        double raw_yaw_ref = tf2::getYaw(pt.pose.orientation);
        double yaw_ref = current_state(2) + std::remainder(raw_yaw_ref - current_state(2), 2.0 * M_PI);
        const double ahead = std::abs(current_state(3)) * (speed_lookahead_time_ + k * control_period_.count());
        double v_ref = ferrari_control::trajectory_utils::velocityAhead(trajectory, odom_.pose.pose, ahead);

        Eigen::VectorXd ref(4);
        ref << pt.pose.position.x, pt.pose.position.y, yaw_ref, v_ref;
        x_ref.push_back(ref);
    }

    return x_ref;
}

void MpcControllerNode::computeControlCommand()
{
    if (!is_active_ || !inputsFresh())
    {
        speed_command_.reset();
        return;
    }

    ferrari_planning::msg::Trajectory current_trajectory;
    {
        std::lock_guard<std::mutex> lock(local_trajectory_mutex_);
        current_trajectory = local_trajectory_;
    }

    const double speed = odom_.twist.twist.linear.x;
    const auto pose = predictedPose();
    kinematic_acceleration::Model::StateVector x0;
    x0 << pose.position.x, pose.position.y, tf2::getYaw(pose.orientation), speed;

    const bool reversing = ferrari_control::trajectory_utils::isReversing(current_trajectory);
    const double direction = reversing ? -1.0 : 1.0;
    const double curvature = ferrari_control::trajectory_utils::pathCurvature(current_trajectory, pose, 0.1 + 0.15 * std::abs(speed));
    const double feedforward = std::clamp(std::atan(wheelbase_ * curvature), -max_steering_angle_, max_steering_angle_);

    auto x_model = x0;
    x_model(3) = direction * std::max(direction * speed, 0.2);
    const kinematic_acceleration::Model::ControlVector u_model(0.0, feedforward);

    kinematic_acceleration::Model::StateJacobian A;
    kinematic_acceleration::Model::ControlJacobian B;
    model_.getLinearized(x_model, u_model, control_period_.count(), A, B);
    const Eigen::VectorXd C = model_.stepImpl(x_model, u_model, control_period_.count()) - (A * x_model);

    auto x_ref = buildReferenceTrajectory(x0, pose, current_trajectory);

    const double grip_limit = friction_coefficient_ * gravity_;
    const double speed_up = std::min(max_longitudinal_acceleration_, grip_limit);
    const double slow_down = std::min(max_longitudinal_deceleration_, grip_limit);
    const Eigen::VectorXd unbounded = Eigen::VectorXd::Constant(4, 1e6);
    mpc_solver_->setBounds(-unbounded, unbounded,
                           Eigen::Vector2d(reversing ? -speed_up : -slow_down, -max_steering_angle_ - feedforward),
                           Eigen::Vector2d(reversing ? slow_down : speed_up, max_steering_angle_ - feedforward));

    const Eigen::Vector2d u_prev(last_cmd_(0), last_cmd_(1) - feedforward);
    Eigen::VectorXd u_opt(2);
    if (mpc_solver_->solve(x0, x_ref, A, B, C, u_prev, u_opt))
    {
        last_cmd_ << u_opt(0), std::clamp(feedforward + u_opt(1), -max_steering_angle_, max_steering_angle_);

        ackermann_msgs::msg::AckermannDriveStamped cmd_msg;
        cmd_msg.drive.acceleration = last_cmd_(0);
        cmd_msg.drive.steering_angle = last_cmd_(1);
        const bool stop = std::all_of(x_ref.begin(), x_ref.end(), [](const Eigen::VectorXd &ref)
                                      { return std::abs(ref(3)) < 0.01; });
        double speed_cmd = 0.0;
        if (!stop)
        {
            double previous = speed_command_.value_or(speed);
            if (direction * previous < 0.0)
            {
                previous = 0.0;
            }
            speed_cmd = ferrari_control::trajectory_utils::integrateSpeedCommand(previous, speed, last_cmd_(0), control_period_.count(), max_speed_lead_);
            speed_cmd = reversing ? std::clamp(speed_cmd, -max_speed_, 0.0) : std::clamp(speed_cmd, 0.0, max_speed_);
        }
        speed_command_ = speed_cmd;
        cmd_msg.drive.speed = speed_cmd;
        publishCmd(cmd_msg);
    }
    else
    {
        RCLCPP_WARN(this->get_logger(), "MPC infeasible! Sending emergency stop.");
        last_cmd_ << -max_longitudinal_acceleration_, 0.0;
        speed_command_.reset();

        ackermann_msgs::msg::AckermannDriveStamped cmd_msg;
        cmd_msg.drive.acceleration = -max_longitudinal_acceleration_;
        cmd_msg.drive.steering_angle = 0.0;
        cmd_msg.drive.speed = 0.0;
        publishCmd(cmd_msg);
    }
}

rcl_interfaces::msg::SetParametersResult MpcControllerNode::onParamsChanged(const std::vector<rclcpp::Parameter> &parameters)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    result.reason = "success";

    // If the solver hasn't been initialized yet (e.g., before on_configure),
    // just accept the parameters and let on_configure handle them later.
    if (!mpc_solver_)
    {
        return result;
    }

    bool update_costs = false;

    // 1. Fetch current values as the baseline
    auto q_param = this->get_parameter("Q").as_double_array();
    auto qn_param = this->get_parameter("QN").as_double_array();
    auto r_param = this->get_parameter("R").as_double_array();
    auto s_param = this->get_parameter("S").as_double_array();

    // 2. Override with any incoming changes
    for (const auto &param : parameters)
    {
        if (param.get_name() == "Q")
        {
            q_param = param.as_double_array();
            update_costs = true;
        }
        else if (param.get_name() == "QN")
        {
            qn_param = param.as_double_array();
            update_costs = true;
        }
        else if (param.get_name() == "R")
        {
            r_param = param.as_double_array();
            update_costs = true;
        }
        else if (param.get_name() == "S")
        {
            s_param = param.as_double_array();
            update_costs = true;
        }
    }

    // 3. Apply to the solver if necessary
    if (update_costs)
    {
        // Simple safety check for dimensions
        if (q_param.size() != 4 || qn_param.size() != 4 || r_param.size() != 2 || s_param.size() != 2)
        {
            result.successful = false;
            result.reason = "Invalid parameter array size. Q/QN must be 4, R/S must be 2.";
            return result;
        }

        Eigen::VectorXd Q = Eigen::Map<Eigen::VectorXd>(q_param.data(), q_param.size());
        Eigen::VectorXd QN = Eigen::Map<Eigen::VectorXd>(qn_param.data(), qn_param.size());
        Eigen::VectorXd R = Eigen::Map<Eigen::VectorXd>(r_param.data(), r_param.size());
        Eigen::VectorXd S = Eigen::Map<Eigen::VectorXd>(s_param.data(), s_param.size());

        mpc_solver_->setCosts(Q, R, QN, S);
        RCLCPP_DEBUG(this->get_logger(), "MPC cost parameters updated dynamically.");
    }

    return result;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::executors::SingleThreadedExecutor exe;
    std::shared_ptr<MpcControllerNode> node = std::make_shared<MpcControllerNode>();
    exe.add_node(node->get_node_base_interface());
    exe.spin();

    rclcpp::shutdown();
    return 0;
}