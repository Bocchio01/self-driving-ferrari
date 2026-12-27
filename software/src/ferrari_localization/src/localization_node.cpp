#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <optional>
#include <string>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "ferrari_localization/msg/filter_state.hpp"
#include "ferrari_localization/stall_detector.hpp"
#include "ferrari_localization/state_estimator.hpp"

using namespace ferrari_localization;

class LocalizationNode : public rclcpp::Node
{
public:
    LocalizationNode() : Node("localization_node")
    {
        const std::string filter = this->declare_parameter<std::string>("filter", "ekf");
        odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
        base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
        publish_tf_ = this->declare_parameter<bool>("publish_tf", true);

        default_speed_variance_ = this->declare_parameter<double>("wheel_speed_variance", 0.0025);
        default_yaw_rate_variance_ = this->declare_parameter<double>("kinematic_yaw_rate_variance", 0.05);
        gyro_variance_ = this->declare_parameter<double>("gyro_variance", 0.01);
        gyro_still_threshold_ = this->declare_parameter<double>("gyro_still_threshold", 0.05);
        kinematic_yaw_rate_gate_ = this->declare_parameter<double>("kinematic_yaw_rate_gate", 0.5);
        standstill_gyro_variance_ = this->declare_parameter<double>("standstill_gyro_variance", 1.0e-2);
        standstill_speed_ = this->declare_parameter<double>("standstill_speed", 0.02);
        max_predict_dt_ = this->declare_parameter<double>("max_predict_dt", 0.2);
        wheel_timeout_ = this->declare_parameter<double>("wheel_timeout", 0.3);
        const double rate_hz = this->declare_parameter<double>("rate_hz", 50.0);

        NoiseDensities noise;
        noise.position = this->declare_parameter<double>("noise_position", 0.01);
        noise.speed = this->declare_parameter<double>("noise_speed", 1.0);
        noise.yaw_rate = this->declare_parameter<double>("noise_yaw_rate", 1.0);
        noise.gyro_bias = this->declare_parameter<double>("noise_gyro_bias", 0.001);

        InitialUncertainty initial;
        initial.pose = this->declare_parameter<double>("initial_pose_std", 0.01);
        initial.speed = this->declare_parameter<double>("initial_speed_std", 0.3);
        initial.yaw_rate = this->declare_parameter<double>("initial_yaw_rate_std", 0.5);
        initial.gyro_bias = this->declare_parameter<double>("initial_gyro_bias_std", 0.1);

        if (filter == "pf")
        {
            const int particles = this->declare_parameter<int>("num_particles", 500);
            const int seed = this->declare_parameter<int>("seed", 0);
            estimator_ = std::make_unique<ParticleEstimator>(static_cast<size_t>(particles), noise, initial, static_cast<unsigned int>(seed));
        }
        else
        {
            estimator_ = std::make_unique<EkfEstimator>(noise, initial);
        }
        RCLCPP_INFO(this->get_logger(), "Localization filter: %s", filter == "pf" ? "particle filter" : "extended kalman filter");

        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
        state_pub_ = this->create_publisher<ferrari_localization::msg::FilterState>("filter_state", 10);
        particles_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("particles", 1);
        particles_period_ = this->declare_parameter<double>("particles_period_s", 0.1);
        if (publish_tf_)
        {
            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        }

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, true, true);

        if (this->declare_parameter<bool>("stall_detection", true))
        {
            StallParams stall;
            stall.window_s = this->declare_parameter<double>("stall_window_s", stall.window_s);
            stall.min_expected_motion = this->declare_parameter<double>("stall_min_expected_motion", stall.min_expected_motion);
            stall.max_still_residual = this->declare_parameter<double>("stall_max_still_residual", stall.max_still_residual);
            stall.residual_ratio = this->declare_parameter<double>("stall_residual_ratio", stall.residual_ratio);
            stall.confirm_scans = static_cast<int>(this->declare_parameter<int>("stall_confirm_scans", stall.confirm_scans));
            stall_detector_ = std::make_unique<StallDetector>(stall);
            scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS(), std::bind(&LocalizationNode::scanCallback, this, std::placeholders::_1));
        }

        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>("imu", rclcpp::SensorDataQoS(), std::bind(&LocalizationNode::imuCallback, this, std::placeholders::_1));
        wheel_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("wheel_odom", 20, std::bind(&LocalizationNode::wheelOdomCallback, this, std::placeholders::_1));
        timer_ = this->create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz), std::bind(&LocalizationNode::step, this));
    }

private:
    void step()
    {
        if (!started_)
        {
            return;
        }

        const rclcpp::Time now = this->now();
        const double dt = std::min((now - last_step_time_).seconds(), max_predict_dt_);
        last_step_time_ = now;
        if (dt <= 0.0)
        {
            return;
        }

        estimator_->predict(dt);
        publish(now);
    }

    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        if (!started_ || !lookupImuRotation(msg->header.frame_id))
        {
            return;
        }

        const auto &rate = msg->angular_velocity;
        const double gyro_z = (*imu_rotation_ * Eigen::Vector3d(rate.x, rate.y, rate.z)).z();
        measured_gyro_z_ = gyro_z;
        last_imu_time_ = this->now();
        const bool wheel_fresh = (last_imu_time_ - last_wheel_time_).seconds() < wheel_timeout_;
        const bool not_turning = std::abs(gyro_z - estimator_->estimate().state(GYRO_BIAS)) < gyro_still_threshold_;
        if (wheel_fresh && std::abs(last_wheel_speed_) < standstill_speed_ && not_turning)
        {
            estimator_->updateGyroBias(gyro_z, standstill_gyro_variance_);
        }
        else
        {
            estimator_->updateGyro(gyro_z, gyro_variance_);
        }
    }

    bool lookupImuRotation(const std::string &imu_frame)
    {
        if (!imu_rotation_)
        {
            try
            {
                const auto q = tf_buffer_->lookupTransform(base_frame_, imu_frame, tf2::TimePointZero).transform.rotation;
                imu_rotation_ = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
            }
            catch (const tf2::TransformException &e)
            {
                RCLCPP_WARN_SKIPFIRST_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "IMU ignored: %s", e.what());
            }
        }
        return imu_rotation_.has_value();
    }

    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        if (!lidar_pose_ready_)
        {
            try
            {
                const auto t = tf_buffer_->lookupTransform(base_frame_, msg->header.frame_id, tf2::TimePointZero).transform;
                const Eigen::Quaterniond rotation(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
                stall_detector_->setSensorPose(Eigen::Vector2d(t.translation.x, t.translation.y), rotation.toRotationMatrix().topLeftCorner<2, 2>());
                lidar_pose_ready_ = true;
            }
            catch (const tf2::TransformException &e)
            {
                RCLCPP_WARN_SKIPFIRST_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Stall detection waiting: %s", e.what());
                return;
            }
        }

        const RangeScan scan{msg->angle_min, msg->angle_increment, msg->ranges};
        const bool was_stalled = stalled_;
        stalled_ = stall_detector_->addScan(rclcpp::Time(msg->header.stamp).seconds(), scan);
        last_scan_time_ = this->now();
        if (stalled_ && !was_stalled)
        {
            rewind(stall_detector_->stillSince());
            RCLCPP_WARN(this->get_logger(), "Wheels turning but the car is not moving: ignoring wheel odometry");
        }
        else if (!stalled_ && was_stalled)
        {
            RCLCPP_DEBUG(this->get_logger(), "Car moving again: wheel odometry restored");
        }
    }

    void rewind(double stamp_s)
    {
        const auto past = std::find_if(trail_.begin(), trail_.end(), [stamp_s](const Trail &t)
                                       { return t.stamp >= stamp_s; });
        if (past == trail_.end())
        {
            return;
        }
        const Estimate now = estimator_->estimate();
        estimator_->shiftPosition(past->x - now.state(X), past->y - now.state(Y));
        trail_.clear();
    }

    void wheelOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        const rclcpp::Time now = this->now();
        if (stall_detector_ && started_)
        {
            const double dt = (now - last_wheel_time_).seconds();
            const double yaw_rate = std::isfinite(measured_gyro_z_) ? measured_gyro_z_ - estimator_->estimate().state(GYRO_BIAS) : msg->twist.twist.angular.z;
            if (dt > 0.0 && dt < wheel_timeout_)
            {
                stall_detector_->addMotion(dt, msg->twist.twist.linear.x, yaw_rate);
            }
            if (stalled_ && (now - last_scan_time_).seconds() > 1.0)
            {
                stalled_ = false;
            }
        }
        last_wheel_speed_ = msg->twist.twist.linear.x;
        last_wheel_time_ = now;

        if (!started_)
        {
            started_ = true;
            last_step_time_ = last_wheel_time_;
            return;
        }

        measured_kinematic_yaw_rate_ = msg->twist.twist.angular.z;
        const double speed_variance = msg->twist.covariance[0] > 0.0 ? msg->twist.covariance[0] : default_speed_variance_;
        const double yaw_rate_variance = msg->twist.covariance[35] > 0.0 ? msg->twist.covariance[35] : default_yaw_rate_variance_;

        if (stalled_)
        {
            estimator_->updateWheelSpeed(0.0, speed_variance);
            return;
        }
        estimator_->updateWheelSpeed(last_wheel_speed_, speed_variance);
        const bool gyro_fresh = (now - last_imu_time_).seconds() < wheel_timeout_;
        if (!gyro_fresh || std::abs(msg->twist.twist.angular.z - (measured_gyro_z_ - estimator_->estimate().state(GYRO_BIAS))) < kinematic_yaw_rate_gate_)
        {
            estimator_->updateKinematicYawRate(msg->twist.twist.angular.z, yaw_rate_variance);
        }
    }

    void publish(const rclcpp::Time &stamp)
    {
        const Estimate e = estimator_->estimate();
        const double yaw = e.state(YAW);

        trail_.push_back({stamp.seconds(), e.state(X), e.state(Y)});
        while (stamp.seconds() - trail_.front().stamp > 3.0)
        {
            trail_.pop_front();
        }

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = odom_frame_;
        odom.child_frame_id = base_frame_;
        odom.pose.pose.position.x = e.state(X);
        odom.pose.pose.position.y = e.state(Y);
        odom.pose.pose.orientation.z = std::sin(0.5 * yaw);
        odom.pose.pose.orientation.w = std::cos(0.5 * yaw);
        odom.twist.twist.linear.x = e.state(SPEED);
        odom.twist.twist.angular.z = e.state(YAW_RATE);

        odom.pose.covariance.fill(0.0);
        odom.twist.covariance.fill(0.0);
        for (size_t i : {14, 21, 28})
        {
            odom.pose.covariance[i] = 1.0e6;
        }
        for (size_t i : {7, 14, 21, 28})
        {
            odom.twist.covariance[i] = 1.0e6;
        }
        odom.pose.covariance[0] = e.covariance(X, X);
        odom.pose.covariance[1] = e.covariance(X, Y);
        odom.pose.covariance[6] = e.covariance(Y, X);
        odom.pose.covariance[7] = e.covariance(Y, Y);
        odom.pose.covariance[5] = e.covariance(X, YAW);
        odom.pose.covariance[30] = e.covariance(YAW, X);
        odom.pose.covariance[11] = e.covariance(Y, YAW);
        odom.pose.covariance[31] = e.covariance(YAW, Y);
        odom.pose.covariance[35] = e.covariance(YAW, YAW);
        odom.twist.covariance[0] = e.covariance(SPEED, SPEED);
        odom.twist.covariance[35] = e.covariance(YAW_RATE, YAW_RATE);
        odom_pub_->publish(odom);

        publishFilterState(stamp, e);
        publishParticles(stamp);

        if (tf_broadcaster_)
        {
            geometry_msgs::msg::TransformStamped tf;
            tf.header = odom.header;
            tf.child_frame_id = base_frame_;
            tf.transform.translation.x = e.state(X);
            tf.transform.translation.y = e.state(Y);
            tf.transform.rotation = odom.pose.pose.orientation;
            tf_broadcaster_->sendTransform(tf);
        }
    }

    void publishFilterState(const rclcpp::Time &stamp, const Estimate &e)
    {
        ferrari_localization::msg::FilterState msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = odom_frame_;
        msg.x = e.state(X);
        msg.y = e.state(Y);
        msg.yaw = e.state(YAW);
        msg.speed = e.state(SPEED);
        msg.yaw_rate = e.state(YAW_RATE);
        msg.gyro_bias = e.state(GYRO_BIAS);
        msg.x_std = std::sqrt(e.covariance(X, X));
        msg.y_std = std::sqrt(e.covariance(Y, Y));
        msg.yaw_std = std::sqrt(e.covariance(YAW, YAW));
        msg.speed_std = std::sqrt(e.covariance(SPEED, SPEED));
        msg.yaw_rate_std = std::sqrt(e.covariance(YAW_RATE, YAW_RATE));
        msg.gyro_bias_std = std::sqrt(e.covariance(GYRO_BIAS, GYRO_BIAS));
        msg.measured_wheel_speed = last_wheel_speed_;
        msg.measured_kinematic_yaw_rate = measured_kinematic_yaw_rate_;
        msg.measured_gyro_z = measured_gyro_z_;
        msg.wheels_stalled = stalled_;
        state_pub_->publish(msg);
    }

    void publishParticles(const rclcpp::Time &stamp)
    {
        if (particles_pub_->get_subscription_count() == 0 || (stamp - last_particles_stamp_).seconds() < particles_period_)
        {
            return;
        }

        const auto particles = estimator_->particles();
        if (particles.empty())
        {
            return;
        }
        last_particles_stamp_ = stamp;

        geometry_msgs::msg::PoseArray msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = odom_frame_;
        msg.poses.reserve(particles.size());
        for (const auto &particle : particles)
        {
            geometry_msgs::msg::Pose pose;
            pose.position.x = particle(X);
            pose.position.y = particle(Y);
            pose.orientation.z = std::sin(0.5 * particle(YAW));
            pose.orientation.w = std::cos(0.5 * particle(YAW));
            msg.poses.push_back(pose);
        }
        particles_pub_->publish(msg);
    }

    std::unique_ptr<StateEstimator> estimator_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    std::optional<Eigen::Matrix3d> imu_rotation_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<ferrari_localization::msg::FilterState>::SharedPtr state_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr particles_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    std::unique_ptr<StallDetector> stall_detector_;
    rclcpp::Time last_scan_time_{0, 0, RCL_ROS_TIME};
    bool lidar_pose_ready_ = false;
    bool stalled_ = false;

    struct Trail
    {
        double stamp, x, y;
    };
    std::deque<Trail> trail_;

    std::string odom_frame_;
    std::string base_frame_;
    bool publish_tf_ = true;

    double default_speed_variance_ = 0.0;
    double default_yaw_rate_variance_ = 0.0;
    double gyro_variance_ = 0.0;
    double standstill_gyro_variance_ = 0.0;
    double gyro_still_threshold_ = 0.0;
    double kinematic_yaw_rate_gate_ = 0.0;
    double standstill_speed_ = 0.0;
    double max_predict_dt_ = 0.0;
    double wheel_timeout_ = 0.0;

    bool started_ = false;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Time last_step_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_wheel_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_imu_time_{0, 0, RCL_ROS_TIME};
    double last_wheel_speed_ = 0.0;
    double measured_kinematic_yaw_rate_ = std::nan("");
    double measured_gyro_z_ = std::nan("");
    double particles_period_ = 0.1;
    rclcpp::Time last_particles_stamp_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LocalizationNode>());
    rclcpp::shutdown();
    return 0;
}
