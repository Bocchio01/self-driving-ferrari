#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "ferrari_vehicle/msg/odom_lite.hpp"

struct Segment
{
    double x1, y1, x2, y2;
    double z_min, z_max;
};

class LidarSimulatorNode : public rclcpp::Node
{
public:
    LidarSimulatorNode() : Node("lidar_simulator_node")
    {
        base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
        bins_ = this->declare_parameter<int>("scan_bins", 450);
        range_min_ = this->declare_parameter<double>("range_min", 0.02);
        range_max_ = this->declare_parameter<double>("range_max", 12.0);
        noise_std_ = this->declare_parameter<double>("range_noise_std", 0.01);
        frame_id_ = this->declare_parameter<std::string>("frame_id", "lidar_link");
        const double rate_hz = this->declare_parameter<double>("rate_hz", 10.0);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, true, true);

        scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
        world_sub_ = this->create_subscription<visualization_msgs::msg::MarkerArray>("world", rclcpp::QoS(1).transient_local(),
                                                                                    std::bind(&LidarSimulatorNode::worldCallback, this, std::placeholders::_1));
        truth_sub_ = this->create_subscription<ferrari_vehicle::msg::OdomLite>("ground_truth", 10,
                                                                               [this](const ferrari_vehicle::msg::OdomLite::SharedPtr msg)
                                                                               {
                                                                                   x_ = msg->pose.position.x;
                                                                                   y_ = msg->pose.position.y;
                                                                                   const auto &q = msg->pose.orientation;
                                                                                   yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                                                                                   pose_stamp_ = msg->header.stamp;
                                                                                   has_pose_ = true;
                                                                               });

        timer_ = this->create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz), std::bind(&LidarSimulatorNode::publishScan, this));
    }

private:
    void worldCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg)
    {
        segments_.clear();
        for (const auto &marker : msg->markers)
        {
            if (marker.type == visualization_msgs::msg::Marker::CUBE && marker.action == visualization_msgs::msg::Marker::ADD)
            {
                addCube(marker);
            }
        }
        has_world_ = true;
    }

    void addCube(const visualization_msgs::msg::Marker &marker)
    {
        const auto &q = marker.pose.orientation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        const double c = std::cos(yaw), s = std::sin(yaw);
        const double half_x = marker.scale.x / 2.0, half_y = marker.scale.y / 2.0;
        const double z_min = marker.pose.position.z - marker.scale.z / 2.0;
        const double z_max = marker.pose.position.z + marker.scale.z / 2.0;
        const std::array<std::array<double, 2>, 4> offsets{{{-half_x, -half_y}, {half_x, -half_y}, {half_x, half_y}, {-half_x, half_y}}};
        std::array<std::array<double, 2>, 4> corners{};
        for (size_t i = 0; i < offsets.size(); ++i)
        {
            corners[i] = {marker.pose.position.x + c * offsets[i][0] - s * offsets[i][1],
                          marker.pose.position.y + s * offsets[i][0] + c * offsets[i][1]};
        }
        for (size_t i = 0; i < corners.size(); ++i)
        {
            const auto &a = corners[i];
            const auto &b = corners[(i + 1) % corners.size()];
            segments_.push_back({a[0], a[1], b[0], b[1], z_min, z_max});
        }
    }

    double raycast(double ox, double oy, double oz, double dx, double dy, double dz) const
    {
        double best = std::numeric_limits<double>::infinity();
        for (const auto &s : segments_)
        {
            const double ex = s.x2 - s.x1, ey = s.y2 - s.y1;
            const double denominator = dx * ey - dy * ex;
            if (std::abs(denominator) < 1e-12)
            {
                continue;
            }
            const double t = ((s.x1 - ox) * ey - (s.y1 - oy) * ex) / denominator;
            const double u = ((s.x1 - ox) * dy - (s.y1 - oy) * dx) / denominator;
            const double z = oz + t * dz;
            if (t > 0.0 && u >= 0.0 && u <= 1.0 && z >= s.z_min && z <= s.z_max && t < best)
            {
                best = t;
            }
        }
        return best;
    }

    bool lookupLidarPose()
    {
        if (!lidar_in_base_)
        {
            try
            {
                const auto t = tf_buffer_->lookupTransform(base_frame_, frame_id_, tf2::TimePointZero).transform;
                lidar_in_base_ = tf2::Transform(tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
                                                tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
            }
            catch (const tf2::TransformException &e)
            {
                RCLCPP_WARN_SKIPFIRST_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "No scan: %s", e.what());
            }
        }
        return lidar_in_base_.has_value();
    }

    void publishScan()
    {
        if (!has_world_)
        {
            RCLCPP_WARN_SKIPFIRST_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "No scan: waiting for the world markers");
            return;
        }
        if (!has_pose_ || !lookupLidarPose())
        {
            return;
        }

        const double cos_yaw = std::cos(yaw_), sin_yaw = std::sin(yaw_);
        const tf2::Vector3 &position = lidar_in_base_->getOrigin();
        const double ox = x_ + cos_yaw * position.x() - sin_yaw * position.y();
        const double oy = y_ + sin_yaw * position.x() + cos_yaw * position.y();

        sensor_msgs::msg::LaserScan scan;
        scan.header.stamp = pose_stamp_;
        scan.header.frame_id = frame_id_;
        scan.angle_min = static_cast<float>(-M_PI);
        scan.angle_increment = static_cast<float>(2.0 * M_PI / bins_);
        scan.angle_max = static_cast<float>(-M_PI + scan.angle_increment * (bins_ - 1));
        scan.scan_time = 0.0f;
        scan.range_min = static_cast<float>(range_min_);
        scan.range_max = static_cast<float>(range_max_);
        scan.ranges.resize(bins_);
        scan.intensities.assign(bins_, 100.0f);

        std::normal_distribution<double> noise(0.0, noise_std_ > 0.0 ? noise_std_ : 1.0);
        for (int i = 0; i < bins_; ++i)
        {
            const double beam = -M_PI + i * scan.angle_increment;
            const tf2::Vector3 direction = lidar_in_base_->getBasis() * tf2::Vector3(std::cos(beam), std::sin(beam), 0.0);
            double range = raycast(ox, oy, position.z(),
                                   cos_yaw * direction.x() - sin_yaw * direction.y(),
                                   sin_yaw * direction.x() + cos_yaw * direction.y(),
                                   direction.z());
            if (direction.z() < 0.0 && position.z() > 0.0)
            {
                range = std::min(range, position.z() / -direction.z());
            }
            if (std::isfinite(range) && noise_std_ > 0.0)
            {
                range += noise(rng_);
            }
            scan.ranges[i] = (range >= range_min_ && range <= range_max_) ? static_cast<float>(range) : std::numeric_limits<float>::infinity();
        }
        scan_pub_->publish(scan);
    }

    std::vector<Segment> segments_;
    bool has_world_ = false;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    std::optional<tf2::Transform> lidar_in_base_;
    std::string base_frame_;
    int bins_ = 450;
    double range_min_ = 0.02, range_max_ = 12.0, noise_std_ = 0.01;
    std::string frame_id_;
    double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
    bool has_pose_ = false;
    builtin_interfaces::msg::Time pose_stamp_;
    std::mt19937 rng_{7};

    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
    rclcpp::Subscription<ferrari_vehicle::msg::OdomLite>::SharedPtr truth_sub_;
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr world_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LidarSimulatorNode>());
    rclcpp::shutdown();
    return 0;
}
