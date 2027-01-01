#include <deque>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float32.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "ferrari_planning/clearance.hpp"

class LocalPlannerNode : public rclcpp::Node
{
public:
    explicit LocalPlannerNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    void localPathPublisher();

private:
    void globalPathCallback(const nav_msgs::msg::Path::SharedPtr msg);
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
    bool globalPathInOdomFrame(nav_msgs::msg::Path &path);
    void publishLocalPath();
    void stopBeforeObstacles(nav_msgs::msg::Path &path);

    void updateClosestIndex();
    ferrari_planning::PlannerPose plannerPose(const geometry_msgs::msg::PoseStamped &pose) const;
    const nav_msgs::msg::Path getLocalPath(double lookahead_distance, double point_spacing);

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_path_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr clearance_pub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::TimerBase::SharedPtr timer_;

    nav_msgs::msg::Path local_path_;
    nav_msgs::msg::Path global_path_;
    nav_msgs::msg::Odometry odom_;

    std::size_t closest_path_index_;
    std::vector<std::size_t> segment_ends_;
    std::size_t segment_ = 0;
    std::string odom_frame_ = "odom";
    std::deque<std::pair<rclcpp::Time, std::vector<ferrari_planning::Point>>> scans_;
    ferrari_planning::BodyShape body_;
    double clearance_margin_ = 0.02;
    double stop_margin_m_ = 0.2;
    double scan_memory_s_ = 0.6;
    double scan_timeout_s_ = 0.5;
    double tf_tolerance_s_ = 0.2;
    double lookahead_distance_;
    double point_spacing_;
};
