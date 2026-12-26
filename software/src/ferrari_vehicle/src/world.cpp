#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

class WorldNode : public rclcpp::Node
{
public:
    WorldNode() : Node("world_node")
    {
        this->declare_parameter<std::string>("frame_id", "map");
        this->declare_parameter<std::vector<double>>("hall", std::vector<double>{});
        this->declare_parameter<std::vector<double>>("boxes", std::vector<double>{});
        this->declare_parameter<double>("wall_height", 0.5);
        this->declare_parameter<double>("box_height", 0.3);

        markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("markers", rclcpp::QoS(1).transient_local());

        validate_callback_ = this->add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter> &parameters)
                                                                  {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            for (const auto &parameter : parameters)
            {
                if (parameter.get_name() == "hall" && parameter.as_double_array().size() != 4)
                {
                    result.successful = false;
                    result.reason = "hall needs x_min, x_max, y_min, y_max";
                }
                if (parameter.get_name() == "boxes" && parameter.as_double_array().size() % 4 != 0)
                {
                    result.successful = false;
                    result.reason = "boxes needs groups of x, y, width, height";
                }
            }
            return result; });
        publish_callback_ = this->add_post_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &)
                                                                   { publishWorld(); });

        publishWorld();
    }

private:
    void publishWorld()
    {
        visualization_msgs::msg::MarkerArray world;
        visualization_msgs::msg::Marker clear;
        clear.header.frame_id = this->get_parameter("frame_id").as_string();
        clear.action = visualization_msgs::msg::Marker::DELETEALL;
        world.markers.push_back(clear);

        const auto hall = this->get_parameter("hall").as_double_array();
        if (hall.size() == 4)
        {
            const double height = this->get_parameter("wall_height").as_double();
            const double cx = (hall[0] + hall[1]) / 2.0, cy = (hall[2] + hall[3]) / 2.0;
            const double length_x = hall[1] - hall[0] + 2.0 * kWallThickness, length_y = hall[3] - hall[2];
            const auto grey = color(0.6f, 0.6f, 0.6f, 0.5f);
            addCube(world, "walls", 0, cx, hall[2] - kWallThickness / 2.0, length_x, kWallThickness, height, grey);
            addCube(world, "walls", 1, cx, hall[3] + kWallThickness / 2.0, length_x, kWallThickness, height, grey);
            addCube(world, "walls", 2, hall[0] - kWallThickness / 2.0, cy, kWallThickness, length_y, height, grey);
            addCube(world, "walls", 3, hall[1] + kWallThickness / 2.0, cy, kWallThickness, length_y, height, grey);
        }

        const auto boxes = this->get_parameter("boxes").as_double_array();
        const double box_height = this->get_parameter("box_height").as_double();
        for (size_t i = 0; i + 3 < boxes.size(); i += 4)
        {
            addCube(world, "boxes", static_cast<int>(i / 4), boxes[i], boxes[i + 1], boxes[i + 2], boxes[i + 3], box_height, color(0.9f, 0.5f, 0.1f, 0.8f));
        }

        markers_pub_->publish(world);
    }

    static std_msgs::msg::ColorRGBA color(float r, float g, float b, float a)
    {
        std_msgs::msg::ColorRGBA value;
        value.r = r;
        value.g = g;
        value.b = b;
        value.a = a;
        return value;
    }

    void addCube(visualization_msgs::msg::MarkerArray &world, const std::string &ns, int id, double x, double y, double size_x, double size_y, double height, const std_msgs::msg::ColorRGBA &rgba) const
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = world.markers.front().header.frame_id;
        marker.ns = ns;
        marker.id = id;
        marker.type = visualization_msgs::msg::Marker::CUBE;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.position.x = x;
        marker.pose.position.y = y;
        marker.pose.position.z = height / 2.0;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = size_x;
        marker.scale.y = size_y;
        marker.scale.z = height;
        marker.color = rgba;
        world.markers.push_back(marker);
    }

    static constexpr double kWallThickness = 0.05;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validate_callback_;
    rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr publish_callback_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WorldNode>());
    rclcpp::shutdown();
    return 0;
}
