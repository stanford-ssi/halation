#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <fstream>
#include <vector>
#include <cmath>

struct Sample
{
  float x, y, z, intensity;
};

class CaptureNode : public rclcpp::Node
{
public:
  CaptureNode() : rclcpp::Node("capture_frame")
  {
    this->sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/rslidar_points",
        rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::SharedPtr msg)
        {
          RCLCPP_INFO(get_logger(), "[LOG] %u points", msg->width * msg->height);
          sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
          sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
          sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");
          sensor_msgs::PointCloud2ConstIterator<float> iter_intensity(*msg, "intensity");
          std::vector<Sample> samples;
          for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++iter_intensity)
          {
            if (std::isnan(*iter_x))
              continue;
            samples.push_back({*iter_x, *iter_y, *iter_z, *iter_intensity});
          }
          std::ofstream out("frame.ply");
          // .ply header
          out << "ply\n"
              << "format ascii 1.0\n"
              << "element vertex " << samples.size() << "\n"
              << "property float x\n"
              << "property float y\n"
              << "property float z\n"
              << "property float intensity\n"
              << "end_header\n";
          for (const auto &s : samples)
          {
            out << s.x << " " << s.y << " " << s.z << " " << s.intensity << "\n";
          }
          RCLCPP_INFO(get_logger(), "[LOG] saved %zu points to frame.ply", samples.size());
          rclcpp::shutdown();
        });
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CaptureNode>();
  rclcpp::spin(node);

  return 0;
}
