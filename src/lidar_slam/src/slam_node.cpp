#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <Eigen/Dense>
#include <vector>
#include <small_gicp/util/vector3i_hash.hpp>
#include <cmath>
#include <unordered_map>
#include <small_gicp/registration/registration_helper.hpp>
#include "lidar_slam/viz_publisher.hpp"

const float MIN_DIST = 1.0f;
const double SCAN_VOXEL = 0.125; // per-frame downsample/ICP resolution
const double MAP_VOXEL = 0.05;   // global map resolution

struct Cell
{
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  int count = 0;
};

class VoxelMap
{
public:
  double voxel_size;
  VoxelMap(double _voxel_size) : voxel_size(_voxel_size) {};
  std::unordered_map<Eigen::Vector3i, Cell, small_gicp::XORVector3iHash> map_pts;

  void insert(const std::vector<Eigen::Vector3d> &pts)
  {
    for (const auto &pt : pts)
    {
      Eigen::Vector3i key = (pt / this->voxel_size).array().floor().cast<int>();
      Cell &c = map_pts[key];
      c.count += 1;
      c.sum += pt;
    }
  }

  std::vector<Eigen::Vector3d> points() const
  {
    std::vector<Eigen::Vector3d> out;
    for (const auto &[key, cell] : map_pts)
    {
      out.push_back(cell.sum / cell.count);
    }
    return out;
  };
};

class SlamNode : public rclcpp::Node
{
public:
  small_gicp::RegistrationSetting setting;
  Eigen::Isometry3d last_delta;
  // T_world holds the current translation/rotation relative to start
  // T_world * local_pt -> converts to the point in world space!!
  Eigen::Isometry3d T_world;
  std::vector<Eigen::Vector3d> local_prev;
  VizPublisher viz;
  VoxelMap world_map;
  int frame_count;

  SlamNode() : rclcpp::Node("slam"),
               viz(*this),
               world_map(MAP_VOXEL)
  {
    last_delta = Eigen::Isometry3d::Identity();
    T_world = Eigen::Isometry3d::Identity();
    setting.num_threads = 6;
    setting.max_correspondence_distance = 1.0;
    setting.downsampling_resolution = SCAN_VOXEL;
    frame_count = 0;

    this->sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/rslidar_points",
        rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::SharedPtr msg)
        {
          uint32_t num_points = msg->width * msg->height;
          RCLCPP_INFO(get_logger(), "[LOG] %u points", num_points);
          sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
          sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
          sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

          std::vector<Eigen::Vector3d> points;
          points.reserve(num_points);

          for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
          {
            if (std::isnan(*iter_x))
              continue;

            if (((*iter_x) * (*iter_x) + (*iter_y) * (*iter_y) + (*iter_z) * (*iter_z)) > MIN_DIST)
            {
              points.emplace_back(*iter_x, *iter_y, *iter_z);
            }
          }
          RCLCPP_INFO(get_logger(), "[LOG] %zu points cleaned", points.size());

          VoxelMap scan_map(SCAN_VOXEL);
          scan_map.insert(points);
          auto local_downsampled = scan_map.points();

          RCLCPP_INFO(get_logger(), "[LOG] %zu downsampled", local_downsampled.size());

          if (local_prev.empty())
          {
            local_prev = local_downsampled;
            world_map.insert(local_downsampled);
            return;
          }
          auto result = small_gicp::align(local_prev, local_downsampled, last_delta, setting);
          last_delta = result.T_target_source;
          local_prev = local_downsampled;
          T_world = T_world * result.T_target_source;

          RCLCPP_INFO(
              get_logger(), "pos %.3f %.3f %.3f | conv %d iters %zu inliers %zu",
              T_world.translation().x(), T_world.translation().y(), T_world.translation().z(),
              result.converged, result.iterations, result.num_inliers);

          std::vector<Eigen::Vector3d> world_pts;
          for (const auto &pt : local_downsampled)
          {
            world_pts.push_back(T_world * pt);
          }

          world_map.insert(world_pts);
          viz.publish(T_world, local_downsampled, msg->header.stamp);

          if (++frame_count % 10 == 0)
          {
            viz.publishMap(world_map.points(), msg->header.stamp);
          }
        });
  }

private:
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SlamNode>();
  rclcpp::spin(node);

  return 0;
}
