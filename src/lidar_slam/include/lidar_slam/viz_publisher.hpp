#pragma once

#include <Eigen/Geometry>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <vector>

// Foxglove output in the "map" frame: TF map -> rslidar, /slam/path, /slam/scan, and /slam/map on request.
class VizPublisher
{
public:
  explicit VizPublisher(rclcpp::Node &node)
      : tf_(node),
        path_pub_(node.create_publisher<nav_msgs::msg::Path>("/slam/path", 10)),
        scan_pub_(node.create_publisher<sensor_msgs::msg::PointCloud2>("/slam/scan", 10)),
        map_pub_(node.create_publisher<sensor_msgs::msg::PointCloud2>("/slam/map", rclcpp::QoS(1).transient_local()))
  {
    path_.header.frame_id = "map";
  }

  void publish(
      const Eigen::Isometry3d &T_map_lidar, const std::vector<Eigen::Vector3d> &scan,
      const builtin_interfaces::msg::Time &stamp)
  {
    auto tf = tf2::eigenToTransform(T_map_lidar);
    tf.header.stamp = stamp;
    tf.header.frame_id = "map";
    tf.child_frame_id = "rslidar";
    tf_.sendTransform(tf);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = tf.header;
    pose.pose = tf2::toMsg(T_map_lidar);
    path_.header.stamp = stamp;
    path_.poses.push_back(pose);
    path_pub_->publish(path_);

    scan_pub_->publish(toCloud(scan, T_map_lidar, stamp));
  }

  void publishMap(const std::vector<Eigen::Vector3d> &pts, const builtin_interfaces::msg::Time &stamp)
  {
    map_pub_->publish(toCloud(pts, Eigen::Isometry3d::Identity(), stamp));
  }

private:
  static sensor_msgs::msg::PointCloud2 toCloud(
      const std::vector<Eigen::Vector3d> &pts,
      const Eigen::Isometry3d &T,
      const builtin_interfaces::msg::Time &stamp)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = "map";
    sensor_msgs::PointCloud2Modifier(cloud).setPointCloud2FieldsByString(1, "xyz");
    sensor_msgs::PointCloud2Modifier(cloud).resize(pts.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (const auto &p : pts)
    {
      const Eigen::Vector3d q = T * p;
      *x = q.x();
      *y = q.y();
      *z = q.z();
      ++x;
      ++y;
      ++z;
    }
    return cloud;
  }

  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  nav_msgs::msg::Path path_;
};
