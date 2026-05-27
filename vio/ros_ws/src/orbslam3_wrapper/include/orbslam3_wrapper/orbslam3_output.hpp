#pragma once
#include <GL/glew.h> 
#include <GL/gl.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <Eigen/Core>

class ORBSlam3Output
{
public:
  explicit ORBSlam3Output(rclcpp::Node * node);

  // ✅ NO Sophus here
  void publish(const Eigen::Matrix4f &Twc, double timestamp);

private:
  rclcpp::Node * node_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

  nav_msgs::msg::Path path_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_br_;

  Eigen::Matrix4f T_bc_;

};
