#include "orbslam3_wrapper/orbslam3_output.hpp"

#include <Eigen/Geometry>

ORBSlam3Output::ORBSlam3Output(rclcpp::Node * node)
: node_(node)
{
  pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("pose", 10);
  odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
  path_pub_ = node_->create_publisher<nav_msgs::msg::Path>("path", 10);

  path_.header.frame_id = "map";
  tf_br_ = std::make_shared<tf2_ros::TransformBroadcaster>(node_);
  T_bc_.setIdentity();

  // Rotation (IMU/base_link → camera optical)
  T_bc_.block<3,3>(0,0) <<
      0,  0,  1,
      -1,  0,  0,
      0, -1,  0;

  // Translation
  T_bc_(0,3) = 0.12;
  T_bc_(1,3) = 0.03;
  T_bc_(2,3) = 0.242;

}

void ORBSlam3Output::publish(const Eigen::Matrix4f &Twc, double timestamp)
{
  // Eigen::Vector3f t = Twc.block<3,1>(0,3);
  // Eigen::Quaternionf q(Twc.block<3,3>(0,0));
  Eigen::Matrix4f T_cb_ = T_bc_.inverse();
  Eigen::Matrix4f Twb = Twc * T_cb_;

  Eigen::Vector3f t = Twb.block<3,1>(0,3);
  Eigen::Quaternionf q(Twb.block<3,3>(0,0));

  rclcpp::Time stamp(static_cast<int64_t>(timestamp * 1e9));

  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = stamp;
  pose.header.frame_id = "map";

  pose.pose.position.x = t.x();
  pose.pose.position.y = t.y();
  pose.pose.position.z = t.z();

  pose.pose.orientation.x = q.x();
  pose.pose.orientation.y = q.y();
  pose.pose.orientation.z = q.z();
  pose.pose.orientation.w = q.w();

  pose_pub_->publish(pose);

  nav_msgs::msg::Odometry odom;
  odom.header = pose.header;
  odom.child_frame_id = "base_link";
  odom.pose.pose = pose.pose;
  odom_pub_->publish(odom);

  path_.header.stamp = stamp;
  path_.poses.push_back(pose);
  path_pub_->publish(path_);

  geometry_msgs::msg::TransformStamped tf;
  tf.header = pose.header;
  tf.child_frame_id = "base_link";

  tf.transform.translation.x = t.x();
  tf.transform.translation.y = t.y();
  tf.transform.translation.z = t.z();
  tf.transform.rotation = pose.pose.orientation;

  tf_br_->sendTransform(tf);
}
