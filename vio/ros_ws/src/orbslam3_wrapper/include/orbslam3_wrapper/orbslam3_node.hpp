#pragma once

#include <GL/glew.h> 
#include <GL/gl.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <builtin_interfaces/msg/time.hpp>

#include <System.h>
#include <ImuTypes.h>

#include <opencv2/core/core.hpp>
#include <cv_bridge/cv_bridge.hpp>

#include <queue>
#include <mutex>
#include <thread>

#include "orbslam3_wrapper/orbslam3_output.hpp"

class ORBSlam3Node : public rclcpp::Node
{
public:
    ORBSlam3Node();
    ~ORBSlam3Node();

private:
    /* ---------- ROS callbacks (buffer only) ---------- */
    void GrabImu(const sensor_msgs::msg::Imu::SharedPtr msg);
    void GrabImageLeft(const sensor_msgs::msg::Image::SharedPtr msg);
    void GrabImageRight(const sensor_msgs::msg::Image::SharedPtr msg);

    /* ---------- Sync + SLAM thread ---------- */
    void SyncWithImu();

    /* ---------- Helpers ---------- */
    double stampToSec(const builtin_interfaces::msg::Time &t);
    cv::Mat getGrayImage(const sensor_msgs::msg::Image::SharedPtr &msg);
    cv::Point3f transformAcceleration(const sensor_msgs::msg::Imu::SharedPtr &imu);
    cv::Point3f transformGyroscope(const sensor_msgs::msg::Imu::SharedPtr &imu);

private:
    /* ---------- ORB-SLAM3 ---------- */
    ORB_SLAM3::System *slam_;

    /* ---------- Output bridge ---------- */
    std::shared_ptr<ORBSlam3Output> output_;

    /* ---------- Buffers ---------- */
    std::queue<sensor_msgs::msg::Imu::SharedPtr> imu_buf_;
    std::queue<sensor_msgs::msg::Image::SharedPtr> left_buf_;
    std::queue<sensor_msgs::msg::Image::SharedPtr> right_buf_;

    std::mutex mtx_imu_;
    std::mutex mtx_left_;
    std::mutex mtx_right_;

    /* ---------- ROS subscriptions ---------- */
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_left_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_right_;

    /* ---------- Sync thread ---------- */
    std::thread *sync_thread_;

    /* ---------- Tracking state ---------- */
    double last_image_time_;
    bool is_initialized_;

    /* ---------- Optional: Online rectification members ---------- */
    // Uncomment if you need online rectification
    // cv::Mat K_l_, D_l_, R_l_, P_l_;
    // cv::Mat K_r_, D_r_, R_r_, P_r_;
    // cv::Mat M1l_, M2l_, M1r_, M2r_;
};