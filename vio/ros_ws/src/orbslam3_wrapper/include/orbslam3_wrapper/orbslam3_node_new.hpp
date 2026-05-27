#pragma once

#include <GL/glew.h> 
#include <GL/gl.h>

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <opencv2/core.hpp>

#include <System.h>
#include <ImuTypes.h>

#include <thread>
#include <mutex>
#include <queue>
#include <atomic>
#include <vector>

class ORBSlam3Node : public rclcpp::Node
{
public:
    ORBSlam3Node();
    ~ORBSlam3Node();

private:
    /* ---------- ROS callbacks ---------- */
    void GrabImageLeft(const sensor_msgs::msg::Image::SharedPtr msg);
    void GrabImageRight(const sensor_msgs::msg::Image::SharedPtr msg);
    void GrabImu(const sensor_msgs::msg::Imu::SharedPtr msg);

    /* ---------- Sync thread ---------- */
    void SyncWithImu();

    /* ---------- Time helper ---------- */
    double stampToSec(const builtin_interfaces::msg::Time &t);

private:
    /* ---------- ORB-SLAM3 ---------- */
    ORB_SLAM3::System *slam_{nullptr};

    /* ---------- Subscriptions ---------- */
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_left_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_right_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr   sub_imu_;

    /* ---------- Buffers ---------- */
    std::queue<sensor_msgs::msg::Image::SharedPtr> left_buf_;
    std::queue<sensor_msgs::msg::Image::SharedPtr> right_buf_;
    std::queue<sensor_msgs::msg::Imu::SharedPtr>   imu_buf_;

    /* ---------- Mutexes ---------- */
    std::mutex mtx_left_;
    std::mutex mtx_right_;
    std::mutex mtx_imu_;

    /* ---------- Sync thread ---------- */
    std::thread sync_thread_;
    std::atomic<bool> running_{false};
};
