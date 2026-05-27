#include "orbslam3_wrapper/orbslam3_node.hpp"

#include <cv_bridge/cv_bridge.hpp>

#include <thread>
#include <chrono>
#include <cmath>

using std::placeholders::_1;

/* ===================== Constructor ===================== */

ORBSlam3Node::ORBSlam3Node()
: Node("orbslam3_stereo_inertial")
{
    std::string vocab_path  = declare_parameter("vocab_path", "");
    std::string config_path = declare_parameter("config_path", "");

    if (vocab_path.empty() || config_path.empty())
    {
        RCLCPP_FATAL(get_logger(), "vocab_path or config_path not set");
        rclcpp::shutdown();
        return;
    }

    slam_ = new ORB_SLAM3::System(
        vocab_path,
        config_path,
        ORB_SLAM3::System::IMU_STEREO,
        true
    );

    auto image_qos = rclcpp::SensorDataQoS().keep_last(5);
    auto imu_qos   = rclcpp::SensorDataQoS().keep_last(50);

    sub_left_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/left/Image_raw",
        image_qos,
        std::bind(&ORBSlam3Node::GrabImageLeft, this, _1));

    sub_right_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/right/Image_raw",
        image_qos,
        std::bind(&ORBSlam3Node::GrabImageRight, this, _1));

    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu",
        imu_qos,
        std::bind(&ORBSlam3Node::GrabImu, this, _1));

    running_ = true;
    sync_thread_ = std::thread(&ORBSlam3Node::SyncWithImu, this);

    RCLCPP_INFO(get_logger(), "ORB-SLAM3 Stereo-Inertial node started");
}

/* ===================== Destructor ===================== */

ORBSlam3Node::~ORBSlam3Node()
{
    running_ = false;
    if (sync_thread_.joinable())
        sync_thread_.join();

    slam_->Shutdown();
    delete slam_;
}

/* ===================== Callbacks ===================== */

void ORBSlam3Node::GrabImageLeft(const sensor_msgs::msg::Image::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mtx_left_);
    left_buf_.push(msg);
    if (left_buf_.size() > 10)
        left_buf_.pop();
}

void ORBSlam3Node::GrabImageRight(const sensor_msgs::msg::Image::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mtx_right_);
    right_buf_.push(msg);
    if (right_buf_.size() > 10)
        right_buf_.pop();
}

void ORBSlam3Node::GrabImu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mtx_imu_);
    imu_buf_.push(msg);
}

/* ===================== Sync Thread ===================== */

void ORBSlam3Node::SyncWithImu()
{
    const double max_stereo_dt = 0.100;  // 3 ms
    double last_frame_time = -1.0;

    while (rclcpp::ok() && running_)
    {
        sensor_msgs::msg::Image::SharedPtr left_msg, right_msg;

        /* ---------- Match stereo ---------- */
        {
            std::lock_guard<std::mutex> lock_l(mtx_left_);
            std::lock_guard<std::mutex> lock_r(mtx_right_);

            if (left_buf_.empty() || right_buf_.empty())
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }

            double tL = stampToSec(left_buf_.front()->header.stamp);
            double tR = stampToSec(right_buf_.front()->header.stamp);

            if (std::fabs(tL - tR) > max_stereo_dt)
            {
                if (tL < tR) left_buf_.pop();
                else         right_buf_.pop();

                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }

            left_msg  = left_buf_.front();  left_buf_.pop();
            right_msg = right_buf_.front(); right_buf_.pop();
        }

        double t_frame = stampToSec(left_msg->header.stamp);

        cv::Mat imL = cv_bridge::toCvShare(left_msg)->image.clone();
        cv::Mat imR = cv_bridge::toCvShare(right_msg)->image.clone();

        std::vector<ORB_SLAM3::IMU::Point> vImu;

        /* ---------- Collect IMU ---------- */
        {
            std::lock_guard<std::mutex> lock_imu(mtx_imu_);

            while (!imu_buf_.empty())
            {
                double t = stampToSec(imu_buf_.front()->header.stamp);

                if (last_frame_time >= 0.0 && t <= last_frame_time)
                {
                    imu_buf_.pop();
                    continue;
                }

                if (t > t_frame)
                    break;

                auto imu = imu_buf_.front();
                imu_buf_.pop();

                vImu.emplace_back(
                    cv::Point3f(
                        imu->linear_acceleration.x,
                        imu->linear_acceleration.y,
                        imu->linear_acceleration.z),
                    cv::Point3f(
                        imu->angular_velocity.x,
                        imu->angular_velocity.y,
                        imu->angular_velocity.z),
                    t);
            }
        }

        if (vImu.size() < 5)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        slam_->TrackStereo(imL, imR, t_frame, vImu);
        last_frame_time = t_frame;
    }
}

/* ===================== Time Helper ===================== */

double ORBSlam3Node::stampToSec(const builtin_interfaces::msg::Time &t)
{
    static bool init = false;
    static double t0 = 0.0;

    double ts = t.sec + 1e-9 * t.nanosec;
    if (!init)
    {
        t0 = ts;
        init = true;
    }
    return ts - t0;
}

/* ===================== main ===================== */

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<ORBSlam3Node>();

    rclcpp::executors::MultiThreadedExecutor exec(
        rclcpp::ExecutorOptions(), 4);

    exec.add_node(node);
    exec.spin();

    rclcpp::shutdown();
    return 0;
}
