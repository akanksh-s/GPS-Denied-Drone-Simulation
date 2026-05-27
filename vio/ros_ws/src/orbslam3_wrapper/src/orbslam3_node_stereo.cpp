#include "orbslam3_wrapper/orbslam3_node.hpp"
#include "orbslam3_wrapper/orbslam3_output.hpp"

using std::placeholders::_1;

/* ===================== Constructor ===================== */
ORBSlam3Node::ORBSlam3Node()
: Node("orbslam3_stereo_inertial")
{
    std::string vocab_path = declare_parameter("vocab_path", "");
    std::string config_path = declare_parameter("config_path", "");

    if (vocab_path.empty() || config_path.empty())
    {
        RCLCPP_FATAL(get_logger(), "vocab_path or config_path not set");
        rclcpp::shutdown();
        return;
    }

    /* ---------- ORB-SLAM3 ---------- */
    slam_ = new ORB_SLAM3::System(
        vocab_path,
        config_path,
        ORB_SLAM3::System::IMU_STEREO,
        //ORB_SLAM3::System::STEREO,
        true   // viewer ON
    );

    /* ---------- Output wrapper (NEW) ---------- */
    output_ = std::make_shared<ORBSlam3Output>(this);

    /* ---------- QoS ---------- */
    auto qos = rclcpp::SensorDataQoS().keep_last(10);

    /* ---------- Subscriptions ---------- */
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu", qos,
        std::bind(&ORBSlam3Node::GrabImu, this, _1));

    sub_left_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/left/Image_raw", qos,
        std::bind(&ORBSlam3Node::GrabImageLeft, this, _1));

    sub_right_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/right/Image_raw", qos,
        std::bind(&ORBSlam3Node::GrabImageRight, this, _1));

    /* ---------- Sync thread ---------- */
    sync_thread_ = new std::thread(&ORBSlam3Node::SyncWithImu, this);

    RCLCPP_INFO(get_logger(), "ORB-SLAM3 Stereo-Inertial node started");
}

/* ===================== Destructor ===================== */
ORBSlam3Node::~ORBSlam3Node()
{
    if (sync_thread_ && sync_thread_->joinable())
        sync_thread_->join();

    //slam_->Shutdown();
    //delete slam_;

    if (slam_)
    {
        RCLCPP_INFO(get_logger(), "Shutting down ORB-SLAM3...");

        slam_->Shutdown();

        // SAVE TRAJECTORIES HERE
        slam_->SaveTrajectoryTUM("/home/tejas/Drone/CameraTrajectory.txt");
        slam_->SaveKeyFrameTrajectoryTUM("/home/tejas/Drone/KeyFrameTrajectory.txt");
        RCLCPP_INFO(get_logger(), "ORB-SLAM3 trajectories saved");

        delete slam_;
        slam_ = nullptr;
    }
}

/* ===================== Callbacks (BUFFER ONLY) ===================== */

void ORBSlam3Node::GrabImu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mtx_imu_);
    imu_buf_.push(msg);
}

void ORBSlam3Node::GrabImageLeft(const sensor_msgs::msg::Image::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mtx_left_);
    if (!left_buf_.empty()) left_buf_.pop();
    left_buf_.push(msg);
}

void ORBSlam3Node::GrabImageRight(const sensor_msgs::msg::Image::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mtx_right_);
    if (!right_buf_.empty()) right_buf_.pop();
    right_buf_.push(msg);
}

/* ===================== Sync Thread ===================== */

void ORBSlam3Node::SyncWithImu()
{
    const double max_stereo_dt = 0.090;  // 90 ms

    while (rclcpp::ok())
    {
        if (left_buf_.empty() || right_buf_.empty() || imu_buf_.empty())
            continue;

        double t_left  = stampToSec(left_buf_.front()->header.stamp);
        double t_right = stampToSec(right_buf_.front()->header.stamp);

        if (std::fabs(t_left - t_right) > max_stereo_dt)
            continue;

        {
            std::lock_guard<std::mutex> lock(mtx_imu_);
            if (t_left > stampToSec(imu_buf_.back()->header.stamp))
                continue;
        }

        /* ---------- SAFELY COPY IMAGE MESSAGES ---------- */
        sensor_msgs::msg::Image::SharedPtr left_msg;
        sensor_msgs::msg::Image::SharedPtr right_msg;

        {
            std::lock_guard<std::mutex> lock_l(mtx_left_);
            left_msg = left_buf_.front();
            left_buf_.pop();
        }
        {
            std::lock_guard<std::mutex> lock_r(mtx_right_);
            right_msg = right_buf_.front();
            right_buf_.pop();
        }

        /* ---------- CLONE IMAGE DATA ---------- */
        cv::Mat imL = cv_bridge::toCvShare(left_msg)->image.clone();
        cv::Mat imR = cv_bridge::toCvShare(right_msg)->image.clone();

        /* ---------- Collect IMU ---------- */
        std::vector<ORB_SLAM3::IMU::Point> vImu;
        {
            std::lock_guard<std::mutex> lock(mtx_imu_);
            while (!imu_buf_.empty() &&
                   stampToSec(imu_buf_.front()->header.stamp) <= t_left)
            {
                auto imu = imu_buf_.front();
                imu_buf_.pop();

                double t = stampToSec(imu->header.stamp);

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
                //RCLCPP_INFO(get_logger(), "IMU size: %zu", vImu.size()); 
            }
        }

        // /* ---------- ORB-SLAM3 TRACKING ---------- */
        // Sophus::SE3f Tcw = slam_->TrackStereo(imL, imR, t_left, vImu);

        // /* ---------- Convert pose (CRITICAL LINE) ---------- */
        // Eigen::Matrix4f Twc = Tcw.inverse().matrix();

        // /* ---------- Publish outputs ---------- */
        // output_->publish(Twc, t_left);  
        cout << "camera time " << t_left << std::endl;
        cout << "IMU time " << vImu.back().t << std::endl;
        RCLCPP_INFO(get_logger(), "IMU size: %zu", vImu.size());
        Sophus::SE3f Tcw = slam_->TrackStereo(imL, imR, t_left, vImu);

        //Sophus::SE3f Tcw = slam_->TrackStereo(imL, imR, t_left);


        // if (slam_->GetTrackingState() == ORB_SLAM3::Tracking::NO_IMAGES_YET)
        //     RCLCPP_WARN(get_logger(), "No images yet");
        //     return;

        if (slam_->GetTrackingState() == ORB_SLAM3::Tracking::OK)
            RCLCPP_INFO(get_logger(), "Tracking done");
    

        Eigen::Matrix4f Twc = Tcw.inverse().matrix();
        output_->publish(Twc, t_left);
    }
}

/* ===================== Helpers ===================== */

double ORBSlam3Node::stampToSec(const builtin_interfaces::msg::Time &t)
{
    return t.sec + 1e-9 * t.nanosec;
}

/* ===================== main ===================== */

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ORBSlam3Node>());
    rclcpp::shutdown();
    return 0;
}
