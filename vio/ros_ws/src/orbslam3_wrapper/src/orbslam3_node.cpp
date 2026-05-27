#include "orbslam3_wrapper/orbslam3_node.hpp"
#include "orbslam3_wrapper/orbslam3_output.hpp"

using std::placeholders::_1;

/* ===================== Constructor ===================== */
ORBSlam3Node::ORBSlam3Node()
: Node("orbslam3_stereo_inertial"),
  last_image_time_(-1.0),
  is_initialized_(false)
{
    std::string vocab_path = declare_parameter("vocab_path", "");
    std::string config_path = declare_parameter("config_path", "");

    if (vocab_path.empty() || config_path.empty())
    {
        RCLCPP_FATAL(get_logger(), "vocab_path or config_path not set");
        rclcpp::shutdown();
        return;
    }

    RCLCPP_INFO(get_logger(), "Vocabulary path: %s", vocab_path.c_str());
    RCLCPP_INFO(get_logger(), "Config path: %s", config_path.c_str());

    /* ---------- ORB-SLAM3 System Initialization ---------- */
    try
    {
        slam_ = new ORB_SLAM3::System(
            vocab_path,
            config_path,
            ORB_SLAM3::System::IMU_STEREO,
            true   // Enable viewer
        );
        RCLCPP_INFO(get_logger(), "ORB-SLAM3 System initialized successfully");
    }
    catch (const std::exception& e)
    {
        RCLCPP_FATAL(get_logger(), "Failed to initialize ORB-SLAM3: %s", e.what());
        rclcpp::shutdown();
        return;
    }

    /* ---------- Output wrapper ---------- */
    output_ = std::make_shared<ORBSlam3Output>(this);

    /* ---------- QoS Profile ---------- */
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
    RCLCPP_WARN(get_logger(), "CRITICAL: Check if IMU frame transformation is correct!");
    RCLCPP_INFO(get_logger(), "Waiting for sensor data...");
}

/* ===================== Destructor ===================== */
ORBSlam3Node::~ORBSlam3Node()
{
    RCLCPP_INFO(get_logger(), "Shutting down ORB-SLAM3 node...");

    if (sync_thread_ && sync_thread_->joinable())
    {
        sync_thread_->join();
        delete sync_thread_;
        sync_thread_ = nullptr;
    }

    if (slam_)
    {
        RCLCPP_INFO(get_logger(), "Shutting down ORB-SLAM3 System...");
        
        try
        {
            slam_->Shutdown();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));

            std::string home_dir = std::getenv("HOME");
            std::string traj_path = home_dir + "/Drone/CameraTrajectory.txt";
            std::string kf_path = home_dir + "/Drone/KeyFrameTrajectory.txt";

            slam_->SaveTrajectoryTUM(traj_path);
            slam_->SaveKeyFrameTrajectoryTUM(kf_path);
            RCLCPP_INFO(get_logger(), "Trajectories saved to %s", (home_dir + "/Drone/").c_str());
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(get_logger(), "Error during shutdown: %s", e.what());
        }

        delete slam_;
        slam_ = nullptr;
    }

    RCLCPP_INFO(get_logger(), "ORB-SLAM3 node shutdown complete");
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
    left_buf_.push(msg);
    
    while (left_buf_.size() > 2)
    {
        left_buf_.pop();
    }
}

void ORBSlam3Node::GrabImageRight(const sensor_msgs::msg::Image::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mtx_right_);
    right_buf_.push(msg);
    
    while (right_buf_.size() > 2)
    {
        right_buf_.pop();
    }
}

/* ===================== IMU Coordinate Transformation ===================== */
cv::Point3f ORBSlam3Node::transformAcceleration(const sensor_msgs::msg::Imu::SharedPtr &imu)
{
    // Your IMU reports Z=+9.8 (ENU/FLU frame) - matches ORB-SLAM3 expectation
    // NO TRANSFORMATION NEEDED
    return cv::Point3f(
        imu->linear_acceleration.x,
        imu->linear_acceleration.y,
        imu->linear_acceleration.z
    );
}

cv::Point3f ORBSlam3Node::transformGyroscope(const sensor_msgs::msg::Imu::SharedPtr &imu)
{
    // No transformation needed - frame already correct
    return cv::Point3f(
        imu->angular_velocity.x,
        imu->angular_velocity.y,
        imu->angular_velocity.z
    );
}

/* ===================== Sync Thread ===================== */

void ORBSlam3Node::SyncWithImu()
{
    const double max_stereo_dt = 0.090;  // 90 ms tolerance
    
    RCLCPP_INFO(get_logger(), "Synchronization thread started");
    RCLCPP_INFO(get_logger(), "Stereo sync tolerance: %.1f ms", max_stereo_dt * 1000.0);
    
    int frame_count = 0;
    bool first_imu_logged = false;
    
    while (rclcpp::ok())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
        
        cv::Mat imL, imR;
        double tImL = 0, tImR = 0;
        
        /* ---------- Check and sync stereo images ---------- */
        {
            std::lock_guard<std::mutex> lock_l(mtx_left_);
            std::lock_guard<std::mutex> lock_r(mtx_right_);
            
            if (left_buf_.empty() || right_buf_.empty())
                continue;
                
            tImL = stampToSec(left_buf_.front()->header.stamp);
            tImR = stampToSec(right_buf_.front()->header.stamp);
            
            double stereo_dt = std::fabs(tImL - tImR);
            
            if (tImL < tImR - max_stereo_dt)
            {
                left_buf_.pop();
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, 
                    "Left image dropped: dt=%.3fms", stereo_dt * 1000.0);
                continue;
            }
            else if (tImR < tImL - max_stereo_dt)
            {
                right_buf_.pop();
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Right image dropped: dt=%.3fms", stereo_dt * 1000.0);
                continue;
            }
            
            try
            {
                imL = cv_bridge::toCvShare(left_buf_.front())->image.clone();
                imR = cv_bridge::toCvShare(right_buf_.front())->image.clone();
            }
            catch (const std::exception& e)
            {
                RCLCPP_ERROR(get_logger(), "cv_bridge exception: %s", e.what());
                left_buf_.pop();
                right_buf_.pop();
                continue;
            }
            
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                "Stereo pair synced: dt=%.3fms", stereo_dt * 1000.0);
            
            left_buf_.pop();
            right_buf_.pop();
        }
        
        if (imL.empty() || imR.empty())
        {
            RCLCPP_WARN(get_logger(), "Empty image received");
            continue;
        }
        
        double tIm = (tImL + tImR) / 2.0;
        
        /* ---------- Collect IMU measurements ---------- */
        std::vector<ORB_SLAM3::IMU::Point> vImuMeas;
        {
            std::lock_guard<std::mutex> lock(mtx_imu_);
            
            if (imu_buf_.empty())
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                    "Waiting for IMU data...");
                continue;
            }
            
            double last_imu_time = stampToSec(imu_buf_.back()->header.stamp);
            
            if (tIm > last_imu_time + 0.001)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "Waiting for IMU: gap=%.1fms", 
                    (tIm - last_imu_time) * 1000.0);
                continue;
            }
            
            if (last_image_time_ < 0)
            {
                RCLCPP_INFO(get_logger(), "Processing first frame...");
                
                while (!imu_buf_.empty())
                {
                    double t = stampToSec(imu_buf_.front()->header.stamp);
                    if (t > tIm) break;
                    
                    auto imu = imu_buf_.front();
                    
                    // USE TRANSFORMATION FUNCTIONS
                    cv::Point3f acc = transformAcceleration(imu);
                    cv::Point3f gyro = transformGyroscope(imu);
                    
                    // Log first IMU sample for debugging
                    if (!first_imu_logged)
                    {
                        RCLCPP_INFO(get_logger(), 
                            "📡 First IMU sample (AFTER transformation):");
                        RCLCPP_INFO(get_logger(), 
                            "   Acc:  [%7.3f, %7.3f, %7.3f] m/s²", 
                            acc.x, acc.y, acc.z);
                        RCLCPP_INFO(get_logger(), 
                            "   Gyro: [%7.3f, %7.3f, %7.3f] rad/s", 
                            gyro.x, gyro.y, gyro.z);
                        
                        float acc_mag = std::sqrt(acc.x*acc.x + acc.y*acc.y + acc.z*acc.z);
                        RCLCPP_INFO(get_logger(), 
                            "   Acc magnitude: %.3f m/s² (should be ~9.81)", acc_mag);
                        
                        if (std::fabs(acc_mag - 9.81) > 2.0)
                        {
                            RCLCPP_ERROR(get_logger(), 
                                "WARNING: Acceleration magnitude is %.3f (expected ~9.81)", 
                                acc_mag);
                            RCLCPP_ERROR(get_logger(), 
                                "   Check IMU coordinate frame transformation!");
                        }
                        
                        first_imu_logged = true;
                    }
                    
                    vImuMeas.emplace_back(acc, gyro, t);
                    imu_buf_.pop();
                }
                
                RCLCPP_INFO(get_logger(), 
                    "First frame: collected %zu IMU measurements", vImuMeas.size());
            }
            else
            {
                while (!imu_buf_.empty())
                {
                    double t = stampToSec(imu_buf_.front()->header.stamp);
                    
                    if (t <= last_image_time_)
                    {
                        imu_buf_.pop();
                        continue;
                    }
                    
                    if (t > tIm) break;
                    
                    auto imu = imu_buf_.front();
                    
                    //USE TRANSFORMATION FUNCTIONS
                    cv::Point3f acc = transformAcceleration(imu);
                    cv::Point3f gyro = transformGyroscope(imu);
                    
                    vImuMeas.emplace_back(acc, gyro, t);
                    imu_buf_.pop();
                }
            }
        }
        
        if (vImuMeas.empty() && last_image_time_ >= 0)
        {
            RCLCPP_WARN(get_logger(), 
                "No IMU measurements between frames! dt=%.3fms", 
                (tIm - last_image_time_) * 1000.0);
        }
        
        double dt_ms = last_image_time_ >= 0 ? (tIm - last_image_time_) * 1000.0 : 0.0;
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "Processing: %zu IMU meas, dt=%.1fms, fps=%.1f", 
            vImuMeas.size(), dt_ms, dt_ms > 0 ? 1000.0 / dt_ms : 0.0);
        
        /* ---------- ORB-SLAM3 Tracking ---------- */
        Sophus::SE3f Tcw;
        
        try
        {
            Tcw = slam_->TrackStereo(imL, imR, tIm, vImuMeas);
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(get_logger(), "ORB-SLAM3 tracking exception: %s", e.what());
            last_image_time_ = tIm;
            continue;
        }
        
        /* ---------- Check tracking state ---------- */
        int trackingState = slam_->GetTrackingState();
        
        frame_count++;
        
        switch (trackingState)
        {
            case ORB_SLAM3::Tracking::SYSTEM_NOT_READY:
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "System not ready");
                break;
                
            case ORB_SLAM3::Tracking::NO_IMAGES_YET:
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "No images yet");
                break;
                
            case ORB_SLAM3::Tracking::NOT_INITIALIZED:
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                    "Initializing... (frame %d) - MOVE camera with ROTATION", 
                    frame_count);
                is_initialized_ = false;
                break;
                
            case ORB_SLAM3::Tracking::OK:
            {
                if (!is_initialized_)
                {
                    RCLCPP_INFO(get_logger(), "Tracking initialized successfully!");
                    is_initialized_ = true;
                }
                
                Eigen::Matrix4f Twc = Tcw.inverse().matrix();
                Eigen::Vector3f pos = Twc.block<3,1>(0,3);
                
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                    "Tracking OK | Position: [%.3f, %.3f, %.3f] m", 
                    pos(0), pos(1), pos(2));
                
                output_->publish(Twc, tIm);
                break;
            }
            
            case ORB_SLAM3::Tracking::RECENTLY_LOST:
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                    "Tracking recently lost - attempting recovery");
                break;
                
            case ORB_SLAM3::Tracking::LOST:
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                    "Tracking LOST!");
                is_initialized_ = false;
                break;
                
            default:
                RCLCPP_WARN(get_logger(), "Unknown tracking state: %d", trackingState);
                break;
        }
        
        last_image_time_ = tIm;
    }
    
    RCLCPP_INFO(get_logger(), "Synchronization thread terminated");
}

/* ===================== Helpers ===================== */

double ORBSlam3Node::stampToSec(const builtin_interfaces::msg::Time &t)
{
    return t.sec + 1e-9 * t.nanosec;
}

cv::Mat ORBSlam3Node::getGrayImage(const sensor_msgs::msg::Image::SharedPtr &msg)
{
    cv_bridge::CvImageConstPtr cv_ptr;
    try
    {
        cv_ptr = cv_bridge::toCvShare(msg);
    }
    catch (cv_bridge::Exception& e)
    {
        RCLCPP_ERROR(get_logger(), "cv_bridge exception: %s", e.what());
        return cv::Mat();
    }

    if (cv_ptr->image.channels() == 3)
    {
        cv::Mat gray;
        cv::cvtColor(cv_ptr->image, gray, cv::COLOR_BGR2GRAY);
        return gray;
    }
    else if (cv_ptr->image.channels() == 1)
    {
        return cv_ptr->image.clone();
    }
    else
    {
        RCLCPP_ERROR(get_logger(), "Unsupported image format");
        return cv::Mat();
    }
}

/* ===================== main ===================== */

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ORBSlam3Node>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
