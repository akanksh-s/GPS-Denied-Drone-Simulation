#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>

#include <thread>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <cstring>

class GzToRosImageBridgeRT : public rclcpp::Node
{
public:
  GzToRosImageBridgeRT()
  : Node(
      "gz_to_ros_image_bridge_rt",
      rclcpp::NodeOptions().use_intra_process_comms(true)),
    running_(true)   // ✅ now VALID
  {
    image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "/cameraright", rclcpp::SensorDataQoS());

    // Pre-allocate message
    msg_.header.frame_id = "camera_right_frame";
    msg_.encoding = "rgb8";
    msg_.height = 1080;
    msg_.width  = 1920;
    msg_.step   = 1920 * 3;
    msg_.is_bigendian = false;
    msg_.data.resize(1920 * 1080 * 3);

    gz_node_.Subscribe(
      "/world/baylands/model/x500_depth_0/link/"
      "camera_right_link/sensor/IMX214_right/image",
      &GzToRosImageBridgeRT::gzCallback,
      this);

    pub_thread_ = std::thread(
      &GzToRosImageBridgeRT::publishLoop, this);

    RCLCPP_INFO(
      get_logger(),
      "Gazebo → ROS image bridge running");
  }

  ~GzToRosImageBridgeRT()
  {
    running_.store(false, std::memory_order_release);
    cv_.notify_all();

    if (pub_thread_.joinable())
      pub_thread_.join();
  }

private:
  // Gazebo callback (producer)
  void gzCallback(const gz::msgs::Image &gz)
  {
    std::unique_lock<std::mutex> lk(mtx_);

    cv_.wait(lk, [&] {
      return !frame_ready_ ||
             !running_.load(std::memory_order_acquire);
    });

    if (!running_.load(std::memory_order_acquire))
      return;

    msg_.header.stamp = rclcpp::Time(
      gz.header().stamp().sec(),
      gz.header().stamp().nsec());

    if (gz.data().size() == msg_.data.size())
    {
      std::memcpy(
        msg_.data.data(),
        gz.data().data(),
        msg_.data.size());
    }

    frame_ready_ = true;
    lk.unlock();
    cv_.notify_one();
  }

  // ROS publishing thread (consumer)
  void publishLoop()
  {
    while (rclcpp::ok() &&
           running_.load(std::memory_order_acquire))
    {
      std::unique_lock<std::mutex> lk(mtx_);

      cv_.wait(lk, [&] {
        return frame_ready_ ||
               !running_.load(std::memory_order_acquire);
      });

      if (!running_.load(std::memory_order_acquire))
        break;

      image_pub_->publish(msg_);
      frame_ready_ = false;

      lk.unlock();
      cv_.notify_one();
    }
  }

  // =======================
  // Member declarations
  // =======================

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  gz::transport::Node gz_node_;

  sensor_msgs::msg::Image msg_;

  std::thread pub_thread_;
  std::atomic<bool> running_;   // ✅ DECLARED HERE

  std::mutex mtx_;
  std::condition_variable cv_;
  bool frame_ready_{false};
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<GzToRosImageBridgeRT>();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}