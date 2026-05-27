#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>

#include <atomic>
#include <thread>
#include <mutex>
#include <cstring>

class GzToRosImageBridgeRT : public rclcpp::Node
{
public:
  GzToRosImageBridgeRT()
  : Node("gz_to_ros_image_bridge_rt"),
    running_(true),
    new_frame_(false)
  {
    // ROS publisher (sensor QoS)
    image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "/camera/right/Image_raw", rclcpp::SensorDataQoS());

    // Gazebo subscriber
    gz_node_.Subscribe(
      "/camera/right/image_raw",
      &GzToRosImageBridgeRT::gzCallback,
      this);

    // Dedicated publishing thread
    publish_thread_ = std::thread(
      &GzToRosImageBridgeRT::publishLoop, this);

    RCLCPP_INFO(get_logger(),
      "RT Gazebo → ROS image bridge started");
  }

  ~GzToRosImageBridgeRT()
  {
    running_.store(false);
    if (publish_thread_.joinable())
      publish_thread_.join();
  }

private:
  // Gazebo callback (fast, non-blocking)
  void gzCallback(const gz::msgs::Image &gz_msg)
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);

    latest_msg_.header.stamp = this->get_clock()->now();
    latest_msg_.header.frame_id = "camera_right_frame";

    latest_msg_.height = gz_msg.height();
    latest_msg_.width  = gz_msg.width();
    latest_msg_.step   = gz_msg.step();
    latest_msg_.is_bigendian = false;

    switch (gz_msg.pixel_format_type())
    {
      case gz::msgs::PixelFormatType::RGB_INT8:
        latest_msg_.encoding = "rgb8";
        break;

      case gz::msgs::PixelFormatType::BGR_INT8:
        latest_msg_.encoding = "bgr8";
        break;

      case gz::msgs::PixelFormatType::R_FLOAT32:
        latest_msg_.encoding = "32FC1"; // depth
        break;

      default:
        return; // drop unsupported formats
    }

    latest_msg_.data.resize(gz_msg.data().size());
    std::memcpy(latest_msg_.data.data(),
                gz_msg.data().data(),
                gz_msg.data().size());

    new_frame_.store(true, std::memory_order_release);
  }

  // ROS publishing loop (bounded latency)
  void publishLoop()
  {
    rclcpp::Rate rate(25); // max publish rate

    while (rclcpp::ok() && running_.load())
    {
      if (new_frame_.load(std::memory_order_acquire))
      {
        sensor_msgs::msg::Image msg_copy;

        {
          std::lock_guard<std::mutex> lock(buffer_mutex_);
          msg_copy = latest_msg_;
          new_frame_.store(false, std::memory_order_release);
        }

        image_pub_->publish(msg_copy);
      }

      rate.sleep();
    }
  }

  // Members
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  gz::transport::Node gz_node_;

  sensor_msgs::msg::Image latest_msg_;
  std::mutex buffer_mutex_;
  std::atomic<bool> new_frame_;
  std::atomic<bool> running_;
  std::thread publish_thread_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GzToRosImageBridgeRT>());
  rclcpp::shutdown();
  return 0;
}
