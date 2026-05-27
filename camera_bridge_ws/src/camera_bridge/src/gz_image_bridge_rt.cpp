#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>

#include <atomic>
#include <thread>
#include <cstring>

class GzToRosImageBridgeRT : public rclcpp::Node
{
public:
  GzToRosImageBridgeRT()
  : Node("gz_to_ros_image_bridge_rt_left"),
    running_(true),
    write_idx_(0),
    read_idx_(1)
  {
    // ROS publisher (sensor QoS)
    image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
      "/camera/left/Image_raw", rclcpp::SensorDataQoS());

    // Pre-allocate double buffers (adjust resolution if needed)
    for (auto &img : buffers_)
    {
      img.header.frame_id = "camera_left_frame";
      img.data.reserve(1920 * 1080 * 4);
    }

    // Gazebo transport subscription
    gz_node_.Subscribe(
      "/world/baylands/model/x500_depth_0/link/camera_link/"
      "sensor/IMX214/image",
      &GzToRosImageBridgeRT::gzCallback,
      this);

    // Dedicated publishing thread
    publish_thread_ = std::thread(
      &GzToRosImageBridgeRT::publishLoop, this);

    RCLCPP_INFO(get_logger(),
      "RT Gazebo → ROS image bridge running");
  }

  ~GzToRosImageBridgeRT()
  {
    running_.store(false, std::memory_order_release);
    if (publish_thread_.joinable())
      publish_thread_.join();
  }

private:
  // Gazebo callback (producer)
  void gzCallback(const gz::msgs::Image &gz_msg)
  {
    auto &img = buffers_[write_idx_.load(std::memory_order_relaxed)];

    // Timestamp from Gazebo (no drift)
    img.header.stamp = rclcpp::Time(
      gz_msg.header().stamp().sec(),
      gz_msg.header().stamp().nsec());

    img.height = gz_msg.height();
    img.width  = gz_msg.width();
    img.step   = gz_msg.step();
    img.is_bigendian = false;

    switch (gz_msg.pixel_format_type())
    {
      case gz::msgs::PixelFormatType::RGB_INT8:
        img.encoding = "rgb8";
        break;

      case gz::msgs::PixelFormatType::BGR_INT8:
        img.encoding = "bgr8";
        break;

      case gz::msgs::PixelFormatType::R_FLOAT32:
        img.encoding = "32FC1";
        break;

      default:
        return; // unsupported format
    }

    img.data.resize(gz_msg.data().size());
    std::memcpy(
      img.data.data(),
      gz_msg.data().data(),
      gz_msg.data().size());

    // Atomic buffer swap
    int old_write = write_idx_.exchange(
      read_idx_.load(std::memory_order_relaxed),
      std::memory_order_acq_rel);

    read_idx_.store(old_write, std::memory_order_release);
    frame_ready_.store(true, std::memory_order_release);
  }

  // ROS publishing thread (consumer)
  void publishLoop()
  {
    while (rclcpp::ok() &&
           running_.load(std::memory_order_acquire))
    {
      if (!frame_ready_.exchange(
            false, std::memory_order_acq_rel))
      {
        std::this_thread::yield();
        continue;
      }

      image_pub_->publish(
        buffers_[read_idx_.load(
          std::memory_order_acquire)]);
    }
  }

  // ROS
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;

  // Gazebo
  gz::transport::Node gz_node_;

  // Lock-free double buffer
  sensor_msgs::msg::Image buffers_[2];
  std::atomic<int> write_idx_;
  std::atomic<int> read_idx_;
  std::atomic<bool> frame_ready_{false};

  // Threading
  std::atomic<bool> running_;
  std::thread publish_thread_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<GzToRosImageBridgeRT>();

  rclcpp::executors::MultiThreadedExecutor exec(
    rclcpp::ExecutorOptions(), 2);

  exec.add_node(node);
  exec.spin();

  rclcpp::shutdown();
  return 0;
}
