// SPDX-License-Identifier: Apache-2.0
#ifndef TOF_NODE_BASE_HPP_
#define TOF_NODE_BASE_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "depth_camera.hpp"
#include "projection.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

namespace arducam_tof_ros2
{

// Lets a message through when it changes, or when the last one is older than the period.
class RepeatFilter
{
public:
  explicit RepeatFilter(std::chrono::steady_clock::duration period) : period_(period) {}

  bool pass(const std::string & message);

private:
  std::chrono::steady_clock::duration period_;
  std::string last_;
  std::optional<std::chrono::steady_clock::time_point> last_time_;
};

// The ToF node without the SDK: parameters, publishers, and the worker thread that opens the
// camera, waits for frames and publishes them. No camera call runs on the executor, which has
// nothing to do for this node but its parameter services.
class TofNodeBase : public rclcpp::Node
{
public:
  struct Timing
  {
    std::chrono::milliseconds first_retry{1000};     // doubles after each failure ...
    std::chrono::milliseconds longest_retry{10000};  // ... up to this
    std::chrono::milliseconds frame_timeout{200};    // also the longest wait of the destructor
    std::chrono::milliseconds stall{5000};           // no frames for this long: reopen the camera
  };

  // Returns at once; the camera is opened in the worker. Throws for invalid parameters.
  TofNodeBase(
    const rclcpp::NodeOptions & options, DepthCameraFactory camera_factory, const Timing & timing);
  // Stops the worker, which closes the camera.
  ~TofNodeBase() override;

private:
  void run() noexcept;
  // Publishes until the node stops; throws if the camera gives no more frames.
  void stream(DepthCamera & camera);
  void publish(const DepthFrame & frame);
  // Throws if the camera is to be found, and is not there.
  CameraConfig camera_config();
  // Sleeps, unless the node stops.
  void pause(std::chrono::milliseconds duration);

  const DepthCameraFactory camera_factory_;
  const Timing timing_;
  std::optional<int> video_index_;  // nullopt: find it
  std::string config_file_;
  float confidence_threshold_ = 0.0F;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr depth_publisher_;

  // Used by the worker only.
  Projector projector_;
  std::vector<float> points_;                     // the largest cloud, reused for every frame
  sensor_msgs::msg::PointCloud2 cloud_template_;  // everything but the stamp, size and data
  std::chrono::milliseconds retry_;
  RepeatFilter failures_;
  RepeatFilter discoveries_;

  std::atomic<bool> stopping_{false};
  std::mutex mutex_;
  std::condition_variable stop_requested_;
  std::thread worker_;  // last: it uses the members above
};

}  // namespace arducam_tof_ros2

#endif  // TOF_NODE_BASE_HPP_
