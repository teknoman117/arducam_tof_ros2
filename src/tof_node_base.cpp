// SPDX-License-Identifier: Apache-2.0
#include "tof_node_base.hpp"

#include <pthread.h>

#include <algorithm>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <utility>

#include "video_device.hpp"

namespace arducam_tof_ros2
{
namespace
{

using std::chrono::steady_clock;

constexpr std::chrono::seconds kRepeatedLogPeriod{30};
constexpr uint32_t kPointStep = 3 * sizeof(float);

// The layout of sensor_msgs_py's create_cloud_xyz32, which Arducam's node uses.
sensor_msgs::msg::PointCloud2 make_cloud_template(std::string frame_id)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = std::move(frame_id);
  cloud.height = 1;
  cloud.point_step = kPointStep;
  cloud.is_bigendian = false;
  cloud.is_dense = false;
  uint32_t offset = 0;
  for (const char * name : {"x", "y", "z"}) {
    sensor_msgs::msg::PointField field;
    field.name = name;
    field.offset = offset;
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
    cloud.fields.push_back(field);
    offset += sizeof(float);
  }
  return cloud;
}

rcl_interfaces::msg::ParameterDescriptor describe(const std::string & description)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  descriptor.read_only = true;  // read once, by the constructor
  return descriptor;
}

// Counts intra-process subscriptions too: they are also matched subscriptions of the middleware.
template <typename PublisherT>
bool has_subscribers(const PublisherT & publisher)
{
  return publisher.get_subscription_count() > 0;
}

}  // namespace

bool RepeatFilter::pass(const std::string & message)
{
  const auto now = steady_clock::now();
  if (last_time_ && message == last_ && now - *last_time_ < period_) {
    return false;
  }
  last_ = message;
  last_time_ = now;
  return true;
}

TofNodeBase::TofNodeBase(
  const rclcpp::NodeOptions & options, DepthCameraFactory camera_factory, const Timing & timing)
: rclcpp::Node("tof", options),
  camera_factory_(std::move(camera_factory)),
  timing_(timing),
  retry_(timing.first_retry),
  failures_(kRepeatedLogPeriod),
  discoveries_(kRepeatedLogPeriod)
{
  const auto frame_id = declare_parameter<std::string>(
    "frame_id", "tof_optical_frame", describe("Frame of the point cloud (optical axes)"));
  cloud_template_ = make_cloud_template(frame_id);

  // A launch argument "4" reaches the node as an integer and "auto" as a string, so both types
  // are accepted.
  auto video_index = describe("\"auto\", or the N of the camera's /dev/videoN (number or string)");
  video_index.dynamic_typing = true;
  const auto index = declare_parameter("video_index", rclcpp::ParameterValue("auto"), video_index);
  video_index_ = parse_video_index(
    index.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
      ? std::to_string(index.get<int64_t>())
      : index.get<std::string>());

  config_file_ = declare_parameter<std::string>(
    "cfg", "", describe("The SDK's camera configuration file (USB camera); empty: CSI camera"));
  confidence_threshold_ = static_cast<float>(declare_parameter<int64_t>(
    "confidence_threshold", 30, describe("Pixels with a lower confidence are invalid")));

  cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("point_cloud", 10);
  depth_publisher_ = create_publisher<std_msgs::msg::Float32MultiArray>("depth_frame", 10);

  worker_ = std::thread(&TofNodeBase::run, this);
}

TofNodeBase::~TofNodeBase()
{
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  stop_requested_.notify_all();
  worker_.join();
}

void TofNodeBase::run() noexcept
{
  // Tells the thread apart from the container's others in top -H.
  pthread_setname_np(pthread_self(), "tof_camera");
  while (!stopping_) {
    // Nothing may leave this thread: an exception here would end the whole process.
    try {
      std::string failure;
      try {
        stream(*camera_factory_(camera_config()));
      } catch (const std::exception & e) {
        failure = e.what();
      } catch (...) {
        failure = "unknown error";
      }
      if (!failure.empty() && failures_.pass(failure)) {
        RCLCPP_WARN(get_logger(), "ToF camera: %s; retrying", failure.c_str());
      }
    } catch (...) {
      // Logging failed; there is nobody left to tell.
    }
    pause(retry_);
    retry_ = std::min(2 * retry_, timing_.longest_retry);
  }
}

void TofNodeBase::stream(DepthCamera & camera)
{
  bool streaming = false;
  auto last_frame = steady_clock::now();
  while (!stopping_) {
    const bool received = camera.wait_for_frame(
      timing_.frame_timeout, [this](const DepthFrame & frame) { publish(frame); });
    const auto now = steady_clock::now();
    if (received) {
      last_frame = now;
      if (!streaming) {
        // Only now: a camera whose sensor is silent also starts without an error.
        streaming = true;
        retry_ = timing_.first_retry;
        failures_ = RepeatFilter(kRepeatedLogPeriod);
        RCLCPP_INFO(
          get_logger(), "ToF camera is streaming, point cloud frame: %s",
          cloud_template_.header.frame_id.c_str());
      }
    } else if (now - last_frame > timing_.stall) {
      throw std::runtime_error("no frames from the camera");
    }
  }
}

void TofNodeBase::publish(const DepthFrame & frame)
{
  const rclcpp::Time stamp = now();  // before the work below, so that it is the frame's arrival

  if (has_subscribers(*cloud_publisher_)) {
    projector_.configure(frame.image.width, frame.image.height, frame.intrinsics);
    points_.resize(3 * frame.image.size());
    const auto count = projector_.project(frame.image, confidence_threshold_, points_.data());

    auto cloud = std::make_unique<sensor_msgs::msg::PointCloud2>(cloud_template_);
    cloud->header.stamp = stamp;
    cloud->width = static_cast<uint32_t>(count);
    cloud->row_step = cloud->width * kPointStep;
    // Copied from the reused buffer: the message gives its memory away, and this way it is one
    // allocation of the right size, without clearing it first.
    const auto * bytes = reinterpret_cast<const uint8_t *>(points_.data());
    cloud->data.assign(bytes, bytes + cloud->row_step);
    cloud_publisher_->publish(std::move(cloud));
  }

  if (has_subscribers(*depth_publisher_)) {
    auto depth = std::make_unique<std_msgs::msg::Float32MultiArray>();
    depth->data.resize(frame.image.size());
    depth_to_metres(frame.image, confidence_threshold_, depth->data.data());
    depth_publisher_->publish(std::move(depth));
  }
}

CameraConfig TofNodeBase::camera_config()
{
  CameraConfig config;
  config.file = config_file_;
  if (video_index_) {
    config.index = *video_index_;
  } else if (config_file_.empty()) {
    // Searched again for each attempt: the driver can load after the node starts.
    const auto found = find_video_index();
    if (!found) {
      // Not /dev/video0 instead, as Arducam's node: that can be another camera, in use.
      throw std::runtime_error(
        std::string("no media device with ") + kSensorName + " found (is the ToF driver loaded?)");
    }
    config.index = *found;
    const std::string device = "/dev/video" + std::to_string(config.index);
    if (discoveries_.pass(device)) {
      RCLCPP_INFO(get_logger(), "ToF camera found at %s", device.c_str());
    }
  }
  return config;
}

void TofNodeBase::pause(std::chrono::milliseconds duration)
{
  std::unique_lock<std::mutex> lock(mutex_);
  stop_requested_.wait_for(lock, duration, [this] { return stopping_.load(); });
}

}  // namespace arducam_tof_ros2
