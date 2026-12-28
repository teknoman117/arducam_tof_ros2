// SPDX-License-Identifier: Apache-2.0
//
// The camera setup and the intrinsics scaling are adapted from Arducam's ROS 2 publisher in Python,
// arducam_rclpy_tof_pointcloud (https://github.com/ArduCAM/Arducam_tof_camera, Apache-2.0),
// rewritten in C++.
#include "arducam_camera.hpp"

#include <unistd.h>

#include <algorithm>
#include <future>
#include <stdexcept>
#include <string>
#include <vector>

#include "video_device.hpp"

namespace arducam_tof_ros2
{
namespace
{

// The control takes 2000 or 4000 (mm). Arducam's Python node passes 4, metres in SDKs before
// 0.1.4, which the SDK now refuses, so that node runs with the SDK's default, also 4000.
constexpr int kRangeMillimetres = 4000;

// The focal length controls are in 1/100 pixel.
constexpr double kFocalLengthScale = 100.0;

// How long the SDK may take to stop before its capture is ended from outside. Normally it needs no
// more than one frame. Short, because unloading a component holds up the container's executor.
constexpr std::chrono::milliseconds kStopTimeout{250};

void check(Arducam::TofErrorCode error, const std::string & action)
{
  if (error != Arducam::ArducamSuccess) {
    throw std::runtime_error(
            "cannot " + action + ": " + Arducam::to_str(error) + " (" +
            std::to_string(static_cast<int>(error)) + ")");
  }
}

}  // namespace

ArducamCamera::ArducamCamera(const CameraConfig & config)
{
  try {
    open(config);
    start();
  } catch (...) {
    close();
    throw;
  }
}

ArducamCamera::~ArducamCamera()
{
  close();
}

void ArducamCamera::open(const CameraConfig & config)
{
  if (!config.file.empty()) {
    // The SDK takes a configuration file for USB cameras only.
    camera_ = std::make_unique<Arducam::ArducamTOFCamera>();
    check(
      camera_->openWithFile(config.file.c_str(), config.index),
      "open the USB camera " + std::to_string(config.index) + " with " + config.file);
    open_ = true;
    return;
  }

  const std::string path = "/dev/video" + std::to_string(config.index);
  // The SDK calls exit() if the device does not answer VIDIOC_QUERYCAP, which would end every
  // node in the process, so the same request is tried here first.
  device_ = require_v4l2_device(path);
  // The SDK leaves the video device open when its open() fails. Not closed here, each retry
  // would cost the process a file descriptor.
  const auto before = open_descriptors_of(*device_);
  camera_ = std::make_unique<Arducam::ArducamTOFCamera>();
  const auto error = camera_->open(Arducam::Connection::CSI, config.index);
  if (error != Arducam::ArducamSuccess) {
    camera_.reset();
    for (const int fd : open_descriptors_of(*device_)) {
      if (std::find(before.begin(), before.end(), fd) == before.end()) {
        ::close(fd);
      }
    }
  }
  check(error, "open " + path);
  open_ = true;
}

void ArducamCamera::start()
{
  check(camera_->start(Arducam::FrameType::DEPTH_FRAME), "start the camera");
  started_ = true;
  if (camera_->getCameraInfo().device_type == Arducam::DeviceType::DEVICE_HQVGA) {
    // Not checked: start() has applied the SDK's default, the same value, and Arducam's node goes
    // on without it too.
    camera_->setControl(Arducam::Control::RANGE, kRangeMillimetres);
  }
}

void ArducamCamera::stop()
{
  // stop() waits for the SDK's capture thread, and that thread waits for the next frame without a
  // timeout. If the sensor has gone silent (a loose cable), neither would ever return, and the
  // node could not be unloaded. Ending the stream makes the capture thread's wait fail.
  auto stopped = std::async(std::launch::async, [this] {camera_->stop();});
  while (stopped.wait_for(kStopTimeout) == std::future_status::timeout) {
    if (device_) {
      for (const int fd : open_descriptors_of(*device_)) {
        stop_v4l2_streaming(fd);
      }
    }
  }
  stopped.get();
}

void ArducamCamera::close() noexcept
{
  // The SDK allows close() only after an open() that succeeded, and its destructor only after
  // stop(): it ends the process otherwise.
  try {
    if (started_) {
      started_ = false;
      stop();
    }
    if (open_) {
      open_ = false;
      camera_->close();
    }
  } catch (...) {
    // The camera is given up in any case; a retry opens it again.
  }
  camera_.reset();
}

double ArducamCamera::focal_length(Arducam::Control control)
{
  int value = 0;
  check(camera_->getControl(control, &value), "read the camera's focal length");
  return value / kFocalLengthScale;
}

bool ArducamCamera::wait_for_frame(
  std::chrono::milliseconds timeout, const FrameHandler & handler)
{
  Arducam::ArducamFrameBuffer * const buffer =
    camera_->requestFrame(static_cast<int16_t>(timeout.count()));
  if (buffer == nullptr) {
    return false;
  }
  // Gives the frame back to the SDK, also if the handler throws.
  const auto release = [this](Arducam::ArducamFrameBuffer * b) {camera_->releaseFrame(b);};
  const std::unique_ptr<Arducam::ArducamFrameBuffer, decltype(release)> guard(buffer, release);

  Arducam::FrameFormat depth = {};
  Arducam::FrameFormat confidence = {};
  DepthFrame frame;
  frame.image.depth_mm =
    static_cast<const float *>(buffer->getData(Arducam::FrameType::DEPTH_FRAME));
  frame.image.confidence =
    static_cast<const float *>(buffer->getData(Arducam::FrameType::CONFIDENCE_FRAME));
  if (frame.image.depth_mm == nullptr || frame.image.confidence == nullptr ||
    buffer->getFormat(Arducam::FrameType::DEPTH_FRAME, depth) != Arducam::ArducamSuccess ||
    buffer->getFormat(Arducam::FrameType::CONFIDENCE_FRAME, confidence) !=
    Arducam::ArducamSuccess ||
    depth.width != confidence.width || depth.height != confidence.height)
  {
    return false;
  }
  // The frame's own size. Arducam's Python node derives it from the camera info: for the VGA
  // camera, whose info has the raw height, height / 10 - 1, which is the frame's height.
  frame.image.width = depth.width;
  frame.image.height = depth.height;
  frame.intrinsics.fx = focal_length(Arducam::Control::INTRINSIC_FX);
  frame.intrinsics.fy = focal_length(Arducam::Control::INTRINSIC_FY);
  handler(frame);
  return true;
}

}  // namespace arducam_tof_ros2
