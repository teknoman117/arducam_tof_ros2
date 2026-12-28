// SPDX-License-Identifier: Apache-2.0
//
// The camera setup and the intrinsics scaling are adapted from Arducam's ROS 2 publisher in Python,
// arducam_rclpy_tof_pointcloud (https://github.com/ArduCAM/Arducam_tof_camera, Apache-2.0),
// rewritten in C++.
#include "arducam_camera.hpp"

#include <sys/sysmacros.h>
#include <unistd.h>

#include <algorithm>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/logging.hpp"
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

// How often that is tried before the camera is given up, still running.
constexpr int kStopAttempts = 8;

// Documentation/admin-guide/devices.txt
constexpr unsigned kVideo4LinuxMajor = 81;  // /dev/video*, /dev/v4l-subdev*
constexpr unsigned kI2cMajor = 89;          // /dev/i2c-*

void check(Arducam::TofErrorCode error, const std::string & action)
{
  if (error != Arducam::ArducamSuccess) {
    throw std::runtime_error(
      "cannot " + action + ": " + Arducam::to_str(error) + " (" +
      std::to_string(static_cast<int>(error)) + ")");
  }
}

// The devices opened since 'before'.
std::vector<OpenDescriptor> opened_since(const std::vector<OpenDescriptor> & before)
{
  auto descriptors = open_device_descriptors();
  descriptors.erase(
    std::remove_if(
      descriptors.begin(), descriptors.end(),
      [&before](const OpenDescriptor & now) {
        return std::any_of(before.begin(), before.end(), [&now](const OpenDescriptor & then) {
          return then.fd == now.fd && then.device == now.device;
        });
      }),
    descriptors.end());
  return descriptors;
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

ArducamCamera::~ArducamCamera() { close(); }

void ArducamCamera::open(const CameraConfig & config)
{
  const auto before = open_device_descriptors();
  if (!config.file.empty()) {
    // The SDK takes a configuration file for USB cameras only.
    camera_ = std::make_unique<Arducam::ArducamTOFCamera>();
    check(
      camera_->openWithFile(config.file.c_str(), config.index),
      "open the USB camera " + std::to_string(config.index) + " with " + config.file);
    open_ = true;
    for (const auto & opened : opened_since(before)) {
      if (::major(opened.device) == kVideo4LinuxMajor) {
        devices_.push_back(opened.device);
      }
    }
    return;
  }

  const std::string path = "/dev/video" + std::to_string(config.index);
  // The SDK calls exit() if the device does not answer VIDIOC_QUERYCAP, which would end every
  // node in the process, so the same request is tried here first.
  const dev_t video = require_v4l2_device(path);
  camera_ = std::make_unique<Arducam::ArducamTOFCamera>();
  const auto error = camera_->open(Arducam::Connection::CSI, config.index);
  if (error != Arducam::ArducamSuccess) {
    camera_.reset();
    // The SDK leaves devices open when its open() fails: the video device, its subdevices or the
    // sensor's I2C bus. Not closed here, the retries would use up the process's descriptors. Only
    // this camera's: another node in the process may be opening its own at the same time.
    const auto ours = camera_devices_of(video);
    for (const auto & opened : opened_since(before)) {
      if (
        ::major(opened.device) == kI2cMajor ||
        std::find(ours.begin(), ours.end(), opened.device) != ours.end()) {
        ::close(opened.fd);
      }
    }
  }
  check(error, "open " + path);
  open_ = true;
  devices_ = {video};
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

void ArducamCamera::end_capture() const
{
  for (const dev_t device : devices_) {
    for (const int fd : open_descriptors_of(device)) {
      stop_v4l2_streaming(fd);
    }
  }
}

void ArducamCamera::close() noexcept
{
  if (!camera_) {
    return;
  }
  // The SDK allows close() only after an open() that succeeded, and its destructor only after
  // stop(): it ends the process otherwise. So if anything here fails, the camera is leaked.
  Arducam::ArducamTOFCamera * const camera = camera_.release();
  const auto shut_down = [camera, stop = std::exchange(started_, false),
                          close = std::exchange(open_, false)]() noexcept {
    try {
      if (stop) {
        camera->stop();
      }
      if (close) {
        camera->close();
      }
      delete camera;
    } catch (...) {
    }
  };

  // stop() waits for the SDK's capture thread, and that thread waits for the next frame without a
  // timeout. If the sensor has gone silent (a loose cable), neither would ever return, and the
  // node could not be unloaded. Ending the capture makes that wait fail.
  std::thread worker;
  try {
    std::promise<void> promise;
    const auto stopped = promise.get_future();
    worker = std::thread([shut_down, promise = std::move(promise)]() mutable {
      shut_down();
      promise.set_value();
    });
    for (int i = 0; i < kStopAttempts; ++i) {
      if (stopped.wait_for(kStopTimeout) == std::future_status::ready) {
        worker.join();
        return;
      }
      end_capture();
    }
    RCLCPP_ERROR(
      rclcpp::get_logger("arducam_tof_ros2"),
      "the camera does not stop; leaving it behind, still open");
  } catch (...) {
    if (!worker.joinable()) {
      // No thread to be had. Here, stop() must not wait, so the capture ends first.
      try {
        end_capture();
      } catch (...) {
      }
      shut_down();
      return;
    }
  }
  worker.detach();
}

void ArducamCamera::update_intrinsics()
{
  int fx = 0;
  int fy = 0;
  auto error = camera_->getControl(Arducam::Control::INTRINSIC_FX, &fx);
  if (error == Arducam::ArducamSuccess) {
    error = camera_->getControl(Arducam::Control::INTRINSIC_FY, &fy);
  }
  if (error == Arducam::ArducamSuccess) {
    intrinsics_ = Intrinsics{fx / kFocalLengthScale, fy / kFocalLengthScale};
  } else if (!intrinsics_) {
    check(error, "read the camera's focal length");
  }  // else the last ones: they hardly change, and are no reason to lose the frame
}

bool ArducamCamera::wait_for_frame(std::chrono::milliseconds timeout, const FrameHandler & handler)
{
  Arducam::ArducamFrameBuffer * const buffer =
    camera_->requestFrame(static_cast<int16_t>(timeout.count()));
  if (buffer == nullptr) {
    return false;
  }
  // Gives the frame back to the SDK, also if the handler throws.
  const auto release = [this](Arducam::ArducamFrameBuffer * b) { camera_->releaseFrame(b); };
  const std::unique_ptr<Arducam::ArducamFrameBuffer, decltype(release)> guard(buffer, release);

  Arducam::FrameFormat depth = {};
  Arducam::FrameFormat confidence = {};
  DepthFrame frame;
  frame.image.depth_mm =
    static_cast<const float *>(buffer->getData(Arducam::FrameType::DEPTH_FRAME));
  frame.image.confidence =
    static_cast<const float *>(buffer->getData(Arducam::FrameType::CONFIDENCE_FRAME));
  if (
    frame.image.depth_mm == nullptr || frame.image.confidence == nullptr ||
    buffer->getFormat(Arducam::FrameType::DEPTH_FRAME, depth) != Arducam::ArducamSuccess ||
    buffer->getFormat(Arducam::FrameType::CONFIDENCE_FRAME, confidence) !=
      Arducam::ArducamSuccess ||
    depth.width != confidence.width || depth.height != confidence.height) {
    return false;
  }
  // The frame's own size. Arducam's Python node derives it from the camera info: for the VGA
  // camera, whose info has the raw height, height / 10 - 1, which is the frame's height.
  frame.image.width = depth.width;
  frame.image.height = depth.height;
  update_intrinsics();
  frame.intrinsics = *intrinsics_;
  handler(frame);
  return true;
}

}  // namespace arducam_tof_ros2
