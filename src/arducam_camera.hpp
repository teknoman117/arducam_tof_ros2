// SPDX-License-Identifier: Apache-2.0
#ifndef ARDUCAM_CAMERA_HPP_
#define ARDUCAM_CAMERA_HPP_

#include <sys/types.h>

#include <chrono>
#include <memory>
#include <optional>
#include <vector>

#include "ArducamTOFCamera.hpp"
#include "depth_camera.hpp"

namespace arducam_tof_ros2
{

// The camera through Arducam's SDK (checked against arducam-tof-sdk-dev 0.1.24). The SDK is not
// made for a process that has to survive its failures; arducam_camera.cpp says how that is
// handled.
class ArducamCamera : public DepthCamera
{
public:
  explicit ArducamCamera(const CameraConfig & config);
  ~ArducamCamera() override;

  bool wait_for_frame(std::chrono::milliseconds timeout, const FrameHandler & handler) override;

private:
  void open(const CameraConfig & config);
  void start();
  void close() noexcept;
  void end_capture() const;
  void update_intrinsics();

  std::unique_ptr<Arducam::ArducamTOFCamera> camera_;
  std::vector<dev_t> devices_;            // the video devices the SDK captures from
  std::optional<Intrinsics> intrinsics_;  // the last ones the camera reported
  bool open_ = false;
  bool started_ = false;
};

}  // namespace arducam_tof_ros2

#endif  // ARDUCAM_CAMERA_HPP_
