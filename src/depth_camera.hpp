// SPDX-License-Identifier: Apache-2.0
#ifndef DEPTH_CAMERA_HPP_
#define DEPTH_CAMERA_HPP_

#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "projection.hpp"

namespace arducam_tof_ros2
{

struct CameraConfig
{
  int index = 0;            // /dev/videoN, or the number of the USB camera if 'file' is set
  std::string file;         // the SDK's camera configuration file; empty: CSI camera
};

struct DepthFrame
{
  DepthImage image;
  Intrinsics intrinsics;
};

// A streaming depth camera: what the node needs from the SDK, so that the node can be built and
// tested without it. The constructor of an implementation opens the camera and starts it, and
// throws if it cannot; the destructor closes it.
class DepthCamera
{
public:
  using FrameHandler = std::function<void (const DepthFrame &)>;

  DepthCamera() = default;
  virtual ~DepthCamera() = default;
  DepthCamera(const DepthCamera &) = delete;
  DepthCamera & operator=(const DepthCamera &) = delete;

  // Waits for a new frame and calls the handler with it; the frame is valid only in the handler.
  // Returns false if there was none in time.
  virtual bool wait_for_frame(std::chrono::milliseconds timeout, const FrameHandler & handler) = 0;
};

using DepthCameraFactory = std::function<std::unique_ptr<DepthCamera>(const CameraConfig &)>;

}  // namespace arducam_tof_ros2

#endif  // DEPTH_CAMERA_HPP_
