# 5. Camera interface

**Owns:** `src/depth_camera.hpp`, only a header. **Needs:** `DepthImage` and `Intrinsics` of
[chapter 3](03-projection.md).

What the node needs from a camera. The SDK's camera (chapter 6) and the tests' fake camera
(chapter 8) implement it; the node (chapter 7) uses it. This is what lets those three be written
independently.

## Interface

```cpp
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
  int index = 0;     // /dev/videoN, or the number of the USB camera if 'file' is set
  std::string file;  // the SDK's camera configuration file; empty: CSI camera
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
  using FrameHandler = std::function<void(const DepthFrame &)>;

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
```

## Contract

**Construction.** The factory returns a camera that is open and streaming, never null, or throws. The
exception's text goes into the log, so it says what failed, and for opening on which device. It can take
seconds. The factory
can throw anything, also something that is no `std::exception`.

**`wait_for_frame`**

- Waits for a frame that was not delivered before, at most `timeout`.
- With a frame: calls the handler exactly once, in the calling thread, before it returns `true`.
- Without one: returns `false` and does not call the handler. That is normal, not a failure.
- Throws if the camera has failed. The caller then destroys the camera and makes a new one.
- An exception from the handler passes through. The frame still goes back to the camera.
- The image's pointers are valid only during the handler.

**Destruction.** Closes the camera. It never throws, and ends in limited time, also if the hardware
is gone.

**Threads.** One thread, the node's worker, makes, uses and destroys a camera. An implementation needs
no locks of its own for that.

## Acceptance

It compiles alone. Chapters 6, 7 and 8 use it unchanged.
