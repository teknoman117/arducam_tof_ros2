# 6. SDK camera

**Owns:** `src/arducam_camera.hpp`, `src/arducam_camera.cpp`. **Needs:** the interfaces of
[chapter 4](04-video-device.md) and [chapter 5](05-camera-interface.md), and Arducam's SDK.

The `DepthCamera` on Arducam's SDK. The normal path is short. Most of this chapter is about failures,
because the SDK is not made for a process that has to survive them.

## Interface

```cpp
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
```

## The SDK

C++, namespace `Arducam`, header `ArducamTOFCamera.hpp`, checked with 0.1.24. What is used of it:

```cpp
enum TofErrorCode { ArducamSuccess = 0, /* ... */ };
const char * to_str(TofErrorCode error);
enum class Connection { CSI = 0, USB };
enum DeviceType { DEVICE_VGA, DEVICE_HQVGA, /* ... */ };  // also written DeviceType::DEVICE_HQVGA
enum class FrameType { RAW_FRAME = 0, CONFIDENCE_FRAME, DEPTH_FRAME, /* ... */ };
enum class Control { RANGE = 0, /* ... */ INTRINSIC_FX, INTRINSIC_FY, /* ... */ };
struct FrameFormat { unsigned int width, height; /* ... */ };
struct CameraInfo { DeviceType device_type; /* ... */ };

class ArducamTOFCamera {
  TofErrorCode open(Connection mode, const int index = 0);
  TofErrorCode openWithFile(const char * path, const int index = 0);  // USB cameras only
  TofErrorCode start(FrameType type = FrameType::DEPTH_FRAME);
  TofErrorCode stop();
  TofErrorCode close();
  TofErrorCode setControl(Control mode, int value);
  TofErrorCode getControl(Control mode, int * value);
  CameraInfo getCameraInfo() const;
  ArducamFrameBuffer * requestFrame(int16_t timeout_ms);  // nullptr: none in time
  TofErrorCode releaseFrame(ArducamFrameBuffer * frame);
};

class ArducamFrameBuffer {
  void * getData(FrameType type);  // float * for depth (mm) and confidence
  TofErrorCode getFormat(FrameType type, FrameFormat & format);
};
```

What it does wrong, and what the chapter does about it:

| The SDK | Consequence without care | Handling |
|---|---|---|
| `open()` calls `exit()` if the device does not answer `VIDIOC_QUERYCAP` | the process ends | ask first, below |
| a failed `open()` leaves devices open: the video device, subdevices, the I2C bus | each retry leaks a descriptor, until nothing in the process can open a file | close what is new |
| `stop()` waits for its capture thread, which waits for a frame without a timeout | with a silent sensor the node never unloads | end the capture from outside |
| the destructor of a running camera ends the process (`std::terminate`) | the process ends | stop before destroying, or leak |
| `close()` is only allowed after a successful `open()` | undefined | remember whether it is open |
| its messages go to stdout, unthrottled | noise | none; documented in the README |
| on a Raspberry Pi it reads the board's model from `/sys/firmware/devicetree/base/model`, which containers hide by default | `open()` fails with "Failed to find i2c bus" | none here; the container must show `/sys/firmware` (README) |

## Open

Remember all open device descriptors first (`open_device_descriptors()`).

**With a configuration file** (`config.file` is not empty; USB): `openWithFile(file, index)`. Then
remember the V4L2 devices (character major 81) that were opened since, for *Close*. If it fails, only the
SDK object is destroyed. Whether the SDK exits or leaves devices open in that case is not known: this
path was never tried with a USB camera.

**Else (CSI):**

1. `require_v4l2_device("/dev/video<index>")`. It throws in the cases in which the SDK would exit.
2. `open(Connection::CSI, index)`.
3. If that fails: destroy the SDK object, then close each descriptor that was opened since and is
   either an I2C bus (major 89) or belongs to this camera (`camera_devices_of()`). Then throw.
   *Why not all new ones:* another node in the process can be opening its own camera right now.
4. Remember the video device, for *Close*.

A descriptor is new if no earlier one has the same number **and** the same device.

Every SDK error becomes a `std::runtime_error`: `cannot <action>: <to_str(error)> (<number>)`. The
actions are `open /dev/video<N>`, `open the USB camera <N> with <file>`, `start the camera` and `read the
camera's focal length`.

## Start

1. `start(FrameType::DEPTH_FRAME)`. That gives depth and confidence.
2. If the device type is `DEVICE_HQVGA`, set `Control::RANGE` to 4000 (mm), and ignore the result.
   *Why:* 4000 is also the default that `start()` applies. Arducam's node passes 4, for metres,
   which this SDK refuses.

If the constructor fails anywhere, it runs *Close* and throws the error on.

## Frame

1. `requestFrame(timeout)`. `nullptr`: return `false`.
2. From here, `releaseFrame()` runs on every path, also if the handler throws.
3. Get data and format of `DEPTH_FRAME` and `CONFIDENCE_FRAME`. If a pointer is null, a call fails, or
   the sizes differ: return `false`.
4. The image has the size of the frame's format. (The camera info has the raw height for one model.)
5. Read `INTRINSIC_FX` and `INTRINSIC_FY`, which are in 1/100 pixel. If a read fails, use the last good
   values; only if there are none, throw. *Why:* they hardly change, and reopening the camera costs
   more than a second of frames.
6. Call the handler, return `true`.

## Close

Never throws, and returns within about 2 s, also if the SDK does not. It does nothing without a camera.

1. Take the SDK object out of its `unique_ptr`. From here it is freed by the next step, or never: a
   leak is better than the end of the process.
2. A helper thread owns it, and in this order calls `stop()` if it was started, `close()` if it was
   open, and `delete`. An exception ends that sequence, and the rest is leaked. Then it reports that
   it is done (a `std::promise`).
3. Wait up to 250 ms for it. Normally `stop()` takes one frame.
4. Not done: end the capture with `stop_v4l2_streaming()` on every descriptor this process has of the
   remembered devices, which wakes the SDK's thread. Then wait again. In total 8 rounds of waiting and
   then ending the capture, so 2 s.
5. Done: join the thread. Not done after the 8 rounds: log an error that the camera is left behind,
   still open, with the logger `arducam_tof_ros2`, and detach the thread.
6. If the helper thread cannot be created: end the capture first, so that `stop()` does not wait, then
   run the same sequence in this thread. It **must not** run a second time if the thread did start.

*Why a helper thread:* the SDK's `stop()` cannot be interrupted, only woken. *Why 250 ms:* unloading
a component holds up the container's executor.

The remembered flags (open, started) are reset when the sequence takes them over.

## Acceptance

There is no test without the SDK, and the SDK needs the camera. On the robot:

- Point cloud and depth image at 30 Hz.
- With `video_index` set to another camera: the open fails, the node retries, and the number of
  entries in `/proc/<pid>/fd` stays the same over several attempts.
- Unload the component while it streams: it returns in well under a second, and the process has no
  camera descriptor left. Load it again: it streams.
- Unplug the camera while it streams: the node can still be unloaded, and the process lives.
