# 7. Node

**Owns:** `src/tof_node_base.hpp`, `src/tof_node_base.cpp`, `src/tof_node.cpp`.
**Needs:** the interfaces of chapters [3](03-projection.md), [4](04-video-device.md) and
[5](05-camera-interface.md); `tof_node.cpp` also [6](06-sdk-camera.md).

## Interface

```cpp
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
```

`tof_node.cpp` has the component: `class TofNode : public TofNodeBase` with
`explicit TofNode(const rclcpp::NodeOptions &)`. It passes a factory that makes an `ArducamCamera`,
and the default `Timing`. It is registered with
`RCLCPP_COMPONENTS_REGISTER_NODE(arducam_tof_ros2::TofNode)`.

## ROS interface

Node name: `tof`.

| Topic | Type | QoS |
|---|---|---|
| `point_cloud` | `sensor_msgs/msg/PointCloud2` | reliable, volatile, keep last 10 |
| `depth_frame` | `std_msgs/msg/Float32MultiArray` | the same |

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `frame_id` | string | `tof_optical_frame` | the cloud's frame |
| `video_index` | integer or string | `auto` | `auto`, or the N of `/dev/videoN` |
| `cfg` | string | empty | the SDK's configuration file (USB camera); empty: CSI |
| `confidence_threshold` | integer | `30` | pixels with a lower confidence are invalid |

- All have a description and are read-only: they are read once, in the constructor.
- `video_index` has dynamic typing. *Why:* a launch argument `4` arrives as an integer, `auto` as a
  string. An integer is turned into text and goes through `parse_video_index()` like a string. Any other
  type throws.
- `confidence_threshold` has no limits. It is converted to `float`.
- An invalid value makes the constructor throw, before the worker starts. Loading the component then
  fails, and the container goes on.

**Cloud:** height 1, width the number of points. Three fields `x`, `y`, `z` at offsets 0, 4, 8, each
`FLOAT32` with count 1. `point_step` 12, `row_step` 12 × width, little-endian, `is_dense` false.

**Depth:** `data` has every pixel in row-major order, in metres. The layout stays empty.

## Constructor and destructor

The constructor declares the parameters, makes the publishers and starts the worker, last. It does not
wait for the camera.

The destructor sets the stop flag under the mutex, notifies the condition variable and joins the
worker. *Why under the mutex:* else the worker could miss the notification between its check and its
wait.

## Worker

The thread is named `tof_camera` (`pthread_setname_np`). No exception may leave it.

```
retry = first_retry
until stopped:
    try:    stream(camera_factory(camera_config()))      # the camera is destroyed at the end
    catch anything:  log it (below)
    pause(retry), which the stop interrupts
    retry = min(2 * retry, longest_retry)
```

An exception from the logging itself is caught too, and ignored.

**`camera_config()`** runs for each attempt, because the driver can load after the node starts:

- `video_index` is a number: that index.
- `auto` with a `cfg`: index 0.
- `auto` without: `find_video_index()`. If there is none, throw `no media device with
  arducam-pivariety found (is the ToF driver loaded?)`. It **must not** fall back to `/dev/video0`.
  *Why:* that can be another camera, in use by another node.

**`stream()`**, until stopped:

- `wait_for_frame(frame_timeout, publish)`.
- At the first frame, when `wait_for_frame()` has returned `true`, log it, set `retry` back to
  `first_retry` and forget the last failure, but not the last device found. *Why not when it opens:* a camera whose sensor is silent also opens and starts without an error, and the
  retries would never get slower.
- No frame for longer than `stall`, counted from the opening or the last frame: throw `no frames from
  the camera`.

| `Timing` | Default | |
|---|---|---|
| `first_retry`, `longest_retry` | 1 s, 10 s | the pause after a failure doubles |
| `frame_timeout` | 200 ms | how long the destructor waits, at most, for a streaming camera's worker |
| `stall` | 5 s | then the camera is opened again |

## Publishing a frame

1. Take `now()` first. It is the frame's arrival, and the cloud's stamp. (The SDK gives no time.)
2. If `point_cloud` has subscribers (`get_subscription_count()`, which also counts those in the
   process): `configure()`, `project()` into a buffer that is reused for all frames, then copy the
   valid part into a new message.
3. If `depth_frame` has subscribers: `depth_to_metres()` into a new message.

Each message is published as a `std::unique_ptr`. *Why:* with intra-process communication the
subscriber then gets this very message, without a copy. *Why the reused buffer:* the message gives
its memory away, so writing into it directly would allocate and clear the largest possible cloud for
every frame.

## Logs

`RepeatFilter` lets a text through if it differs from the last one that passed, or if that is at least
`period` old. The node has two, with 30 s:

| Level | Text | Filter |
|---|---|---|
| WARN | `ToF camera: <reason>; retrying` | by reason |
| INFO | `ToF camera found at /dev/video<N>` | by device; only for `auto` |
| INFO | `ToF camera is streaming, point cloud frame: <frame_id>` | none, once per opening |

The reason is the exception's text, or `unknown error` if it is no `std::exception`.

## Acceptance

`test_tof_node_base` passes ([chapter 8](08-tests.md) lists what it checks). With the SDK and the
camera, also the acceptance of chapter 6.
