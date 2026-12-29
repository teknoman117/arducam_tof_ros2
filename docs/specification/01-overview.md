# 1. Overview

This specification describes `arducam_tof_ros2` completely enough to write it again without seeing
the code. Each chapter from 2 on is one work package. Agents (or people) can work on different
chapters at the same time, because the interfaces between them are fixed here, word for word.

| Chapter | Files it owns | Needs the interface of |
|---|---|---|
| [2. Build and packaging](02-build-and-packaging.md) | `CMakeLists.txt`, `package.xml`, `config/`, `.clang-format` | all file names below |
| [3. Projection](03-projection.md) | `src/projection.{hpp,cpp}` | |
| [4. Video devices](04-video-device.md) | `src/video_device.{hpp,cpp}` | |
| [5. Camera interface](05-camera-interface.md) | `src/depth_camera.hpp` | 3 |
| [6. SDK camera](06-sdk-camera.md) | `src/arducam_camera.{hpp,cpp}` | 4, 5 |
| [7. Node](07-node.md) | `src/tof_node_base.{hpp,cpp}`, `src/tof_node.cpp` | 3, 4, 5, 6 |
| [8. Tests](08-tests.md) | `test/` | 3, 4, 5, 7 |

## How to read it

- **Must** marks a requirement. Text under *Why* gives the reason, so that nobody simplifies the
  requirement away.
- A header shown in full is the interface: names, types, defaults and order of public members are
  fixed. Private members are one that works; an implementation can change them.
- A chapter is done when its *Acceptance* section holds.
- When the code changes, the chapter changes in the same commit.

## What it is

A ROS 2 Jazzy node for Arducam's ToF camera (240 × 180 pixels, about 30 frames per second, on a
CSI port), in C++17. It publishes a point cloud and a depth image. It is a component,
`arducam_tof_ros2::TofNode`, so that it can share a process with other nodes and hand them the
clouds without a copy. There is also an executable, `tof_node`.

It replaces Arducam's Python node `arducam_rclpy_tof_pointcloud` with the same topic names, types
and values. The differences that are intended:

- Each camera frame is published once. (Arducam's node repeats the last one at 30 Hz.)
- The cloud's `frame_id` is a parameter, and the video device is found.
- A missing camera is not an error at startup.
- A pixel with infinite depth is not a point.

## Requirements that shape the design

1. **Nothing here may end the process, or block it.** Other nodes live in it. That covers the SDK,
   which calls `exit()`, leaks descriptors and blocks forever in some failures (chapter 6).
2. **The executor never waits for the camera.** All camera calls run in the node's own thread. The
   one exception is the destructor, which waits for that thread for a limited time.
3. **The camera can come and go.** Its driver can load late and its cable can fail. The node keeps
   trying, and never opens another camera instead.
4. **No subscribers, no work.** A message is only computed if somebody receives it.
5. **It builds without the SDK**, then without the node, with everything else tested.
6. **No process-wide state**: no signal handlers, no `static` variables that change, no
   `RCLCPP_*_THROTTLE` (its state is a `static`, shared by all nodes of the class).

## Structure

```
             tof_core (static library, no SDK)                tof_node_component (shared library)
 ┌──────────────────────────────────────────────────┐   ┌─────────────────────────────────────────┐
 │ TofNodeBase ──uses──> Projector, depth_to_metres │<──│ TofNode : TofNodeBase                   │
 │   │  └────────uses──> find_video_index()         │   │   passes a factory for                  │
 │   └──DepthCameraFactory──> DepthCamera           │<──│ ArducamCamera : DepthCamera ──> the SDK │
 └──────────────────────────────────────────────────┘   └─────────────────────────────────────────┘
```

`TofNodeBase` only knows the abstract `DepthCamera`. The tests give it a fake one.

## Threads

| Thread | Runs | Touches |
|---|---|---|
| the executor's | constructor, destructor, parameter services | the stop flag, the thread handle |
| `tof_camera`, one per node | finding, opening, reading and closing the camera; computing and publishing | everything else |
| the SDK's own | capture | the SDK |
| a helper, only while the camera closes | the SDK's `stop()`, `close()` and destructor | the SDK camera, which it owns |

The parameters are read in the constructor before the worker starts, and are constant after that.
So the only shared state is the stop flag, an atomic with a mutex and a condition variable to
interrupt the pauses. Publishing from the worker is allowed: rclcpp publishers are thread-safe.

## Life of a frame

1. The worker waits in `DepthCamera::wait_for_frame()`, at most 200 ms at a time.
2. The camera calls the handler with pointers into the SDK's buffer, valid only during the call.
3. The node takes the time (the stamp), and computes and publishes the messages that have
   subscribers.
4. The handler returns, and the camera gives the buffer back to the SDK.

## Conventions

- Optical coordinates: x right, y down, z forward, in metres. The node publishes no TF.
- The code style is in `.claude/rules/cpp.md` and `.clang-format`.
- Every source file starts with `// SPDX-License-Identifier: Apache-2.0`. `projection.cpp` and
  `arducam_camera.cpp` also say that they are adapted from Arducam's node (Apache-2.0,
  <https://github.com/ArduCAM/Arducam_tof_camera>).
- Everything is in the namespace `arducam_tof_ros2`. Headers stay in `src/`: none is installed.
