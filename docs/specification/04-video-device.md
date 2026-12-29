# 4. Video devices

**Owns:** `src/video_device.hpp`, `src/video_device.cpp`. **Needs:** nothing, not even ROS. Linux only.

Finds the camera's `/dev/videoN`, checks it before the SDK opens it, and lists this process's open
devices, so that chapter 6 can clean up after the SDK.

## Interface

```cpp
// SPDX-License-Identifier: Apache-2.0
#ifndef VIDEO_DEVICE_HPP_
#define VIDEO_DEVICE_HPP_

#include <sys/types.h>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace arducam_tof_ros2
{

// The name of the ToF's sensor entity contains this ("arducam-pivariety 10-000c").
inline constexpr char kSensorName[] = "arducam-pivariety";

// One entity of a media device. 'device' is the name of its node in /dev ("video4",
// "v4l-subdev2"), empty if it has none.
struct MediaEntity
{
  std::string name;
  std::string device;
  dev_t number = 0;  // of that node; 0 if it has none
};

// The value of the video_index parameter: nullopt for "auto", else the N of /dev/videoN.
// Throws std::invalid_argument for anything else.
std::optional<int> parse_video_index(const std::string & text);

// "video4" -> 4; nullopt for any other device name.
std::optional<int> video_number(const std::string & device);

// The DEVNAME of a sysfs uevent file; empty if it has none.
std::string device_name_from_uevent(const std::string & uevent);

// The lowest /dev/videoN of a media device that has the sensor. nullopt if the sensor or a video
// device is missing.
std::optional<int> video_index_of(
  const std::vector<MediaEntity> & entities, const std::string & sensor = kSensorName);

// The entities of a media device (what 'media-ctl -p' prints), empty if it cannot be read.
std::vector<MediaEntity> read_media_entities(const std::string & media_device);

// video_index_of() for the first /dev/media* that has the sensor and a video device.
std::optional<int> find_video_index(const std::string & sensor = kSensorName);

// Checks that the path is a V4L2 device that answers, and returns its device number. Throws
// std::runtime_error with the reason if not.
dev_t require_v4l2_device(const std::string & path);

// The nodes of the camera that a video device belongs to: all of its media device's, so also the
// subdevices. Only the video device itself if it has no media device.
std::vector<dev_t> camera_devices_of(dev_t video);

struct OpenDescriptor
{
  int fd;
  dev_t device;
};

// This process's open file descriptors of character devices.
std::vector<OpenDescriptor> open_device_descriptors();

// Those of one device.
std::vector<int> open_descriptors_of(dev_t device);

// Ends the capture on a V4L2 file descriptor, which also wakes a thread that waits in it for a
// frame.
void stop_v4l2_streaming(int fd) noexcept;

}  // namespace arducam_tof_ros2

#endif  // VIDEO_DEVICE_HPP_
```

## Background

- On a Raspberry Pi 5 each CSI port is a media device (`/dev/mediaN`) with its own eight video
  devices and its subdevices. Which port comes first can change at each boot. So `/dev/video0` can be
  another camera.
- The media device of the ToF camera has an entity whose name contains `arducam-pivariety`
  (`arducam-pivariety 10-000c`). The SDK opens the lowest video device of that media device.
- For example: `media0` has the sensor on `v4l-subdev6` and `video8` to `video15`: open `video8`.

## Text functions

| Function | Behaviour |
|---|---|
| `parse_video_index` | `"auto"` gives `nullopt`. A decimal number and nothing else gives its value. All other text throws `std::invalid_argument`, whose message contains the text: empty, `Auto`, `-1`, `4x`, ` 4`, `4.0`, `/dev/video4`, numbers too large for `int` |
| `video_number` | `"video"` followed by such a number. `video`, `videoX`, `video-1`, `v4l-subdev2` and `media0` give `nullopt` |
| `device_name_from_uevent` | the rest of the first line that starts with `DEVNAME=`, or empty |

## Search

- `video_index_of(entities, sensor)`: `nullopt` unless an entity's name contains `sensor`. Then the
  lowest video number of all the entities, compared as numbers (`video9` before `video10`);
  `nullopt` if there is none.
- `read_media_entities(path)`: opens the media device read-only and loops over
  `MEDIA_IOC_ENUM_ENTITIES`. It starts with the id `MEDIA_ENT_ID_FLAG_NEXT`, goes on with
  `id | MEDIA_ENT_ID_FLAG_NEXT`, and stops at the first error, which is the normal end.
  - The name in the kernel's structure may not end with a zero byte (`strnlen`).
  - An entity whose `dev.major` is not 0 has a node: `number` is `makedev(major, minor)`, and
    `device` is the `DEVNAME` in `/sys/dev/char/<major>:<minor>/uevent`.
  - Whatever cannot be opened, or is no media device, gives an empty list. It never throws.
- `find_video_index(sensor)`: `video_index_of()` for each `/dev/media*`, sorted by name; the first
  that gives an index.
- `camera_devices_of(video)`: the numbers of all the nodes of the media device that `video` belongs
  to, `video` included. If there is no such media device: only `video`.

## Checks and descriptors

- `require_v4l2_device(path)`: opens the path with `O_RDWR | O_NONBLOCK`, sends `VIDIOC_QUERYCAP`,
  closes it, and returns `st_rdev`. Throws `std::runtime_error` with the action, the path and the
  system's message if any of that fails.
  *Why:* the SDK sends the same request, and calls `exit()` if it fails.
- `open_device_descriptors()`: every entry of `/proc/self/fd` that is a character device
  (`fstat`, `S_ISCHR`), with its `st_rdev`. A descriptor that is closed meanwhile is skipped.
- `open_descriptors_of(device)`: those with that number, only the descriptors.
- `stop_v4l2_streaming(fd)`: `VIDIOC_STREAMOFF` for `V4L2_BUF_TYPE_VIDEO_CAPTURE` and for
  `V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE`. Errors are ignored: only one of them fits the device.
  It wakes a thread that waits in the device for a frame.

## Rules for all of it

- Every descriptor opened here has `O_CLOEXEC` and is closed on every path, by a small owner class.
- Every `ioctl` is repeated on `EINTR`.
- Directories are listed with `std::error_code`, not exceptions: `/dev` can change meanwhile.

## Acceptance

`test_video_device` passes, on a machine without cameras. It checks the text functions with the
values above; `video_index_of` with a list whose numbers are 10, 9 and 15 (gives 9), with another
sensor, without video devices, and empty; `read_media_entities` with a missing path and `/dev/null`
(empty); `camera_devices_of` with `/dev/full` (itself); `require_v4l2_device` with a missing path
and `/dev/null` (throws, with the path in the text); and `open_descriptors_of` before, during and
after `/dev/full` is open.
