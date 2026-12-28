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
