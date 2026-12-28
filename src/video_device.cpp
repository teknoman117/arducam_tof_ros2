// SPDX-License-Identifier: Apache-2.0
#include "video_device.hpp"

#include <fcntl.h>
#include <linux/media.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

namespace arducam_tof_ros2
{
namespace
{

class FileDescriptor
{
public:
  FileDescriptor(const std::string & path, int flags) : fd_(::open(path.c_str(), flags | O_CLOEXEC))
  {
  }
  ~FileDescriptor()
  {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }
  FileDescriptor(const FileDescriptor &) = delete;
  FileDescriptor & operator=(const FileDescriptor &) = delete;

  int get() const noexcept { return fd_; }
  bool valid() const noexcept { return fd_ >= 0; }

private:
  int fd_;
};

int retry_ioctl(int fd, unsigned long request, void * argument) noexcept  // NOLINT(runtime/int)
{
  int result;
  do {
    result = ::ioctl(fd, request, argument);
  } while (result < 0 && errno == EINTR);
  return result;
}

std::string read_file(const std::string & path)
{
  std::ifstream file(path);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

// A non-negative decimal number, and nothing else.
std::optional<int> parse_number(const std::string & text)
{
  int value = 0;
  const char * const end = text.data() + text.size();
  const auto [last, error] = std::from_chars(text.data(), end, value);
  if (error != std::errc() || last != end || value < 0) {
    return std::nullopt;
  }
  return value;
}

// The entries of a directory, sorted; empty if it cannot be read.
std::vector<std::filesystem::path> list_directory(const std::string & path)
{
  std::vector<std::filesystem::path> entries;
  std::error_code error;
  for (std::filesystem::directory_iterator it(path, error), end; !error && it != end;
       it.increment(error)) {
    entries.push_back(it->path());
  }
  std::sort(entries.begin(), entries.end());
  return entries;
}

std::vector<std::string> list_media_devices()
{
  std::vector<std::string> devices;
  for (const auto & path : list_directory("/dev")) {
    if (path.filename().string().compare(0, 5, "media") == 0) {
      devices.push_back(path.string());
    }
  }
  return devices;
}

}  // namespace

std::optional<int> parse_video_index(const std::string & text)
{
  if (text == "auto") {
    return std::nullopt;
  }
  const auto index = parse_number(text);
  if (!index) {
    throw std::invalid_argument(
      "video_index must be \"auto\" or the N of /dev/videoN, not \"" + text + "\"");
  }
  return index;
}

std::optional<int> video_number(const std::string & device)
{
  const std::string prefix = "video";
  if (device.compare(0, prefix.size(), prefix) != 0) {
    return std::nullopt;
  }
  return parse_number(device.substr(prefix.size()));
}

std::string device_name_from_uevent(const std::string & uevent)
{
  const std::string key = "DEVNAME=";
  std::istringstream lines(uevent);
  for (std::string line; std::getline(lines, line);) {
    if (line.compare(0, key.size(), key) == 0) {
      return line.substr(key.size());
    }
  }
  return {};
}

std::optional<int> video_index_of(
  const std::vector<MediaEntity> & entities, const std::string & sensor)
{
  const bool has_sensor =
    std::any_of(entities.begin(), entities.end(), [&sensor](const MediaEntity & entity) {
      return entity.name.find(sensor) != std::string::npos;
    });
  if (!has_sensor) {
    return std::nullopt;
  }
  std::optional<int> lowest;
  for (const auto & entity : entities) {
    const auto number = video_number(entity.device);
    if (number && (!lowest || *number < *lowest)) {
      lowest = number;
    }
  }
  return lowest;
}

std::vector<MediaEntity> read_media_entities(const std::string & media_device)
{
  std::vector<MediaEntity> entities;
  const FileDescriptor media(media_device, O_RDONLY);
  if (!media.valid()) {
    return entities;
  }
  media_entity_desc description = {};
  description.id = MEDIA_ENT_ID_FLAG_NEXT;
  while (retry_ioctl(media.get(), MEDIA_IOC_ENUM_ENTITIES, &description) == 0) {
    MediaEntity entity;
    entity.name.assign(description.name, ::strnlen(description.name, sizeof(description.name)));
    if (description.dev.major != 0) {
      entity.number = ::makedev(description.dev.major, description.dev.minor);
      // sysfs has the node's name, so /dev is not searched for the device number.
      entity.device = device_name_from_uevent(read_file(
        "/sys/dev/char/" + std::to_string(description.dev.major) + ":" +
        std::to_string(description.dev.minor) + "/uevent"));
    }
    entities.push_back(std::move(entity));

    const auto next = description.id | MEDIA_ENT_ID_FLAG_NEXT;
    description = {};
    description.id = next;
  }
  return entities;
}

std::optional<int> find_video_index(const std::string & sensor)
{
  for (const auto & path : list_media_devices()) {
    if (const auto index = video_index_of(read_media_entities(path), sensor)) {
      return index;
    }
  }
  return std::nullopt;
}

std::vector<dev_t> camera_devices_of(dev_t video)
{
  for (const auto & path : list_media_devices()) {
    std::vector<dev_t> devices;
    for (const auto & entity : read_media_entities(path)) {
      if (entity.number != 0) {
        devices.push_back(entity.number);
      }
    }
    if (std::find(devices.begin(), devices.end(), video) != devices.end()) {
      return devices;
    }
  }
  return {video};
}

dev_t require_v4l2_device(const std::string & path)
{
  const auto fail = [&path](const char * action) {
    const int error = errno;
    throw std::runtime_error(
      "cannot " + std::string(action) + " " + path + ": " + std::generic_category().message(error));
  };
  // O_NONBLOCK: V4L2 does not wait in open(), but the path could be something else.
  const FileDescriptor video(path, O_RDWR | O_NONBLOCK);
  if (!video.valid()) {
    fail("open");
  }
  v4l2_capability capability = {};
  if (retry_ioctl(video.get(), VIDIOC_QUERYCAP, &capability) != 0) {
    fail("use the V4L2 device");
  }
  struct stat status = {};
  if (::fstat(video.get(), &status) != 0) {
    fail("stat");
  }
  return status.st_rdev;
}

std::vector<OpenDescriptor> open_device_descriptors()
{
  std::vector<OpenDescriptor> descriptors;
  for (const auto & path : list_directory("/proc/self/fd")) {
    const auto fd = parse_number(path.filename().string());
    struct stat status = {};
    if (fd && ::fstat(*fd, &status) == 0 && S_ISCHR(status.st_mode)) {
      descriptors.push_back({*fd, status.st_rdev});
    }
  }
  return descriptors;
}

std::vector<int> open_descriptors_of(dev_t device)
{
  std::vector<int> descriptors;
  for (const auto & open : open_device_descriptors()) {
    if (open.device == device) {
      descriptors.push_back(open.fd);
    }
  }
  return descriptors;
}

void stop_v4l2_streaming(int fd) noexcept
{
  // Only the type that the device captures with has an effect; the other one fails with EINVAL.
  for (int type : {V4L2_BUF_TYPE_VIDEO_CAPTURE, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE}) {
    retry_ioctl(fd, VIDIOC_STREAMOFF, &type);
  }
}

}  // namespace arducam_tof_ros2
