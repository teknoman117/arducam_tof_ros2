// SPDX-License-Identifier: Apache-2.0
#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "video_device.hpp"

using arducam_tof_ros2::device_name_from_uevent;
using arducam_tof_ros2::MediaEntity;
using arducam_tof_ros2::open_descriptors_of;
using arducam_tof_ros2::parse_video_index;
using arducam_tof_ros2::read_media_entities;
using arducam_tof_ros2::require_v4l2_device;
using arducam_tof_ros2::video_index_of;
using arducam_tof_ros2::video_number;

TEST(VideoIndex, AutoOrANumber)
{
  EXPECT_EQ(parse_video_index("auto"), std::nullopt);
  EXPECT_EQ(parse_video_index("0"), 0);
  EXPECT_EQ(parse_video_index("12"), 12);
  for (const char * text : {"", "Auto", "-1", "4x", " 4", "4.0", "/dev/video4", "99999999999"}) {
    EXPECT_THROW(parse_video_index(text), std::invalid_argument) << text;
  }
}

TEST(VideoIndex, NumberOfAVideoDevice)
{
  EXPECT_EQ(video_number("video0"), 0);
  EXPECT_EQ(video_number("video23"), 23);
  for (const char * device : {"", "video", "videoX", "video-1", "v4l-subdev2", "media0"}) {
    EXPECT_EQ(video_number(device), std::nullopt) << device;
  }
}

TEST(VideoIndex, DeviceNameFromUevent)
{
  EXPECT_EQ(device_name_from_uevent("MAJOR=81\nMINOR=4\nDEVNAME=video4\n"), "video4");
  EXPECT_EQ(device_name_from_uevent("MAJOR=81\nXDEVNAME=no\n"), "");
  EXPECT_EQ(device_name_from_uevent(""), "");
}

// The entities of a Pi 5's camera interface, shortened.
std::vector<MediaEntity> camera_interface(const std::string & sensor)
{
  return {
    {"csi2", "v4l-subdev0"},        {"pisp-fe", "v4l-subdev1"},
    {sensor, "v4l-subdev2"},        {"rp1-cfe-csi2_ch1", "video10"},
    {"rp1-cfe-csi2_ch0", "video9"}, {"rp1-cfe-fe_config", "video15"},
  };
}

TEST(VideoIndex, LowestVideoDeviceOfTheMediaDeviceWithTheSensor)
{
  // 9, not 10: numbers, not text
  EXPECT_EQ(video_index_of(camera_interface("arducam-pivariety 10-000c")), 9);
  EXPECT_EQ(video_index_of(camera_interface("imx708_wide")), std::nullopt);
  EXPECT_EQ(video_index_of({{"arducam-pivariety 10-000c", "v4l-subdev2"}}), std::nullopt);
  EXPECT_EQ(video_index_of({}), std::nullopt);
}

TEST(MediaDevice, NoEntitiesWithoutAMediaDevice)
{
  EXPECT_TRUE(read_media_entities("/dev/does_not_exist").empty());
  EXPECT_TRUE(read_media_entities("/dev/null").empty());
}

TEST(MediaDevice, ADeviceWithoutOneIsItsOwnCamera)
{
  struct stat status = {};
  ASSERT_EQ(::stat("/dev/full", &status), 0);
  EXPECT_EQ(
    arducam_tof_ros2::camera_devices_of(status.st_rdev), std::vector<dev_t>{status.st_rdev});
}

TEST(V4l2Device, RefusesWhatTheSdkWouldExitOn)
{
  EXPECT_THROW(require_v4l2_device("/dev/does_not_exist"), std::runtime_error);
  // It opens, but does not answer VIDIOC_QUERYCAP.
  try {
    require_v4l2_device("/dev/null");
    FAIL() << "accepted /dev/null";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("/dev/null"), std::string::npos) << e.what();
  }
}

TEST(OpenDescriptors, FindsThoseOfOneDevice)
{
  struct stat status = {};
  ASSERT_EQ(::stat("/dev/full", &status), 0);
  const auto before = open_descriptors_of(status.st_rdev);
  const int full = ::open("/dev/full", O_RDWR);
  const int zero = ::open("/dev/zero", O_RDWR);
  ASSERT_GE(full, 0);
  ASSERT_GE(zero, 0);
  const auto during = open_descriptors_of(status.st_rdev);
  ::close(full);
  ::close(zero);
  EXPECT_EQ(during.size(), before.size() + 1);
  EXPECT_EQ(std::count(during.begin(), during.end(), full), 1);
  EXPECT_EQ(open_descriptors_of(status.st_rdev), before);
}
