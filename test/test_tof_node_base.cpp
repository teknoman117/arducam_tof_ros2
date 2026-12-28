// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "tof_node_base.hpp"
#include "video_device.hpp"

using arducam_tof_ros2::CameraConfig;
using arducam_tof_ros2::DepthCamera;
using arducam_tof_ros2::DepthFrame;
using arducam_tof_ros2::RepeatFilter;
using arducam_tof_ros2::TofNodeBase;
using sensor_msgs::msg::PointCloud2;
using std::chrono::milliseconds;
using std::chrono::steady_clock;
using std_msgs::msg::Float32MultiArray;

namespace
{

constexpr auto kPatience = std::chrono::seconds(10);

TofNodeBase::Timing fast()
{
  TofNodeBase::Timing timing;
  timing.first_retry = milliseconds(5);
  timing.longest_retry = milliseconds(20);
  timing.frame_timeout = milliseconds(20);
  timing.stall = milliseconds(100);
  return timing;
}

// What the fake cameras of one test share.
struct Bench
{
  std::atomic<int> opened{0};
  std::atomic<int> closed{0};
  std::atomic<int> frames{0};     // delivered
  std::atomic<int> available{0};  // still to deliver
  std::atomic<int> last_index{-1};
  double fx = 2.0;
  std::vector<float> depth{1000, 2000, 3000, 4000};
  std::vector<float> confidence{100, 100, 0, 100};
};

class FakeCamera : public DepthCamera
{
public:
  explicit FakeCamera(Bench & bench) : bench_(bench) { ++bench_.opened; }
  ~FakeCamera() override { ++bench_.closed; }

  bool wait_for_frame(milliseconds timeout, const FrameHandler & handler) override
  {
    if (bench_.available == 0) {
      std::this_thread::sleep_for(timeout);
      return false;
    }
    --bench_.available;
    std::this_thread::sleep_for(milliseconds(1));
    DepthFrame frame;
    frame.image = {bench_.depth.data(), bench_.confidence.data(), 2, 2};
    frame.intrinsics = {bench_.fx, 2.0};
    handler(frame);
    ++bench_.frames;
    return true;
  }

private:
  Bench & bench_;
};

class TofNodeTest : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  std::shared_ptr<TofNodeBase> make_node(
    const std::vector<rclcpp::Parameter> & parameters = {}, bool intra_process = false)
  {
    // A fixed index: these tests do not search the machine's media devices.
    std::vector<rclcpp::Parameter> all{rclcpp::Parameter("video_index", 7)};
    all.insert(all.end(), parameters.begin(), parameters.end());
    return std::make_shared<TofNodeBase>(
      rclcpp::NodeOptions().parameter_overrides(all).use_intra_process_comms(intra_process),
      [this](const CameraConfig & config) {
        bench.last_index = config.index;
        return std::make_unique<FakeCamera>(bench);
      },
      fast());
  }

  static bool wait_until(const std::function<bool()> & condition)
  {
    const auto end = steady_clock::now() + kPatience;
    while (!condition()) {
      if (steady_clock::now() > end) {
        return false;
      }
      std::this_thread::sleep_for(milliseconds(1));
    }
    return true;
  }

  Bench bench;
};

}  // namespace

TEST_F(TofNodeTest, PublishesEachFrameOnce)
{
  const auto node = make_node();
  const auto listener = std::make_shared<rclcpp::Node>("listener");
  std::vector<PointCloud2> clouds;
  std::vector<Float32MultiArray> depths;
  const auto cloud_subscription = listener->create_subscription<PointCloud2>(
    "point_cloud", 10, [&clouds](const PointCloud2 & m) { clouds.push_back(m); });
  const auto depth_subscription = listener->create_subscription<Float32MultiArray>(
    "depth_frame", 10, [&depths](const Float32MultiArray & m) { depths.push_back(m); });
  ASSERT_TRUE(wait_until([&] {
    return node->count_subscribers("point_cloud") == 1 &&
           node->count_subscribers("depth_frame") == 1 &&
           cloud_subscription->get_publisher_count() == 1 &&
           depth_subscription->get_publisher_count() == 1;
  }));
  std::this_thread::sleep_for(milliseconds(200));  // both ends of the match

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(listener);
  const auto start = node->now();
  bench.available = 5;
  const auto end = steady_clock::now() + std::chrono::seconds(1);
  while (steady_clock::now() < end) {
    executor.spin_some(milliseconds(10));
    std::this_thread::sleep_for(milliseconds(1));
  }

  // Not more: a frame is not repeated while the camera has no new one.
  ASSERT_EQ(clouds.size(), 5U);
  ASSERT_EQ(depths.size(), 5U);
  EXPECT_EQ(bench.last_index, 7);

  const auto & cloud = clouds.front();
  EXPECT_EQ(cloud.header.frame_id, "tof_optical_frame");
  EXPECT_EQ(cloud.height, 1U);
  EXPECT_EQ(cloud.width, 3U);
  EXPECT_EQ(cloud.point_step, 12U);
  EXPECT_EQ(cloud.row_step, 36U);
  EXPECT_FALSE(cloud.is_dense);
  EXPECT_FALSE(cloud.is_bigendian);
  ASSERT_EQ(cloud.fields.size(), 3U);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(cloud.fields[i].name, std::string(1, static_cast<char>('x' + i)));
    EXPECT_EQ(cloud.fields[i].offset, 4 * i);
    EXPECT_EQ(cloud.fields[i].datatype, sensor_msgs::msg::PointField::FLOAT32);
    EXPECT_EQ(cloud.fields[i].count, 1U);
  }
  std::vector<float> points(9);
  ASSERT_EQ(cloud.data.size(), 36U);
  std::memcpy(points.data(), cloud.data.data(), 36);
  EXPECT_EQ(points, (std::vector<float>{-0.5F, -0.5F, 1.0F, 0.0F, -1.0F, 2.0F, 0.0F, 0.0F, 4.0F}));
  EXPECT_EQ(depths.front().data, (std::vector<float>{1.0F, 2.0F, 0.0F, 4.0F}));
  EXPECT_TRUE(depths.front().layout.dim.empty());

  rclcpp::Time previous = start;
  for (const auto & message : clouds) {
    const rclcpp::Time stamp(message.header.stamp, start.get_clock_type());
    EXPECT_GT(stamp, previous);
    previous = stamp;
  }
}

TEST_F(TofNodeTest, IntraProcessSubscriberTakesTheMessageItself)
{
  const auto node = make_node({}, true);
  const auto listener =
    std::make_shared<rclcpp::Node>("listener", rclcpp::NodeOptions().use_intra_process_comms(true));
  int intra = 0;
  int other = 0;
  const auto subscription = listener->create_subscription<PointCloud2>(
    "point_cloud", 10, [&](PointCloud2::UniquePtr, const rclcpp::MessageInfo & info) {
      ++(info.get_rmw_message_info().from_intra_process ? intra : other);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(listener);
  ASSERT_TRUE(wait_until([&] { return subscription->get_publisher_count() == 1; }));
  std::this_thread::sleep_for(milliseconds(200));
  bench.available = 3;
  EXPECT_TRUE(wait_until([&] {
    executor.spin_some();
    return intra == 3;
  }));
  EXPECT_EQ(other, 0);
}

TEST_F(TofNodeTest, NoSubscribersNoWork)
{
  // The projection refuses this focal length, and the node would reopen the camera.
  bench.fx = 0.0;
  bench.available = 20;
  const auto node = make_node();
  ASSERT_TRUE(wait_until([&] { return bench.frames == 20; }));
  EXPECT_EQ(bench.opened, 1);
}

TEST_F(TofNodeTest, ReopensACameraWithoutFrames)
{
  bench.available = 3;
  auto node = make_node();
  ASSERT_TRUE(wait_until([&] { return bench.opened >= 3; }));
  EXPECT_GE(bench.closed, bench.opened - 1);
  node.reset();
  EXPECT_EQ(bench.closed, bench.opened);
}

TEST_F(TofNodeTest, RetriesACameraThatDoesNotOpen)
{
  std::atomic<int> attempts{0};
  auto node = std::make_shared<TofNodeBase>(
    rclcpp::NodeOptions().append_parameter_override("video_index", "3"),
    [&](const CameraConfig & config) -> std::unique_ptr<DepthCamera> {
      EXPECT_EQ(config.index, 3);
      switch (++attempts) {
        case 1:
          throw std::runtime_error("no camera");
        case 2:
          throw 42;  // not even a std::exception ends the process
        default:
          return std::make_unique<FakeCamera>(bench);
      }
    },
    fast());
  bench.available = 1;
  EXPECT_TRUE(wait_until([&] { return bench.frames == 1; }));
  EXPECT_EQ(attempts, 3);
}

TEST_F(TofNodeTest, DoesNotOpenAnotherCameraIfTheToFIsMissing)
{
  if (arducam_tof_ros2::find_video_index()) {
    GTEST_SKIP() << "this machine has a ToF camera";
  }
  std::atomic<int> attempts{0};
  const auto node = std::make_shared<TofNodeBase>(
    rclcpp::NodeOptions(),
    [&](const CameraConfig &) -> std::unique_ptr<DepthCamera> {
      ++attempts;
      return std::make_unique<FakeCamera>(bench);
    },
    fast());
  std::this_thread::sleep_for(milliseconds(200));
  EXPECT_EQ(attempts, 0);
}

TEST_F(TofNodeTest, ConstructorDoesNotWaitForTheCamera)
{
  std::atomic<bool> release{false};
  std::atomic<bool> opening{false};
  const auto start = steady_clock::now();
  auto node = std::make_shared<TofNodeBase>(
    rclcpp::NodeOptions().append_parameter_override("video_index", 0),
    [&](const CameraConfig &) -> std::unique_ptr<DepthCamera> {
      opening = true;
      while (!release) {
        std::this_thread::sleep_for(milliseconds(1));
      }
      throw std::runtime_error("no camera");
    },
    fast());
  EXPECT_LT(steady_clock::now() - start, std::chrono::seconds(2));
  EXPECT_TRUE(wait_until([&] { return opening.load(); }));
  release = true;
}

TEST_F(TofNodeTest, DestructorInterruptsTheRetryPause)
{
  auto timing = fast();
  timing.first_retry = timing.longest_retry = std::chrono::minutes(5);
  std::atomic<int> attempts{0};
  auto node = std::make_shared<TofNodeBase>(
    rclcpp::NodeOptions().append_parameter_override("video_index", 0),
    [&](const CameraConfig &) -> std::unique_ptr<DepthCamera> {
      ++attempts;
      throw std::runtime_error("no camera");
    },
    timing);
  ASSERT_TRUE(wait_until([&] { return attempts == 1; }));
  const auto start = steady_clock::now();
  node.reset();
  EXPECT_LT(steady_clock::now() - start, std::chrono::seconds(2));
}

TEST_F(TofNodeTest, Parameters)
{
  EXPECT_THROW(make_node({rclcpp::Parameter("video_index", "front")}), std::invalid_argument);
  EXPECT_THROW(make_node({rclcpp::Parameter("video_index", -1)}), std::invalid_argument);
  EXPECT_EQ(bench.opened, 0);

  const auto node = make_node({rclcpp::Parameter("frame_id", "other")});
  EXPECT_EQ(node->get_parameter("confidence_threshold").as_int(), 30);
  EXPECT_EQ(node->get_parameter("cfg").as_string(), "");
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("frame_id", "late")).successful);
}

TEST(RepeatFilterTest, PassesChangesAndOldMessages)
{
  RepeatFilter filter(milliseconds(50));
  EXPECT_TRUE(filter.pass("a"));
  EXPECT_FALSE(filter.pass("a"));
  EXPECT_TRUE(filter.pass("b"));
  EXPECT_TRUE(filter.pass("a"));
  std::this_thread::sleep_for(milliseconds(60));
  EXPECT_TRUE(filter.pass("a"));
}
