// SPDX-License-Identifier: Apache-2.0
#include <memory>

#include "arducam_camera.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tof_node_base.hpp"

namespace arducam_tof_ros2
{

// The component: the node with the SDK's camera.
class TofNode : public TofNodeBase
{
public:
  explicit TofNode(const rclcpp::NodeOptions & options)
  : TofNodeBase(
      options,
      [](const CameraConfig & config) {return std::make_unique<ArducamCamera>(config);},
      Timing())
  {
  }
};

}  // namespace arducam_tof_ros2

RCLCPP_COMPONENTS_REGISTER_NODE(arducam_tof_ros2::TofNode)
