# arducam_tof_ros2

ROS 2 (Jazzy) node for the [Arducam ToF camera](https://github.com/ArduCAM/Arducam_tof_camera), in
C++: a point cloud and a depth image. It is a composable component, so it can share one process
with other nodes, and subscribers in that process get the clouds without a copy.

It replaces Arducam's own publisher in Python (`arducam_rclpy_tof_pointcloud`), with the same
topics and the same data. [Differences](#differences-from-arducams-node) lists what it does
otherwise.

## Build

Arducam's SDK is needed for the node, and is in Arducam's apt repository (amd64, arm64 and armhf).
On Ubuntu 24.04 or Debian, as root:

```bash
curl -fsSL --compressed https://arducam.github.io/arducam_ppa/KEY.gpg \
    -o /usr/share/keyrings/arducam-keyring.asc
echo "deb [signed-by=/usr/share/keyrings/arducam-keyring.asc] https://arducam.github.io/arducam_ppa linux main" \
    > /etc/apt/sources.list.d/arducam.list
apt-get update && \
    apt-get install -y arducam-tof-sdk-dev arducam-config-parser-dev
```

Name both packages: the SDK also needs the second one to load, but does not declare it.

These are only libraries. The camera also needs its kernel driver on the host: on a
Raspberry Pi, `dtoverlay=arducam-pivariety` in `config.txt` (on a Pi 5, with `,cam0` for that port),
see [Arducam's instructions](https://github.com/ArduCAM/Arducam_tof_camera).

Then, in any colcon workspace:

```bash
cd ~/ros2_ws/src && git clone https://github.com/teknoman117/arducam_tof_ros2.git && cd ..
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select arducam_tof_ros2
```

**Without the SDK** (or with an incomplete one) the package also builds, with a CMake warning, but
has no node: only the parts that do not need the SDK are compiled and tested. The package being
installed therefore does not mean that the component is. A launch file can ask the ament index:

```python
from ament_index_python.resources import has_resource
if has_resource('rclcpp_components', 'arducam_tof_ros2'):   # built with the SDK
```

CMake looks for the SDK when it configures. If you install it later, build again with
`--cmake-clean-cache`.

## Run

In a component container, which other nodes can share:

```python
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    return LaunchDescription([ComposableNodeContainer(
        name='sensors', namespace='', package='rclcpp_components',
        executable='component_container', output='screen',
        composable_node_descriptions=[ComposableNode(
            package='arducam_tof_ros2', plugin='arducam_tof_ros2::TofNode', name='tof',
            parameters=[{'frame_id': 'tof_optical_frame', 'video_index': 'auto'}],
            remappings=[('point_cloud', '/tof/points'), ('depth_frame', '/tof/depth')],
            extra_arguments=[{'use_intra_process_comms': True}],
        )],
    )])
```

`use_intra_process_comms` is what avoids the copy; set it for the subscribers too.

On its own:

```bash
ros2 run arducam_tof_ros2 tof_node --ros-args -p video_index:=auto -r point_cloud:=/tof/points
```

The user needs access to the camera's devices (`/dev/video*`, `/dev/media*`, `/dev/v4l-subdev*`,
`/dev/i2c-*`): usually the groups `video` and `i2c`.

In a container on a Raspberry Pi, also let the SDK see the board's model, or it does not find the
camera's I2C bus ("I2C bus name doesn't match any bus present!"). Containers hide `/sys/firmware` by
default. With podman: `--security-opt unmask=/sys/firmware`, and `--group-add keep-groups` if it is
rootless.

## Topics

| Topic | Type | |
|---|---|---|
| `point_cloud` | `sensor_msgs/PointCloud2` | the valid points, unorganized: `x`, `y`, `z` as float32, in metres, in optical coordinates (x right, y down, z forward) |
| `depth_frame` | `std_msgs/Float32MultiArray` | every pixel in metres, row-major, 0 where the confidence is too low. The layout is empty |

Both are reliable with depth 10. Each camera frame is published once, stamped when it arrives from
the SDK. A topic without subscribers costs nothing: its message is not computed.

## Parameters

All are read once, at startup. `config/arducam_tof.yaml` has the defaults.

| Parameter | Default | |
|---|---|---|
| `frame_id` | `tof_optical_frame` | frame of the point cloud. The node publishes no TF |
| `video_index` | `auto` | `auto`, or the N of the camera's `/dev/videoN`. A number or a string (`4`, `"4"`), so a launch argument can be passed on as it is |
| `cfg` | `""` | the SDK's camera configuration file. The SDK takes one for USB cameras only, and `video_index` is then the number of the USB camera (`auto`: 0) |
| `confidence_threshold` | `30` | pixels with a lower confidence are invalid (integer) |

`auto` takes the media device that has an `arducam-pivariety` entity, and its lowest
`/dev/videoN`. On a Raspberry Pi 5 every CSI port has its own video devices, and which port comes
first can change. While there is no such media device, the node warns and keeps looking; it does not
open another camera.

## Sharing a process

All camera calls run in the node's own thread (`tof_camera` in `top -H`). A camera that is missing
or fails is tried again after 1 s, then less often, up to every 10 s. The node also opens the
camera again if no frame arrives for 5 s.

The SDK (0.1.24) is not made for a process that has to survive its failures.
`src/arducam_camera.cpp` works around these:

- `open()` calls `exit()` if the video device does not answer `VIDIOC_QUERYCAP`. The node tries the
  same request first.
- A failed `open()` leaves the camera's devices open (video, subdevices, I2C). The node closes them,
  or the retries would use up the process's file descriptors.
- `stop()` never returns if the sensor has gone silent (a loose cable). The node ends the capture
  itself after 250 ms. If that does not help either, it gives the camera up after 2 s, so that it
  can still be unloaded.

Two things remain. The SDK writes its own messages to stdout, unthrottled, at each failed attempt.
And unloading the node holds up the container's executor until the camera has stopped: about one
frame, or half a second if the sensor is silent.

## Differences from Arducam's node

- Each frame is published once. Arducam's node publishes the last frame at 30 Hz with a new stamp,
  also when the camera has stopped.
- The cloud's frame is a parameter, not `map`, and the video device is found, not always
  `/dev/video0`. If there is no ToF camera, no other one is opened.
- A missing camera is not an error at startup; the node waits for it.
- The range control is set to 4000 (mm). Arducam's node passes 4, which the SDK refuses, so that
  node runs with the SDK's default: also 4000.
- An infinite depth is an invalid point.

Otherwise the data is the same: compared with Arducam's node on the same frames, `z` and
`depth_frame` are identical, and `x` and `y` differ by at most the last bit.

## Tests

```bash
colcon test --packages-select arducam_tof_ros2 && colcon test-result --verbose
```

They need neither a camera nor the SDK: the projection, the search for the video device, and the
node on a fake camera. One checks the code style (`.clang-format`, ROS 2's own) if `clang-format` is
installed; `clang-format -i src/*.?pp test/*.?pp` applies it.

## Specification

[docs/specification](docs/specification/01-overview.md) defines how the node is implemented, one
part for each chapter, in enough detail to write it again.

## License

Apache-2.0; see `LICENSE`. The projection and the camera setup are adapted from Arducam's
`arducam_rclpy_tof_pointcloud` (Apache-2.0,
<https://github.com/ArduCAM/Arducam_tof_camera>), rewritten in C++. The SDK is a separate binary
package by Arducam and is not part of this repository.
