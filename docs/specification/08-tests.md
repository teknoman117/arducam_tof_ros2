# 8. Tests

**Owns:** `test/`. **Needs:** the interfaces of chapters [3](03-projection.md),
[4](04-video-device.md), [5](05-camera-interface.md) and [7](07-node.md).

GoogleTest. No test needs a camera or the SDK. They are written against the interfaces, so they can
be written before the code.

| File | Tests |
|---|---|
| `test_projection.cpp` | the *Acceptance* list of chapter 3 |
| `test_video_device.cpp` | the *Acceptance* list of chapter 4 |
| `test_tof_node_base.cpp` | the node on a fake camera, below |

## The node on a fake camera

**`FakeCamera`** is a `DepthCamera`. All the cameras of one test share a `Bench` of atomics: how many
were opened, closed, how many frames were delivered, how many are still available, and the last index.
Without an available frame, `wait_for_frame()` sleeps for the timeout and returns `false`. Else it
waits 1 ms and delivers a 2 × 2 image: depth 1000, 2000, 3000, 4000, confidence 100, 100, 0, 100,
focal lengths 2.

**Timing** for the tests: retries from 5 to 20 ms, frame timeout 20 ms, stall 100 ms. Waiting for a
condition has a limit of 10 s, so that a slow machine does not fail.

**`video_index`** is a fixed number in all tests but the one about a missing camera, so that they do
not search the machine's devices.

| Test | Checks |
|---|---|
| publishes each frame once | 5 available frames give exactly 5 clouds and 5 depth images in 1 s. All message fields as in chapter 7. Points (−0.5, −0.5, 1), (0, −1, 2), (0, 0, 4); depths 1, 2, 0, 4. The stamps increase. The factory got the index |
| intra-process | a subscriber with `use_intra_process_comms` gets all its messages from the process |
| no subscribers, no work | with a focal length of 0, which `configure()` refuses, 20 frames pass and the camera is opened once |
| reopens a camera without frames | after 3 frames and then none, it is opened at least 3 times. After the node is destroyed, as many were closed as opened |
| retries a camera that does not open | the factory throws a `std::runtime_error`, then an `int`, then works; `video_index` is the string `"3"` |
| does not open another camera | with `auto` on a machine without a ToF camera, the factory is not called. Skipped if there is one |
| the constructor does not wait | the factory blocks, and the constructor returns |
| the destructor interrupts the pause | with a retry of 5 minutes, the destructor takes less than 2 s |
| parameters | `front` and `-1` as `video_index` throw, and nothing is opened. The defaults. Setting `frame_id` later fails |
| `RepeatFilter` | passes the first text, a different one, and the same one after the period |

## On the hardware

See the *Acceptance* of [chapter 6](06-sdk-camera.md). Reference values, from a Raspberry Pi 5 with
both topics subscribed: 30.0 Hz, and about 8 ms of CPU time for each frame, of which the SDK takes
almost 90 %.

## Acceptance

`colcon test --packages-select arducam_tof_ros2` passes, with and without the SDK, and under
`clang_format`.
