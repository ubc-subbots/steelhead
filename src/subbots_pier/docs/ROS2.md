# ROS 2 integration

The optional `ament_python` package accepts a raw or compressed camera feed. Its outputs are JSON detections and an optional annotated image. The node has no actuator or flight-controller interface.

The [public Subbots Steelhead repository](https://github.com/ubc-subbots/steelhead) provides context for the ROS 2 packaging. Verify the topic name, message type and ROS distribution on the actual competition system. All names below are examples or defaults of this package.

## Build

With a ROS 2 environment sourced, put the extracted folder under the workspace's `src` directory. The expected path is `src/subbots_pier/package.xml`. Run the following from the **workspace root**. Use the interpreter supplied by the ROS environment.

```bash
python3 -c "import rclpy, sensor_msgs, std_msgs, cv2, numpy; print(cv2.__version__, numpy.__version__)"
colcon build --packages-select subbots_pier
source install/setup.bash
ros2 pkg executables subbots_pier
```

If required, install the declared system dependencies with `rosdep install --from-paths src/subbots_pier --ignore-src -r -y` before the build. This route uses the system OpenCV and NumPy providers. The ROS environment supplies `rclpy`, `sensor_msgs`, `std_msgs`, `launch` and `launch_ros`. No `cv_bridge` dependency is required. Avoid installing a second copy of the wheel into the same ROS overlay.

## First run with synthetic images

Use a separate bench namespace. Source the ROS installation and `install/setup.bash` in each terminal. From the workspace root, run one command per terminal.

**1. Start the detector.**

```bash
ros2 launch subbots_pier inspection.launch.py ns:=pier_bench image_topic:=/pier_demo/image publish_image:=true panel:=true
```

**2. Publish a repeating synthetic camera sweep.**

```bash
ros2 run subbots_pier pier_demo
```

**3. Check all four labels and cells.**

```bash
python3 src/subbots_pier/examples/check_ros.py
```

The check listens to `/pier_bench/detections` for up to 30 seconds and accepts only frames with the ID `synthetic_pier`. It expects Dent B1, Marine Growth C2, Rust D2 and Missing Bolt E1. Inspect `/pier_bench/annotated` with the team's image viewer. Stop the synthetic publisher and bench node before switching sources.

## Connect the competition feed

Discover the existing image topics on the receiving computer.

```bash
ros2 topic list -t
ros2 topic info --verbose /camera/image_raw
```

Choose **one** launch command and replace the example topic with the discovered one. The compressed option expects the full compressed topic name, including any suffix.

```bash
# sensor_msgs/msg/Image
ros2 launch subbots_pier inspection.launch.py image_topic:=/camera/image_raw transport:=raw publish_image:=true panel:=true

# sensor_msgs/msg/CompressedImage
ros2 launch subbots_pier inspection.launch.py image_topic:=/camera/image_raw/compressed transport:=compressed publish_image:=true panel:=true
```

For an existing launch system, the equivalent node registration can use the usual remappings.

```python
from launch_ros.actions import Node

pier = Node(
    package="subbots_pier",
    executable="pier_node",
    namespace="pier",
    remappings=[("image", "/camera/image_raw")],
    parameters=[{"transport": "raw", "publish_image": True, "panel": False}],
)
```

Add `pier` to the existing launch description. Adjust the input name to match the vehicle. The default standalone namespace is empty when launching directly with `ros2 run`. The supplied launch file selects `pier`.

| Interface | Type | Behaviour |
| --- | --- | --- |
| `image` | `sensor_msgs/msg/Image` | BGR8, RGB8, BGRA8, RGBA8 or MONO8 with row padding. Colour is preferred. |
| `image` with `transport:=compressed` | `sensor_msgs/msg/CompressedImage` | One JPEG or PNG per message. H.264 video and compressed depth require upstream decoding. |
| `/pier/detections` | `std_msgs/msg/String` | JSON snapshot per accepted frame, including empty frames. See [schema](result.schema.json). |
| `/pier/annotated` | `sensor_msgs/msg/Image` | Optional BGR8 copy with the original header. `panel:=false` preserves resolution. The panel is for display only. |

The input subscriber uses a best-effort queue of depth one. Publishers use reliable delivery with depth one. The node processes one frame at a time. Start with `publish_image:=false` on the vehicle if only metadata is needed. For an operator display, run the node on the station and view the annotated topic locally. The ROS node itself does not open a GUI.

### Result timing and failure handling

- `ros.sec`, `ros.nanosec` and `ros.frame_id` preserve the input header. `ros.clock` is `header` for stamped input and `arrival` for zero stamps. In the latter case `timestamp_s` uses a local monotonic clock.
- Equal timestamps for the same stamped stream are ignored. Camera ID changes, clock changes or backward time reset the detector. Gaps greater than 0.25 seconds reset temporal evidence.
- Invalid images are dropped with a rate-limited warning. A stopped camera emits no new messages. Implement a receipt timeout on the consumer so an old result cannot remain on the pilot display.
- If no frames arrive, compare the input type, full remapped name, publisher QoS and ROS domain on both systems. Measure actual end-to-end frame intervals before changing thresholds.

Message definitions are available for [Image](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/Image.msg) and [CompressedImage](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/CompressedImage.msg).
