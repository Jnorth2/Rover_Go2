# go2_vision

Finds the URC targets in the robot's camera images and works out where they are on the map.
Runs on the Jetson. The web map's **ArUco** and **Object** tasks (see the main README) use it.

- **Objects** (water bottle, orange mallet, rock hammer): the YOLO model trained in [yolo/](../../yolo/README.md).
- **ArUco markers**: OpenCV's ArUco detector. The marker's known size gives its distance.

Start it with the rest of the robot's stack:

```bash
ros2 launch go2_nav navigation.launch.py with_gps:=true use_vision:=true
```

or alone, for testing: `ros2 launch go2_vision vision.launch.py`.

## Model

Build the TensorRT engine **on the Jetson** (an engine only works on the GPU and TensorRT
version it was built with, so never copy one over):

```bash
# laptop
scp yolo/runs/weights/best.onnx northjar@192.168.123.99:~/yolo/
# Jetson
nvidia-smi                      # must list the GPU (it sometimes fails to start at boot)
sudo jetson_clocks              # optional: full clocks for the build and its speed test
~/zenoh_setup/yolo/jetson/build_engine.sh ~/yolo/best.onnx     # writes ~/yolo/best.engine
```

`model` picks how the model runs, by its file name:

| File | Runs with | Needs on the Jetson |
|------|-----------|---------------------|
| `.engine` (default `~/yolo/best.engine`) | TensorRT | TensorRT's Python package (part of JetPack) and `pip install --user --break-system-packages "cuda-bindings==13.2.*"`, the CUDA version from `nvcc --version`. **Not `cuda-python`**: it pulls in NumPy 2, which breaks OpenCV and cv_bridge |
| `.onnx` | ONNX Runtime | `onnxruntime-gpu` for Jetson; on the CPU it takes about 75 ms a frame on the laptop, slower on the Jetson |
| `.pt` | Ultralytics | `ultralytics` with NVIDIA's Jetson PyTorch |

An engine built from the ONNX file has no class names in it. The node then uses
`class_names` (`water bottle, orange mallet, rock hammer`, the training order).
Change that parameter if you retrain with other classes.

## What it publishes

| Topic | Type | What |
|-------|------|------|
| `vision/detections` | `std_msgs/String`, JSON | Every processed frame: kind (`aruco`/`object`), label (marker ID or class), confidence, position `x, y, z` in the map frame, range from the camera, `source` (how the position was found) and the box in the image |
| `vision/info` | `std_msgs/String`, JSON, latched | Every 5 s: classes, backend, model, frames per second, time per frame, whether camera info arrived |
| `vision/annotated/compressed` | `sensor_msgs/CompressedImage` | A small JPEG with the finds drawn in, 2 per second, only while something subscribes (the web map's **Camera** button) |

## How positions are found

| Target | How | Good to know |
|--------|-----|--------------|
| ArUco marker | From its four corners and its size (`solvePnP`) | Works at any range where the marker is detected. **A wrong `marker_size` scales every distance**: 0.15 m set as 0.20 m puts the marker a third further away than it is |
| Object, up to 4 m | Depth image, in the middle of the box | The D435's depth is cut at 4 m (`max_depth`, the driver's threshold filter) |
| Object, further away | Where the line through the bottom of the box meets the ground | Assumes flat ground at the robot's feet, so on a slope or with the robot pitched it can be metres off. Dropped past 15 m (`max_ground_range`). The task counts these least, and the estimate improves as the robot gets closer |

The task on the robot (`route_node.py`) only goes to a target after 3 sightings within
3 s that agree to within 1.5 m. Sightings far outside the search circle are ignored.

## Parameters

| Parameter | Default | |
|-----------|---------|---|
| `model` | `~/yolo/best.engine` | `.engine`, `.onnx` or `.pt` |
| `backend` | `auto` | `tensorrt`, `onnxruntime` or `ultralytics` to force one |
| `class_names` | `water bottle, orange mallet, rock hammer` | Used when the model file has none |
| `confidence` | `0.45` | Object detections below this are dropped (the task also ignores those under 0.5) |
| `detect_objects`, `detect_aruco` | `true` | Turn either off to save time |
| `aruco_dictionary` | `DICT_4X4_50` | **Check against this year's URC rules** |
| `marker_size` | `0.20` | m, side of the black square. **Check against the rules** |
| `image_topic` | `/camera/d435/color/image_raw` | |
| `camera_info_topic` | `/camera/d435/color/camera_info` | |
| `depth_topic` | `/camera/d435/aligned_depth_to_color/image_raw` | Depth aligned to the color image; `''` for none |
| `max_depth` | `4.0` | m |
| `max_ground_range` | `15.0` | m |
| `map_frame` | `map` | |
| `ground_frame` | `base_footprint` | Its z = 0 plane is taken as the ground |
| `rate` | `10.0` | Frames per second, at most |
| `annotated_rate`, `annotated_width` | `2.0`, `480` | Camera picture for the web map |

For another camera, such as the ZED X Mini, set the three topics (the launch file takes
`image_topic`, `camera_info_topic` and `depth_topic`). Depth must be aligned to the color
image and in millimetres (16-bit) or metres (32-bit float).

## Checking it

```bash
ros2 topic echo /vision/info --once        # fps, backend, camera: true
ros2 topic echo /vision/detections         # hold a target in front of the camera
```

Then press **Camera** on the web map to see what it finds. A marker or object placed at a
measured distance should come out within about 10% at 3–4 m.
