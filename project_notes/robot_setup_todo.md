# Setup steps for the next time the robot is available

Written 2026-12-14, URC tasks and camera detector added 2026-12-19. Everything below was
tested in simulation on the laptop only: terrain prior, onboard GPS alignment, onboard route
follower, the search tasks. The detector ran on the laptop's CPU with ONNX Runtime; its
TensorRT path has never run. Tick off as you go.

## 1. On the laptop, with internet

- [ ] Commit and push the changes (or copy the repo to the Jetson some other way).
- [ ] Build: `cd ~/Rover_Go2 && colcon build --symlink-install --packages-select go2_control_interface go2_elevation go2_vision go2_nav`
- [ ] Check the maps: `ros2 run go2_elevation fetch_dem.py --list` should say "ready" for all
      three sites. They are in `~/.ros/go2_elevation/`.
- [ ] Offline check: start `ros2 run go2_nav go2_map_ui.py`, turn the laptop's internet off and
      open http://localhost:8080. It should say "No internet: using the stored maps" and draw the
      map at all three areas. Restart the UI after downloading maps.

To prepare maps on another laptop (about 40 minutes, 14 GB):

```bash
sudo apt install python3-rasterio python3-pyproj
ros2 run go2_elevation fetch_dem.py     # elevation and slope
ros2 run go2_elevation fetch_map.py     # 3D map and offline background maps
```

## 2. On the Jetson (northjar@192.168.123.99)

- [ ] Install what the new nodes need (needs internet on the Jetson; probably there already):
      `sudo apt install ros-jazzy-geographic-msgs python3-scipy`
- [ ] Get the code and build. New files need a rebuild even with `--symlink-install`:

```bash
cd ~/zenoh_setup && git pull
colcon build --symlink-install --packages-select go2_control_interface go2_elevation go2_vision go2_nav
source install/setup.bash
```

- [ ] Copy the slope data, **from the laptop** (2.4 GB; the robot needs only these two files
      per site):

```bash
rsync -av --mkpath --progress --prune-empty-dirs --include='*/' --include=slope.npy \
      --include=site.json --exclude='*' \
      ~/.ros/go2_elevation/ northjar@192.168.123.99:.ros/go2_elevation/
```

- [ ] Camera detector (for the ArUco and Object tasks). From the laptop:
      `scp yolo/runs/weights/best.onnx northjar@192.168.123.99:~/yolo/` (make `~/yolo` first).
      Then on the Jetson:

```bash
nvcc --version                         # CUDA version, 13.2 on 2026-12-19
# NOT cuda-python: it pulls in NumPy 2 (into ~/.local), which breaks OpenCV and cv_bridge
pip install --user --break-system-packages "cuda-bindings==13.2.*"
python3 -c "import numpy, cuda.bindings.runtime, tensorrt; print(numpy.__version__, tensorrt.__version__)"   # NumPy 1.x
nvidia-smi                             # must list the GPU; if not, cold boot (see Good to know)
grep -n POWER_MODEL /etc/nvpmodel.conf # pick the fastest mode; mode 0 may be 15 W, slower than 25 W
~/zenoh_setup/yolo/jetson/build_engine.sh ~/yolo/best.onnx  # → ~/yolo/best.engine, prints its speed
```

- [ ] Check the ArUco dictionary and marker size in this year's URC rules (defaults
      `DICT_4X4_50`, 0.20 m, both guesses). Wrong size = wrong distance. Set them with
      `marker_size:=0.15` on `navigation.launch.py`, or `aruco_dictionary` in
      `src/go2_vision/launch/vision.launch.py`.

## 3. Start

```bash
# Jetson
ros2 launch go2_nav navigation.launch.py with_gps:=true use_elevation_prior:=true use_vision:=true
# Laptop: RTK base station, then RViz + joystick + web map
ros2 launch go2_odom gps_base.launch.py
ros2 launch go2_nav groundstation_navigation.launch.py
```

`elevation_prior.launch.py` no longer has to be started by hand.

## 4. First test, joystick in hand

- [ ] Drive about 5 m with RTK. The Jetson should log "Map aligned with GPS" and then
      "Publishing slope from corvallis".
- [ ] `ros2 topic echo --once /georef` on the laptop shows `"aligned": true`.
- [ ] Next to a real slope or bank, compare the global costmap in RViz with what you see. If the
      terrain sits beside it, shift it: `ros2 param set /elevation_prior offset_east 1.5`
      (metres; also `offset_north`).
- [ ] Send a short route (10 m) from http://localhost:8080. Try **Stop** while it walks.
- [ ] **Link loss:** during a route in an open area, close the web map program. The robot should
      stop within about 5 s, and stay stopped when you start it again, until you press Go.
- [ ] Check `top` on the Jetson with everything running. The new nodes were never timed there.

## 5. Camera detector and tasks

- [ ] `ros2 topic echo --once /vision/info` shows `"camera": true`, `"backend": "tensorrt"` and
      the frames per second. It logs the model and backend when it starts.
- [ ] Press **Camera** on the web map and hold a bottle, mallet, hammer and a printed marker in
      front of the robot. Boxes should appear on the picture.
- [ ] Put a marker and an object 3 m from the camera (measure it). `ros2 topic echo
      /vision/detections` should give `range` about 3. Try an object at 6 m too: past 4 m it is
      placed from the ground (`"source": "ground"`), which is rougher.
- [ ] **GPS point** task to a point 10 m away. Measure how far from the point the robot stops
      (GPS on a phone is not good enough; use a tape from a surveyed mark if you have one).
- [ ] **Object** task: hide an object 5 m from a GPS point, radius 10 m. Watch the spiral on the
      map; it should leave the spiral, walk to the object and stop about 1.5 m from it.
- [ ] Same with a marker, and a second marker with another ID on the way (must be ignored).
- [ ] Check `top` / `tegrastats` with the detector running. If Nav2 or RTAB-Map slow down, lower
      the detector's `rate` (10 per second now).
- [ ] URC wants an LED that shows the robot's state (from memory: red autonomous, blue teleop,
      flashing green at the target; check the rules). Nothing drives one yet.

## Options

- `route_link_timeout:=0` lets the robot finish a route without the laptop. While the link is
  down, neither Stop nor the joystick reaches it, so have someone beside it.
- `steep_slope:=30.0 lethal_slope:=35.0` are the slope limits (degrees).

## Good to know

- RTK corrections come through the laptop. Without it the position slowly gets worse.
- The RTK base surveys itself in, so terrain and typed coordinates can be 1-2 m off, differently
  after each setup.
- Water looks flat to the terrain prior. Buildings and trees are not in it.
- The GPU sometimes doesn't start at boot (`nvidia-smi`: "No devices were found"; `sudo dmesg |
  grep nvgpu`: "ACR bootstrap failed"). Then there's no TensorRT and no ZED. Shut down, unplug for
  10 s, start again.
