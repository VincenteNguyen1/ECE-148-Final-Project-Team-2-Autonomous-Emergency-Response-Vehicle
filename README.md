# ECE-148 ROS 2 workspace

This workspace separates the vehicle behavior into ROS 2 packages and keeps
Donkeycar as the VESC and drive-loop owner.

## Node flow

```text
VAST MQTT ping -> ece148_vast_ping -> /ping/goal
GPS NMEA TCP   -> ece148_gps_bridge -> /gps/fix -> gps_course_node -> /gps/heading
                                         -> ping_navigation_node -> /navigation/drive_command
OAK-D Lite RGB + aligned depth -> person_detection_node -> /person/observation
OAK RGB image topic -> YOLO gesture_inference_node -> /gesture/detections
                                               -> gesture_processor_node
                                      A -> /approach/request
                                      B -> /compartment/command: OPEN_BANDAID
                                      C -> /compartment/command: OPEN_OTHER
approach_controller_node -> /approach/drive_command
navigation + approach -> drive_arbiter_node -> /donkeycar/drive_command
Donkeycar ROS 2 part -> existing Donkeycar steering/throttle -> VESC
```

`ece148_interfaces` defines the messages shared by the nodes. The ping
navigation node converts a geographic destination to a local east/north target,
uses course estimated from successive GPS fixes, and publishes slow Donkeycar
steering/throttle requests. The A gesture enables the person-approach controller,
which uses an upright-person detector and aligned stereo depth to steer toward
the largest detected person and stop at the configured distance. The B/C gesture
actions are routed as separate commands; the ESP32 and servo receiver is deferred
until those parts are available.

## YOLO hand-gesture model

`gesture_inference_node` uses Ultralytics YOLO on sampled OAK-D Lite RGB frames.
It supports YOLO classification weights and YOLO detection weights; with a
detection model it selects the highest-confidence detected class. The trained
class names must be `A`, `B`, and `C` (case-insensitive) to use the existing
gesture processor mapping. Other labels are ignored by that processor.

No weights are included yet, so the node stays idle until `model_path` points to
the trained `.pt` file. Train or prepare the model on the Windows laptop or other
training computer, then copy the weights to the Pi. Ultralytics and its runtime
dependencies need to be installed in the Pi's ROS Python environment before
inference can run; this workspace does not install them automatically. The node
limits inference to 5 FPS by default and publishes an empty, zero-confidence
observation when no class is detected so the gesture processor clears its
stability window instead of reusing an old detection.

When the model file is ready, run:

```bash
ros2 run ece148_vision gesture_inference_node --ros-args \
  -p model_path:=/path/to/your/gesture_model.pt \
  -p confidence_threshold:=0.80 -p max_fps:=5.0
```

The gesture processor requires five consecutive confident predictions by
default before it emits an action. A maps to approach, B to the Bandaid
compartment, and C to the second compartment. Vehicle approach and GPS motion
remain disabled by their existing safety defaults until separately enabled and
calibrated.

While a confident A remains visible, the gesture processor refreshes the
approach request. The approach controller disarms if that heartbeat stops
(0.75 seconds by default), including when the camera or inference node stops.

## Camera and person approach

`oak_image_node` publishes `/oak/rgb/image_raw` and aligned stereo depth on
`/oak/stereo/depth`. It uses the DepthAI color camera and stereo nodes. The
camera in your link is the OAK-D Lite (RVC2) with the IMX214 RGB sensor; the
current node streams a 640x480 preview and 400P stereo input, so it is already
using the right camera family. The shop lists auto-focus and fixed-focus RGB
variants; neither requires a different ROS topic or model interface. Luxonis
also lists a BMI270 six-axis IMU on the OAK-D Lite, though early Kickstarter
units may not include it. This node does not publish IMU data yet, so the
existing perception/navigation code currently uses only RGB and depth.

The person detector currently uses OpenCV's built-in HOG pedestrian detector,
not a trained detector specific to your scene. Its confidence value is a
ranking score, not a calibrated probability.

The approach controller has `allow_motion:=false` by default. It also requires
fresh person detections and publishes zero throttle when the person is lost or
the stop distance is reached. Leave motion disabled until the selected signs,
camera alignment, depth, steering sign, and Donkeycar throttle direction have
been checked with the wheels raised and then at very low speed in a clear,
supervised test area.

## GPS serial ownership

This workspace does not include the separate `GPSCAR/` Donkeycar project or
the `ntrip-example/` client/configuration files. In the local setup, Donkeycar
or the Point One NTRIP client owns the antenna's USB serial device and the NTRIP
client can forward the received stream over TCP. Only one process can own that
serial receiver at a time. The ROS GPS bridge reads the NTRIP client's TCP
stream at `127.0.0.1:5000` by default and publishes `/gps/fix`; configure one
serial owner before launching both systems. The ROS GPS bridge alone does not
feed Donkeycar's old `add_gps` pipeline.

If your separate Donkeycar checkout uses `CAMERA_TYPE = "MOCK"`, keep its
camera separate while `oak_image_node` owns the OAK-D Lite, or update the
Donkeycar camera configuration only if you intentionally consolidate camera
ownership.

Do not commit NTRIP credentials, `.env` files, or local machine settings. The
workspace `.gitignore` excludes the known local config paths; review `git
status` before pushing to make sure no credentials or personal data are staged.

## Donkeycar drive bridge

Copy `donkeycar_integration/ros2_drive_override.py` beside `GPSCAR/manage.py`.
In `manage.py`, import the part:

```python
from ros2_drive_override import Ros2DriveOverride
```

Then add it immediately after the existing `DriveMode` part and before
`add_drivetrain(V, cfg)`:

```python
ros2_drive_override = Ros2DriveOverride(timeout_sec=0.5)
V.add(
    ros2_drive_override,
    inputs=["steering", "throttle"],
    outputs=["steering", "throttle"],
)
```

With no enabled ROS command, normal Donkeycar control passes through. When a
fresh `/donkeycar/drive_command` is enabled, it overrides Donkeycar's steering
and throttle. If that command goes stale, the bridge holds zero throttle until
the ROS controller explicitly disables its mode. The ROS 2 Python environment
and generated `ece148_interfaces` package must also be importable by the
Donkeycar Python environment.

## Build and run

From a sourced ROS 2 environment on the Pi:

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

## Software checks

Run the hardware-independent parsing, coordinate-math, and GPS-course freshness
checks from the workspace root:

```bash
python3 -m unittest discover -s test -v
```

These checks do not replace `colcon build` or testing with ROS 2 installed. The
OAK-D pipeline, GPS receiver, trained YOLO model, and Donkeycar/VESC path still
need verification on the Raspberry Pi before vehicle testing.

Run the input nodes and controllers in separate terminals:

```bash
ros2 run ece148_gps_bridge ntrip_gps_node
ros2 run ece148_vast_ping vast_ping_node
ros2 run ece148_navigation gps_course_node
ros2 run ece148_navigation ping_navigation_node
ros2 run ece148_vision oak_image_node
ros2 run ece148_vision gesture_inference_node --ros-args -p model_path:=/path/to/gesture_model.pt
ros2 run ece148_approach person_detection_node
ros2 run ece148_compartment gesture_processor_node
ros2 run ece148_approach approach_controller_node
ros2 run ece148_control drive_arbiter_node
```

Check ROS output without enabling movement:

```bash
ros2 topic echo /gps/fix
ros2 topic echo /ping/goal
ros2 topic echo /gesture/detections
ros2 topic echo /navigation/status
ros2 topic echo /approach/status
ros2 topic echo /compartment/command
```

Ping goals from the supplied page are untrusted. The navigation node rejects
goals over 50 m by default and motion is disabled by default. Set its
`allow_motion` parameter only after validating the bounds and drive calibration.
