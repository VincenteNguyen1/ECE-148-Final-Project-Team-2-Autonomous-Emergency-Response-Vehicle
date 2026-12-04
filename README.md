# ECE-148 ROS 2 workspace

This workspace separates the vehicle behavior into ROS 2 packages and keeps
Donkeycar as the VESC and drive-loop owner.

## Node flow

```text
VAST MQTT ping -> ece148_vast_ping -> /ping/goal
GPS NMEA TCP   -> ece148_gps_bridge -> /gps/fix -> gps_course_node -> /gps/heading
                                         -> ping_navigation_node -> /navigation/drive_command
OAK-D Lite RGB + aligned depth -> person_detection_node -> /person/observation
OAK RGB image topic -> MediaPipe gesture_inference_node -> /gesture/detections
                                                   -> gesture_processor_node
                                      Victory -> /approach/request -> approach_controller_node
                                      Closed_Fist -> OPEN_BANDAID
                                      Open_Palm   -> OPEN_OTHER
                                      Thumb_Up    -> CLOSE_BOTH
Victory hand center -> matched/tracked person box + OAK depth -> /person/observation
approach_controller_node -> /approach/ready -> gesture_processor_node
gesture_processor_node -> /compartment/command -> mega_servo_node -> USB serial -> Mega 2560 -> servos
approach_controller_node -> /approach/drive_command
navigation + approach -> drive_arbiter_node -> /donkeycar/drive_command
Donkeycar ROS 2 part -> existing Donkeycar steering/throttle -> VESC
```

The ROS 2 nodes exchange typed messages. GPS ping navigation publishes drive commands
to the arbiter. A stable MediaPipe Victory (peace sign) locks the approach controller
ahead of GPS navigation. The OAK camera reports the sign hand location; the approach
detector associates that location with a person box and reads that person's distance
from stereo depth. After the hand is associated with a person, the person detector tracks that box
without requiring the sign to remain visible. If the tracked person is lost, the
approach controller holds zero throttle while retaining control priority over GPS.

At the default 1.0 m stop distance, the approach controller latches a ready state and
holds the car stopped while the compartment gestures are processed. Closed_Fist opens
compartment 1, Open_Palm opens compartment 2, and Thumb_Up closes both. Publish true to /approach/reset only when it is safe to release the approach lock.
Hide the Victory sign before resetting so the car does not immediately reacquire it.
GPS navigation may resume after reset. Example:
~~~bash
ros2 topic pub --once /approach/reset std_msgs/msg/Bool "{data: true}"
~~~

## MediaPipe hand-gesture model

gesture_inference_node runs the included MediaPipe Gesture Recognizer model on sampled OAK-D Lite
RGB frames. The model file is included at src/ece148_vision/models/gesture_recognizer.task and
installed with the ROS package, so no separate weights path is needed. It publishes the detected
MediaPipe category name and confidence to /gesture/detections.

The default gesture processor mapping is case-insensitive and requires five consecutive detections
at or above 0.80 confidence:

- Victory (the peace sign) locks onto the signing person and starts approach.
- Closed_Fist opens compartment 1 and closes compartment 2.
- Open_Palm closes compartment 1 and opens compartment 2.
- Thumb_Up closes both compartments.

This is MediaPipe's built-in gesture model, not an ASL alphabet model. Other gestures do not
trigger actions. Compartment commands are blocked until /approach/ready becomes true. For a
stationary servo-only test, set require_approach_ready:=false on gesture_processor_node. To adjust
the score, stability count, or mapping, pass min_confidence, stable_detections, or gesture_map_json.

Install MediaPipe into the same Python environment used by ROS 2 on the Pi:

~~~bash
python3 -m pip install mediapipe
~~~

The MediaPipe inference node limits processing to 5 FPS by default and publishes an empty,
zero-confidence observation when no gesture is recognized or inference fails, clearing the
processor's stability window rather than reusing an old detection.

Run the node with the bundled model:

~~~bash
ros2 run ece148_vision gesture_inference_node
~~~

You can override model_path if you replace the model file. The camera, MediaPipe runtime, and
gesture model still need a live-device check on the Pi.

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

The person detector uses OpenCV's built-in HOG pedestrian detector, not a detector
trained for your scene. It selects a person box containing the current Victory hand
center (with a configurable margin), then uses aligned OAK stereo depth. If no fresh
Victory hand can be matched to a person, the approach controller holds at zero throttle.
This is short-term bounding-box tracking, not robust identity recognition; test with one
signaling person in view and avoid crossing people. HOG confidence is a ranking score,
not a calibrated probability.

The approach controller has `allow_motion:=false` by default. It also requires
fresh person detections and publishes zero throttle when the person is lost or
the stop distance is reached. Leave motion disabled until the selected gestures,
camera alignment, depth, steering sign, and Donkeycar throttle direction have
been checked with the wheels raised and then at very low speed in a clear,
supervised test area.

## Arduino Mega 2560 servo bridge

The PlatformIO firmware in MEGA256 R3 Camera Test Code V2/ targets megaatmega2560, uses the
Arduino Servo library, and listens at 115200 baud. It accepts one servo command per line:
servoId,angle followed by a newline. For example, 1,150 opens servo 1. Successful commands
receive an OK:S1=150 style reply.

mega_servo_node subscribes to /compartment/command and converts actions into two checked
serial commands. It defaults to /dev/ttyACM0; change serial_port if the Mega appears under a
different device name. The default wiring uses Mega pins 18 and 19. Servo open/closed angles are
ROS parameters (servo1_open_angle, servo1_closed_angle, servo2_open_angle,
servo2_closed_angle) so they can be calibrated without editing firmware.

Compile and upload the Mega firmware from that folder with PlatformIO:

~~~bash
pio run -e megaatmega2560
pio run -e megaatmega2560 -t upload
~~~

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
rosdep install --from-paths src --ignore-src -r -y
python3 -m pip install mediapipe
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
OAK-D pipeline, bundled MediaPipe model, GPS receiver, and Donkeycar/VESC path still
need verification on the Raspberry Pi before vehicle testing.

Run the input nodes and controllers in separate terminals:

```bash
ros2 run ece148_gps_bridge ntrip_gps_node
ros2 run ece148_vast_ping vast_ping_node
ros2 run ece148_navigation gps_course_node
ros2 run ece148_navigation ping_navigation_node
ros2 run ece148_vision oak_image_node
ros2 run ece148_vision gesture_inference_node
ros2 run ece148_approach person_detection_node
ros2 run ece148_compartment gesture_processor_node
ros2 run ece148_compartment mega_servo_node --ros-args -p serial_port:=/dev/ttyACM0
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
ros2 topic echo /approach/ready
ros2 topic echo /compartment/command
```

Ping goals from the supplied page are untrusted. The navigation node rejects
goals over 50 m by default and motion is disabled by default. Set its
`allow_motion` parameter only after validating the bounds and drive calibration.
