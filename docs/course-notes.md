# ECE/MAE 148 course notes

My notes from UC San Diego ECE/MAE 148 (Summer 2025). Written in my own words; the course's setup guides belong to the
instructors and are not copied here. The framework itself is
[ucsd_robocar_hub2](https://gitlab.com/ucsd_robocar2/ucsd_robocar_hub2).

## 1. The car

| Part | Job |
|---|---|
| NVIDIA Jetson Nano | Onboard computer (JetPack 4.6, Ubuntu 18 host; ROS 2 runs in Docker) |
| VESC | Motor controller for the drive motor; its PWM (servo) output also drives the steering servo |
| PCA9685 | I2C PWM board, used for the throttle/steering channels on the ESC setup |
| Wireless relay e-stop | Cuts the actuator signals in hardware |
| OAK-D Lite | RGB/depth camera with an onboard accelerator |
| LD06 LiDAR | 2D laser scan for obstacles |
| GPS (PointOne) | Used for the DonkeyCar GPS path-following laps |

**Why a hardware e-stop.** The PWM board has a disable pin. A wireless relay
drives that pin directly, so the car stops even if the Jetson, the OS or a ROS
node hangs. The design question the course asks is which relay contact
(normally open or normally closed) makes the *failure* case safe: losing power
or signal should leave the car disabled. A red/blue LED shows disabled/enabled.

## 2. DonkeyCar: behavioral cloning

1. Drive the car (simulator first, then the real track) with a game controller;
   DonkeyCar records camera frames with the steering and throttle at each frame
   into "tubs".
2. Train a CNN (`--type=linear`) that maps one image to steering and throttle.
   Training ran on the UCSD GPU cluster; tubs are copied over with `rsync`.
3. Copy the model back to the Jetson and let it drive.

Lessons:
- The model can only copy what it saw. With `AUTO_RECORD_ON_THROTTLE = True`,
  letting go of the throttle in corners means corners are never recorded, and
  the model fails exactly there.
- Transfer training (`--transfer`) adjusts an existing model with new data
  instead of starting over.
GPS laps used a different approach: record a path by driving it once, then a
PID controller steers on the cross-track error to that path (next section).

## 3. PID on cross-track error

Steering = P·e + D·(change in e) + I·(sum of e), where e is the cross-track error.

Tuning order from the course:
1. Set D and I to zero. Raise P until the car follows a straight line but weaves.
2. Add D until the weaving stops, then check overshoot on a tight turn.
3. Add I only if a steady offset remains (for example uneven wheels); it ends up
   much smaller than P and D.
4. Start slow, change one gain at a time, write down what worked, and only then
   raise the speed and retune.

Longer look-ahead smooths the path but flattens curves (understeer).

## 4. ROS 2 with ucsd_robocar_hub2

- Runs in the `djnighti/ucsd_robocar` Docker image (ROS 2 Foxy on Ubuntu 20).
- `ucsd_robocar_nav2_pkg` is the entry point. `car_config.yaml` lists the
  hardware on the car; `node_config.yaml` turns nodes on and off; one launch
  file then starts everything.
- Lane detection: OpenCV finds the lane markers, computes the cross-track error,
  and a PID node turns it into steering. Color and lane thresholds are
  calibrated per track and per lighting, then the workspace is rebuilt
  (`build_ros2`) so the new values are used.
- Your own package: `ros2 pkg create --build-type ament_python ...`, add it to
  `node_pkg_locations_ucsd.yaml` and `node_config.yaml`, rebuild.
- `vesc_twist_node` turns a `geometry_msgs/Twist` on `/cmd_vel` into motor and
  servo commands. Anything that publishes `/cmd_vel` can drive the car, which
  is why our final project needed an arbiter.

## 5. What carried over from sim to the real car

- Color and lane thresholds depend on the lighting; recalibrate on the track,
  on the day.
- Power problems look like software problems. Our Jetson and DC-DC converter had
  to be replaced before anything else would work reliably.
- Tune slowly, one parameter at a time, with a hardware e-stop in your hand.
