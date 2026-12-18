# The ucsd_robocar_hub2 code our car ran on

The course framework's packages are linked under [`third_party/`](../third_party)
as git submodules, pinned to the commits we used. Clone with
`git clone --recursive` (or run `git submodule update --init`) to get them.
They are the course staff's code (no license is declared upstream), so they
are linked here, not copied.

## How a command reaches the wheels

```
LD06 LiDAR ──/scan──────────────┐
OAK-D Lite ──camera image───────┤   our detectors (final_project_batmobile)
                                 ▼
             /stop_cmd, /color_cmd, /lidar_cmd  +  /constant_cmd
                                 ▼
                     arbiter  ──/cmd_vel (Twist)──▶  vesc_twist_node  ──▶  VESC: motor RPM + steering servo
```

## The files that matter

| Package | File | What it does |
|---|---|---|
| `ucsd_robocar_actuator2_pkg` | `ucsd_robocar_actuator2_pkg/vesc_twist_node.py` | Subscribes to `/cmd_vel`. Maps `angular.z` in [-1, 1] to a servo position in [0, 1] plus the straight-steering offset, and `linear.x` in [-1, 1] to motor RPM scaled by the max RPM and throttle limits, then sends both to the VESC |
| | `config/vesc_twsit_calibration.yaml` | Per-car calibration: max RPM, throttle limits, steering limits and polarity |
| `ucsd_robocar_sensor2_pkg` | `launch/lidar_ld06.launch.py` | Starts the LD06 driver, publishing `sensor_msgs/LaserScan` on `/scan` |
| | `launch/camera_oakd.launch.py` | Starts the OAK-D camera driver |
| `ucsd_robocar_basics2_pkg` | `ucsd_robocar_basics2_pkg/sub_lidar_node.py` | Minimal `/scan` subscriber that finds the ranges at the front/left/right angles: the starting point for our LiDAR node |
| | `ucsd_robocar_basics2_pkg/sub_camera_node.py` | Minimal camera subscriber, the same idea for images |
| `ucsd_robocar_lane_detection2_pkg` | `ucsd_robocar_lane_detection2_pkg/lane_detection_node.py` | OpenCV: masks the lane color, finds the line contours and their centroids, and publishes the normalized offset from the image center on `/centroid` |
| | `ucsd_robocar_lane_detection2_pkg/lane_guidance_node.py` | PID on that offset gives steering (`Kp/Ki/Kd_steering`); throttle drops linearly as the error grows. Publishes `/cmd_vel` |
| | `ucsd_robocar_lane_detection2_pkg/calibration_node.py` | OpenCV trackbars for the HSV / grayscale mask, blur, erosion/dilation and line-width filters, used to calibrate lane detection for the track and lighting (`config/ros_racer_calibration.yaml`) |
| `ucsd_robocar_nav2_pkg` | `config/car_config.yaml` | 0/1 switches for the hardware on the car (LiDAR model, camera, VESC, GPS) |
| | `config/node_config.yaml` | 0/1 switches for which algorithm nodes to start |
| | `launch/all_nodes.launch.py` | Reads both configs and launches everything that is switched on |
| `ucsd_robocar_control2_pkg` | `ucsd_robocar_control2_pkg/pid_gps_node.py`, `lqr_node.py`, `mpc_node.py`, ... | PID, LQR, LQG and MPC controller nodes for path following |

## How our package plugs in

1. Put `final_project_batmobile` (and `unified_arbiter`) in `src/` next to the
   hub2 packages and rebuild with `build_ros2`.
2. In `car_config.yaml`, switch on the VESC and the LD06; start them with
   `all_nodes.launch.py`. That brings up `/scan` and `vesc_twist_node`.
3. Launch our nodes. They only publish `geometry_msgs/Twist`, so
   `vesc_twist_node` drives the car without any change to the framework.

Our camera nodes open the OAK-D through DepthAI / Roboflow themselves instead
of using the framework's camera driver, which is why only one camera feature
can run at a time.
