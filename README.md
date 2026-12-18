# robocar-ros2

```bash
git clone --recursive https://github.com/clemencecoco/robocar-ros2.git
```

What I learned in UC San Diego ECE/MAE 148 (autonomous 1/10-scale cars, Summer
2025), plus one extension of our team's final project: a single priority
arbiter that lets the stop-sign, color and LiDAR behaviors run together.

## Contents

| Path | What it is |
|---|---|
| [`docs/course-notes.md`](docs/course-notes.md) | The car, hardware e-stop, DonkeyCar behavioral cloning, PID tuning, ROS 2 with ucsd_robocar_hub2, sim-to-real lessons |
| [`docs/final-project.md`](docs/final-project.md) | Team 4's "Autonomous Batmobile": features, demo videos, the per-feature arbiters we shipped |
| [`docs/hub2-walkthrough.md`](docs/hub2-walkthrough.md) | The framework files our car ran on: VESC driver, LiDAR and camera launch, lane detection + PID, launch configs |
| [`final_project_batmobile/`](final_project_batmobile) | Team 4's ROS 2 package: stop-sign, color and LiDAR detectors, constant speed, per-feature arbiters |
| [`third_party/`](third_party) | ucsd_robocar_hub2 packages (actuator, sensor, basics, lane detection, nav, control) as pinned git submodules |
| [`unified_arbiter/`](unified_arbiter) | ROS 2 (ament_python) package: one arbiter for all features, with tests |
| [`scripts/scenario.py`](scripts/scenario.py) | Replays a scripted detector timeline through the arbiter and plots the output |

## The unified arbiter

In the final project, each feature had its own arbiter choosing between
`/constant_cmd` and one detector, so only one feature could run at a time.
`unified_arbiter` keeps the team's three override rules and hold times, and puts
them in one priority order:

| Priority | Source | Rule (from the team's arbiter) | Hold |
|---|---|---|---|
| 1 | base watchdog | No `/constant_cmd` for 0.5 s: stop (new) | — |
| 2 | `/stop_cmd` | Publish zero | 3.0 s |
| 3 | `/lidar_cmd` | Use the avoidance command as is | 0.2 s |
| 4 | `/color_cmd` | Use the color speed, keep base steering | 2.0 s |
| 5 | `/constant_cmd` | Base command | — |

New on the output side: speed and turn-rate clamps, and an acceleration limit
that applies only when speeding up, so braking and stops are never delayed.

![Arbiter output on a scripted scenario](docs/img/scenario.png)

*Scripted scenario, not robot data: message rates and values copy the team's
detector nodes. Blue tape slows the car, an obstacle triggers a 2.5 s LiDAR
turn, then a stop sign holds the car for 3 s.*

The selection logic (`unified_arbiter/core.py`) has no ROS imports, so it is
tested on a laptop:

```bash
cd unified_arbiter && python3 -m pytest test
```

### On the car

Put `unified_arbiter` and `final_project_batmobile` in the `src/` of the
ucsd_robocar workspace, rebuild with `build_ros2`, start the VESC and LiDAR nodes from
ucsd_robocar_hub2, then:

```bash
export ROBOFLOW_API_KEY=...   # your own key, needed for the stop-sign model
ros2 launch unified_arbiter unified.launch.py camera_feature:=stop_sign   # or color, none
```

The stop-sign and color detectors each open the OAK-D directly, and only one
process can own the camera, so the launch file runs LiDAR avoidance plus one
camera feature. Running both camera features would need one camera node that
publishes images for both detectors.

**Status:** the arbiter logic is unit tested; the combined launch has not been
run on the car.

## Credits

Final project by Team 4: Karan Humpal, Burhanuddin Mamujee, Chenhua (Avery) Wu,
Elizabeth Dam ([team repository](https://github.com/UCSD-ECEMAE-148/final-project-repository-su25-team4)).
`unified_arbiter` is my extension of the team's arbiter design. The course
framework is [ucsd_robocar_hub2](https://gitlab.com/ucsd_robocar2/ucsd_robocar_hub2)
by Dominic Nightingale and the ECE/MAE 148 staff.

## License

MIT for my own code and docs (`unified_arbiter/`, `scripts/`, `docs/`).
`final_project_batmobile/` is the team's joint work, and `third_party/` links to
the course framework under its owners' terms; neither is covered by the MIT
license.
