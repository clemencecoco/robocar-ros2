# Team 4 final project: Autonomous Batmobile

Team: Karan Humpal, Burhanuddin Mamujee, Chenhua (Avery) Wu, Elizabeth Dam.
Code and full write-up: [final-project-repository-su25-team4](https://github.com/UCSD-ECEMAE-148/final-project-repository-su25-team4).

## Features

| Feature | Sensor | Behavior | Demo |
|---|---|---|---|
| Stop sign | OAK-D Lite + Roboflow model | Stop for 3 s, then continue | [video](https://youtu.be/6DBiqFDt8yI) |
| Color | OAK-D Lite + OpenCV HSV masks | Green: speed up. Blue: slow down. Red: stop | [video](https://youtu.be/pb56wiNUj_I) |
| Obstacle avoidance | LD06 LiDAR | Turn away from the nearest return in a ±15° window inside 2 m; turn rate grows as the obstacle gets closer; hold the turn 2.5 s | [video](https://youtu.be/g9mnh_GOr-M) |

## Architecture we shipped

Each feature ran on its own, with its own arbiter:

```
constant_speed ──/constant_cmd──┐
                                 ├─ cmd_arbiter_<feature> ──/cmd_vel──> vesc_twist_node
<feature>_detector ──/<feature>_cmd┘
```

| Arbiter | Override rule |
|---|---|
| `cmd_arbiter.py` (stop sign) | Any `/stop_cmd` message: publish zero for 3.0 s |
| `cmd_arbiter_color.py` | Use `/color_cmd` speed for 2.0 s, keep the base steering |
| `cmd_arbiter_lidar.py` | Use `/lidar_cmd` as is while its last message is under 0.2 s old |

Running all three at once was on our "if we had another week" list. That is
what [`unified_arbiter`](../unified_arbiter) in this repo does.
