# Design of Autonomous System Project

A ROS 2 and Gazebo simulation of a robot performing two driving tasks.

## Requirements
- Ubuntu 26.04
- ROS 2 Lyrical
- Gazebo with `ros_gz_sim` and `ros_gz_bridge`

## Build
```bash
git clone https://github.com/ahmedtawfik34/Design-of-Autonomous-System-project-.git ~/ahmed_ws
cd ~/ahmed_ws
source /opt/ros/lyrical/setup.bash
colcon build
source install/setup.bash
```

## Run
Task 1:
```bash
ros2 launch ahmed_sim sim.launch.py world:=task1
```

Task 2:
```bash
ros2 launch ahmed_sim sim.launch.py world:=task2 speed:=1.0
```

### Launch options
| Option | Default | Meaning |
|---|---|---|
| `world` | `task1` | Which task world to load |
| `drive` | `true` | Start the controller |
| `speed` | `0.4` | Cruise speed (m/s) |
| `start_y` | `0.0` | Start offset from lane centre (m, left +) |
| `start_yaw` | `0.0` | Start rotation (rad, left +) |

## Automated tests
Each entry is: `world speed [start_y start_yaw]`
```bash
bash scripts/run_tests.sh "task1 0.4" "task2 1.0"
```
Logs are saved in `results/`.

## Folders
- `src/ahmed_sim/`: ROS 2 package (nodes, launch file, config, models, worlds)
- `matlab/`: MATLAB and Simulink files
- `scripts/`: test script
- `results/`: test logs
