## 1. Install prerequisites (once)

```bash
sudo apt update
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher \
                    ros-jazzy-rviz2 ros-jazzy-teleop-twist-keyboard python3-numpy python3-colcon-common-extensions
```

## 2. Build

```bash
source /opt/ros/jazzy/setup.bash
cd amr_ws_jazzy                      # the folder containing this README
colcon build --symlink-install
source install/setup.bash      # do this in EVERY new terminal
```

## 3. Run the missions (one at a time – close the previous Gazebo first)

```bash
# Task 1A
ros2 launch amr_navigation mission_a_waypoints.launch.py

# Task 1B
ros2 launch amr_navigation mission_b_branching.launch.py

# Task 1C
ros2 launch amr_navigation mission_c_coverage.launch.py
```


The mission starts automatically ~3 s after the sensors publish. Watch progress with
```bash
ros2 topic echo /mission_status
```
The first Gazebo start can take 20-60 s (it is normal for the window to be black briefly).

## 4 Manually drive the robot.

Manual driving: 
`ros2 launch amr_gazebo simulation.launch.py world:=arena.world` 

then

`ros2 run teleop_twist_keyboard teleop_twist_keyboard`.

