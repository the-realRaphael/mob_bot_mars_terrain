# mob_bot — ROS 2 Jazzy + Gazebo Harmonic

This package is adapted from the supplied `mob_bot-main.zip` for **ROS 2 Jazzy and Gazebo Harmonic (Gazebo Sim)**. It keeps the supplied two-wheel differential-drive chassis, caster, LiDAR and depth camera. The old Gazebo Classic ROS plugins and Classic launch/spawn workflow have been removed from the active simulation path.

## 1. Install dependencies (Ubuntu 24.04 / ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  liburdfdom-tools
```

## 2. Put the package in your workspace and build

```bash
mkdir -p ~/ros/dev_ws/src
# Extract/copy this `mob_bot` directory into ~/ros/dev_ws/src/mob_bot
cd ~/ros/dev_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select mob_bot
source install/setup.bash
```

If your workspace is not `~/ros/dev_ws`, use your actual workspace path.

## 3. Validate the robot description

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros/dev_ws
ros2 run xacro xacro src/mob_bot/description/robot.urdf.xacro -o /tmp/mob_bot.urdf
check_urdf /tmp/mob_bot.urdf
```

## 4. Run in the included Harmonic test world

```bash
source ~/ros/dev_ws/install/setup.bash
ros2 launch mob_bot launch_sim.launch.py
```

The launch starts Gazebo Harmonic, `robot_state_publisher`, the ROS-Gazebo bridge, and spawns the robot. The included test world is `worlds/empty.sdf`.

## 5. Run in the existing Jezero terrain

Pass the **absolute path** to the SDF world you already generated. Example (change this path to the actual location on your computer):

```bash
ros2 launch mob_bot launch_sim.launch.py \
  world:=/home/$USER/jezero_hirise_512m/jezero_world.sdf \
  x:=0.0 y:=0.0 z:=0.06
```

The launch file does not modify or copy your Jezero terrain. It loads that world as-is and inserts the robot at the requested coordinates. Choose `x` and `y` that lie over valid terrain, and adjust `z` if the terrain elevation at that location is not near zero. For a terrain whose SDF uses a model URI, make sure the corresponding model/resource paths are available to Gazebo (for example via `GZ_SIM_RESOURCE_PATH`).

## 6. Drive the robot

In a new terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros/dev_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

The bridge forwards ROS `/cmd_vel` to Gazebo `/cmd_vel`. Use the keyboard instructions printed by teleop. Check topics with:

```bash
ros2 topic list
ros2 topic echo /odom
ros2 topic echo /scan
```

## 7. Sensors and bridge topics

- LiDAR: ROS `/scan` (`sensor_msgs/msg/LaserScan`), 10 Hz, 360 samples, 0.3–12 m.
- Depth camera: Gazebo `/camera` sensor; bridged image/depth/point cloud topics are configured as `/camera/image`, `/camera/depth_image`, and `/camera/points`.
- Velocity command: ROS `/cmd_vel` to Gazebo `/cmd_vel`.
- Odometry: ROS `/odom`.
- Gazebo clock: bridged to ROS `/clock`.

Exact sensor topic names can vary slightly with Gazebo Sim releases and sensor defaults. Confirm them with `gz topic -l` if a sensor topic does not appear; then adjust the bridge argument in `launch/launch_sim.launch.py` to match the Gazebo topic shown.

## Important notes / known limits

1. This is a **differential-drive** robot (left and right driven wheels plus a caster), as requested. It is not a skid-steer four/six-wheel rover.
2. The supplied chassis and wheels are a small educational model (wheel radius 0.05 m, wheel separation 0.35 m). They have not been resized for a full-scale Mars rover.
3. The Gazebo Sim DiffDrive system provides the wheel actuation and odometry. The bridge also attempts to bridge its TF output. Verify `ros2 run tf2_ros tf2_echo odom base_link` before starting SLAM/Nav2; if the TF topic name differs in your installed Gazebo version, inspect `gz topic -l` and update the bridge.
4. The included `slam.launch.py` and `navigation.launch.py` are legacy examples and may need tuning for the Jezero terrain, map, TF tree, and sensor frames before use. First verify spawn, `/cmd_vel`, `/odom`, `/scan`, and TF.
5. The robot model has no suspension and its contact/friction parameters are generic. Rough terrain performance will depend on the terrain collision mesh, physics settings, and wheel contact parameters.
