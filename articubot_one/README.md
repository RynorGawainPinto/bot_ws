## Robot Package Template

This is a GitHub template. You can make your own copy by clicking the green "Use this template" button.

It is recommended that you keep the repo/package name the same, but if you do change it, ensure you do a "Find all" using your IDE (or the built-in GitHub IDE by hitting the `.` key) and rename all instances of `my_bot` to whatever your project's name is.

Note that each directory currently has at least one file in it to ensure that git tracks the files (and, consequently, that a fresh clone has direcctories present for CMake to find). These example files can be removed if required (and the directories can be removed if `CMakeLists.txt` is adjusted accordingly).

## Physical mapping on ROS 2 Jazzy

The Raspberry Pi runs the hardware drivers because the drive controller and
RPLIDAR are connected to it. The Ubuntu desktop runs SLAM, RViz, and keyboard
teleop. Both machines should run ROS 2 Jazzy, be on the same Wi-Fi network, and
use the same `ROS_DOMAIN_ID`.

```bash
export ROS_DOMAIN_ID=23
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export ROS_LOCALHOST_ONLY=0
```

Apply the updated workspace on **both** machines (for example, pull it from
GitHub on the Pi, or copy it there). Install the ROS dependencies and build
`articubot_one` on each machine:

```bash
cd ~/bot_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select articubot_one
source install/setup.bash
```

On the Pi, identify the two serial devices and start the robot drivers. Replace
the example device names with the matching `/dev/serial/by-id/` entries; they
must be different devices:

```bash
ls -l /dev/serial/by-id/
ros2 launch articubot_one robot_hardware.launch.py \
  base_serial_port:=/dev/serial/by-id/DRIVE_CONTROLLER_DEVICE \
  lidar_serial_port:=/dev/serial/by-id/LIDAR_DEVICE
```

The physical hardware launch uses
`config/my_controllers_hardware.yaml`, which swaps the controller's left/right
wheel-joint associations to compensate for the reversed wheel-side response
observed on this robot. Gazebo continues to use `config/my_controllers.yaml`.

On the Ubuntu desktop, start SLAM and RViz. After SLAM reaches its active
lifecycle state, this launch opens keyboard teleop in a separate GNOME Terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/bot_ws/install/setup.bash
ros2 launch articubot_one physical_mapping.launch.py
```

Use only the keyboard terminal opened by this launch; do not run a second
`teleop_twist_keyboard` node.

Use `i` to move forward, `,` to reverse, `j`/`l` to turn, and `k` to stop.
The RViz top-down camera is fixed at the `map` origin rather than following the
robot. Start slowly in a clear area. To disable the automatically opened
keyboard terminal, pass `start_keyboard_teleop:=false`. Save the finished map
from another sourced desktop terminal:

```bash
mkdir -p ~/bot_ws/maps
ros2 run nav2_map_server map_saver_cli -f ~/bot_ws/maps/room
```

These are Ubuntu ROS workspace and launch/configuration changes; no Arduino or
robot-controller firmware changes are made, so flashing the robot is not
required.