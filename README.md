# Autonomous Maze Navigation with ROS 2, Gazebo & SLAM

A simulated mobile robot that autonomously navigates a custom-built maze using LiDAR-based obstacle avoidance, while building a live occupancy map of its surroundings using SLAM.

Built with **ROS 2 Jazzy**, **Gazebo Harmonic**, and **slam_toolbox**, running a TurtleBot3 Burger through a maze environment I designed from scratch.

---

## Demo

**Obstacle avoidance in the custom maze:**

![Gazebo demo](docs/gazebo-demo.gif)

**Live SLAM map generation (RViz2):**

![SLAM map](docs/rviz-map.png)

---

## What it does

- A custom Gazebo world (`maze_world.world`) with a branching corridor layout and a marked target zone, built by hand in SDF
- A ROS 2 node (`obstacle_avoider`) that subscribes to LiDAR scan data and publishes velocity commands, driving the robot forward and turning away from walls in real time
- `slam_toolbox` running alongside the robot, using the same LiDAR data to build a 2D occupancy grid map of the maze as the robot explores — visualized live in RViz2

---

## Tech stack

| Component | Tool |
|---|---|
| Robotics middleware | ROS 2 Jazzy |
| Simulation | Gazebo Harmonic (`gz sim`) |
| Robot platform | TurtleBot3 Burger |
| Mapping | slam_toolbox |
| Visualization | RViz2 |
| Language | Python (rclpy) |
| Environment | WSL2 (Ubuntu 24.04) on Windows 11 |

---

## How the obstacle avoider works

The `obstacle_avoider` node is a straightforward reactive controller:

1. Subscribes to `/scan` (LiDAR)
2. On every scan, checks the minimum distance in a ~30° cone directly in front of the robot
3. If something is closer than the obstacle threshold, it stops moving forward and turns
4. Otherwise, it drives forward at a steady speed

```python
def scan_callback(self, msg):
    front_ranges = msg.ranges[-15:] + msg.ranges[:15]
    front_ranges = [r for r in front_ranges if r > 0.0]

    cmd = TwistStamped()
    if front_ranges and min(front_ranges) < self.obstacle_distance:
        cmd.twist.angular.z = self.angular_speed   # turn
    else:
        cmd.twist.linear.x = self.linear_speed      # go straight

    self.publisher.publish(cmd)
```

No pathfinding, no map awareness — purely reactive. That's intentional: it's the simplest layer of the stack, with SLAM providing the mapping/localization layer on top.

---

## How the SLAM mapping works

Running alongside the obstacle avoider, `slam_toolbox` builds a 2D occupancy grid map of the maze in real time, using the same `/scan` data the avoider uses to navigate.

- Each LiDAR scan is matched against the map built so far to estimate how far the robot has actually moved (correcting for wheel odometry drift)
- New scan data is fused into the map, marking cells as free space, occupied (wall), or still unknown
- The result is published on `/map` as a `nav_msgs/OccupancyGrid`, and broadcast as a live `map → odom → base_link` transform chain so the robot's estimated position stays anchored to the map as it explores

This is what separates the project from pure obstacle avoidance: the robot isn't just reacting to what's directly in front of it, it's simultaneously building a spatial record of everywhere it's been — the same core capability real autonomous robots (vacuum cleaners, warehouse robots, delivery robots) rely on before any goal-directed navigation is possible.

Visualized live in RViz2 by adding a **Map** display subscribed to `/map`, with **Fixed Frame** set to `map` — the occupancy grid fills in progressively as the robot covers more of the maze.

---

## Debugging notes

Getting the custom maze world fully working surfaced three separate, non-obvious bugs. Documenting them here because they were the most instructive part of the project:

**1. `Twist` vs `TwistStamped` message mismatch**
The `ros_gz_bridge` in this ROS 2 Jazzy + Gazebo Harmonic combination expects `geometry_msgs/msg/TwistStamped` on `/cmd_vel`, not the plain `Twist` type used in most older tutorials. Publishing the wrong type caused visibly broken behavior (the robot moved, but incorrectly) with no obvious error message pointing to the cause.

**2. Missing `GZ_SIM_RESOURCE_PATH`**
When spawning the robot manually (outside the official launch file), Gazebo could not locate the robot's visual mesh files. The robot was fully present in the physics engine — correct position, working odometry, all links and joints intact — but never rendered. Confirmed via `ros2 topic echo /odom` and `gz model --list` before finding the fix: exporting `GZ_SIM_RESOURCE_PATH` to point at the TurtleBot3 model directory.

**3. Missing Gazebo system plugins in the custom world file**
A hand-written `.world` file doesn't automatically include Gazebo's Sensors, Physics, Scene Broadcaster, and User Commands system plugins the way the official example worlds do. Without the Sensors plugin specifically, the LiDAR sensor never activated — `/scan` published nothing, silently, with the rest of the pipeline (odometry, TF) working normally. Fixed by explicitly declaring the required `<plugin>` tags in the world file.

**4. Missing `robot_state_publisher`**
SLAM depends on the static transform tree between `base_link` and the sensor frames (like `base_scan`) to correctly interpret LiDAR readings. Spawning the robot manually skipped this node entirely, causing `slam_toolbox` to repeatedly log "jump back in time" TF errors and never publish a `map` frame. Fixed by starting `robot_state_publisher` with the robot's URDF explicitly.

---

## Project structure

```
ros2_ws/
├── src/
│   └── obstacle_avoider/
│       ├── obstacle_avoider/
│       │   └── avoider_node.py
│       ├── launch/
│       ├── package.xml
│       └── setup.py
└── worlds/
    └── maze_world.world
```

---

## Running it yourself

Requires ROS 2 Jazzy and Gazebo Harmonic installed (tested on Ubuntu 24.04 / WSL2).

**1. Launch the maze:**
```bash
export TURTLEBOT3_MODEL=burger
export GZ_SIM_RESOURCE_PATH=/opt/ros/jazzy/share/turtlebot3_gazebo/models:$GZ_SIM_RESOURCE_PATH
gz sim -r worlds/maze_world.world
```

**2. Spawn the robot and start the ROS↔Gazebo bridge:**
```bash
gz service -s /world/default/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'sdf_filename: "/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf", name: "burger", pose: {position: {x: -2.5, y: -2.5, z: 0.1}}'

ros2 run ros_gz_bridge parameter_bridge \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
  /cmd_vel@geometry_msgs/msg/TwistStamped]gz.msgs.Twist \
  /odom@nav_msgs/msg/Odometry[gz.msgs.Odometry \
  /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
  /tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V \
  /imu@sensor_msgs/msg/Imu[gz.msgs.IMU
```

**3. Start the robot state publisher:**
```bash
ros2 run robot_state_publisher robot_state_publisher --ros-args \
  -p robot_description:="$(xacro /opt/ros/jazzy/share/turtlebot3_description/urdf/turtlebot3_burger.urdf namespace:=)" \
  -p use_sim_time:=true
```

**4. Run the obstacle avoider:**
```bash
colcon build --packages-select obstacle_avoider
source install/setup.bash
ros2 run obstacle_avoider avoider_node
```

**5. (Optional) Run SLAM and visualize in RViz2:**
```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
ros2 run rviz2 rviz2
```
In RViz2: set **Fixed Frame** to `map`, then add a **Map** display on the `/map` topic.

---

## Author

**Syed Subhan Hassan** — [github.com/subhanhassancodes](https://github.com/subhanhassancodes)
