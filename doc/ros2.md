\page bitsim_ros2_guide ROS 2

<a href="https://github.com/pockerman/bitsim_ros2">bitsim_ros2</a> connects bitsim to
<a href="https://docs.ros.org/en/jazzy/">ROS 2</a>: it runs a bitsim robot simulation as a ROS 2
simulator. The robot takes velocity commands on `cmd_vel` and publishes its odometry, its TF frames, its
sensors and the simulation's clock, so that teleop, rviz, recording with `ros2 bag` and navigation stacks
drive it as they would a robot in any other ROS simulator, without a line of bitsim code of their own.

bitsim itself never depends on ROS. bitsim_ros2 is a separate colcon package, in its own repository, that
finds an installed bitsim with `find_package(bitsim)`.

## How it works

The bridge is a robot application of bitsim's runtime, the same runtime that runs one application in the
simulation and on a board in \ref bitsim_example_sim_to_board_line_following. A
\ref bitsim::runtime::Runner "Runner" steps a \ref bitsim::runtime::SimulationClock "SimulationClock" and
calls the application at its control period and whenever a sensor has a new reading; the application is
`bitsim_ros2::DiffDriveBridge`, a \ref bitsim::runtime::RobotApp "RobotApp" for a
\ref bitsim::runtime::DiffDriveInterfaceBase "DiffDriveInterfaceBase" robot:

| Every... | The bridge |
| -------- | ---------- |
| control period (50 Hz by default) | drives the robot at the latest `cmd_vel`, or stops it when no command has come for `cmd_vel_timeout` of simulated time; publishes `odom` and the transform `odom -> base_link` from the wheel encoders' odometry |
| sensor reading, at the sensor's own rate | publishes the sensor's message |
| tick | publishes `/clock`, and handles the node's callbacks |

Every message carries the simulation's time, so nodes started with `use_sim_time:=true` follow the
simulation whether it runs at real time, faster, or as fast as it can.

## Topics and frames

| Topic | Type | From |
| ----- | ---- | ---- |
| `cmd_vel` (in) | `geometry_msgs/Twist`, or `TwistStamped` | |
| `odom` | `nav_msgs/Odometry` | the wheel encoders' odometry |
| `/tf` | `odom -> base_link` | the odometry |
| `/tf_static` | `base_link -> <sensor>_link` | the positions of the sensors in the robot file |
| `/clock` | `rosgraph_msgs/Clock` | the simulation |
| `<sensor>` | `sensor_msgs/Range` | an ultrasonic sensor, e.g. `front_sonar` |
| `<sensor>` | `sensor_msgs/Imu` | the IMU (rates and accelerations) |
| `<sensor>/image_raw` | `sensor_msgs/Image` | a downward camera, e.g. `front_camera/image_raw` |
| `<sensor>` | `std_msgs/Float32MultiArray` | any other sensor, e.g. the infrared `line_sensor` |
| `ground_truth/odom` | `nav_msgs/Odometry` | where the robot really is, in the frame `world` |

A sensor's topic is its name in the robot file in snake case (`FrontSonar` is `front_sonar`, in the frame
`front_sonar_link`), and sensor topics use the sensor data QoS. `base_link` is the centre of the axle on
the ground, as REP 105 asks, so odometry, TF and Nav2 agree on the point the robot turns about. The
sensors are those of \ref bitsim_sensors_guide, and the robot is the
\ref bitsim::rb::bitsim_chrono::CHRONO_DiffDriveRobot "CHRONO_DiffDriveRobot" of \ref bitsim_robots_guide.

## Build and run

You need ROS 2 (Jazzy), and bitsim 5.6 or later built with `ENABLE_CHRONO` and `ENABLE_OPENCV` and
installed (see \ref bitsim_install), for example in `~/bitsim-install`:

@code{.sh}
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/pockerman/bitsim_ros2.git
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_PREFIX_PATH=~/bitsim-install
source install/setup.bash

ros2 launch bitsim_ros2 sim.launch.py                       # a room with boxes, and rviz
ros2 launch bitsim_ros2 sim.launch.py world:=track.json     # a line on the floor for the camera
ros2 run teleop_twist_keyboard teleop_twist_keyboard        # drive it
@endcode

The node `bitsim_diff_drive_sim` has parameters for the robot file (`robot_file`, bitsim's own robot by
default), the world (`world_file`), the speed of the simulation (`real_time_factor`: 1 for real time, 2 for
twice as fast, 0 for as fast as possible), Chrono's step, the start pose, the control period, the command
timeout and the frame names. The repository's README lists them all.

## Worlds

A world file describes what the robot drives in: the floor's friction and picture, fixed boxes, and where
the robot starts.

@code{.json}
{
  "floor": {"friction": 0.8, "image": "track.png", "width": 5.6},
  "boxes": [{"name": "crate", "size": [0.5, 0.5, 0.4], "position": [1.5, 0.6, 0.2], "yaw": 30}],
  "start": {"x": 0.0, "y": 0.0, "yaw": 0.0}
}
@endcode

The floor's picture, `width` metres wide and centred on the origin, is what the downward camera and the
infrared line sensor see; the ultrasonic sensors hear the boxes. The package has two worlds: a 6 m by 4 m
room with a crate and a pillar, and a stadium-shaped line to follow.

## The bridge in your own program

`DiffDriveBridge` is an ordinary robot application, so a program can run it with its own world, robot and
clock, and add observers of its own, as the node does:

@code{.cpp}
// system: a Chrono system with a world; robot: a CHRONO_DiffDriveRobot added to it, loaded from robot_json
bitsim::runtime::SimulationClock clock(
    0.005,
    [&](double dt)
    {
        robot.update(dt);
        system.DoStepDynamics(dt);
    },
    1.0);   // real time

auto node = std::make_shared<rclcpp::Node>("my_simulator");
bitsim_ros2::BridgeConfig config;          // frames, control period, command timeout
bitsim_ros2::DiffDriveBridge bridge(node, bitsim_ros2::read_sensor_info(robot_json), config);

bitsim::runtime::DiffDriveRunner runner(clock, robot);
runner.add_observer(bridge.observer());    // /clock, the node's callbacks; stops on Ctrl+C
runner.run(bridge);
@endcode

## Status

This is the first version: one differential drive robot, its sensors, odometry, TF and the clock. Next are
a lidar in bitsim, published as `sensor_msgs/LaserScan` so that SLAM Toolbox and Nav2 can map and navigate
with it; a URDF of the robot generated from its robot file, for `robot_state_publisher` and rviz; and
the other way round, bitsim sensor and motor backends that read and write ROS topics, so that bitsim
applications run on any ROS robot.
