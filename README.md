# rov_motor_sim

Simulates the motor controller of a 6-thruster underwater vehicle.

    cmd_vel -> mixer -> target RPM -> motor model -> telemetry

## Build and run
Copy this folder into `~/ros2_ws/src/`, source your ROS 2 installation, then:

    cd ~/ros2_ws
    rosdep install --from-paths src --ignore-src -y
    colcon build --packages-select rov_motor_sim
    source install/setup.bash
    ros2 launch rov_motor_sim motor_sim.launch.py

In a second (sourced) terminal, send a command at 10 Hz:

    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"

In a third:

    ros2 topic echo /motor/rpm

Stop the publisher and the RPM decays to zero after the 0.5 s timeout.

## Topics
| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | in |
| `/motor/target_rpm` | `std_msgs/Float64MultiArray` | out |
| `/motor/rpm` | `std_msgs/Float64MultiArray` | out |
| `/motor/state` | `sensor_msgs/JointState` (velocity in rad/s) | out |
| `/motor/failsafe` | `std_msgs/Bool` | out |

Array order: front_left, front_right, rear_left, rear_right, vertical_left, vertical_right.

## Design
- Inputs used: linear x/y/z, angular x (roll) and z (yaw). Pitch is not
  controllable with this layout and is ignored.
- Positive RPM on a horizontal thruster gives forward thrust; on a vertical
  one, upward thrust. Propeller handedness is not modelled.
- Motor: first-order lag, acceleration limit, deadband, saturation.
- Saturated commands are scaled as a group to keep the motion direction.
- Parameters are in `config/params.yaml` and are read at startup.

## Limitations
The velocity-to-RPM mapping is linear and open-loop with assumed constants.
There are no hydrodynamics, current/voltage limits or closed-loop control.

## Tests
    python3 -m pytest test

## Results
Forward command (front-left thruster, data[0]):
![Forward response](docs/forward_response.png)

Vertical command (left vertical thruster, data[4]):
![Vertical response](docs/vertical_response.png)
