# Usage
This package is intended for manual control of the robot. Manual control, in this case, is performed using the robocup-software stack, and it is intended to test that the software stack, communication of motion and manipulator commands, and message delivery over the radio work as intended, or to debug issues. It will only work with physical robots under the manual control mode.

This node is invoked by running the command below inside of the terminal:

```
make run-manual
```

This spins up this node, which listens on the following topic for commands from an SDL controller or the keyboard:

```
joystick/joy/robot_<robot_id>
```

To connect a joystick or keyboard to a robot, first physically connect the device. Then, you can spin up a node to send joystick commands to the robot using the following command in the CLI:

```
ros2 launch rj_joystick manual_controller.launch.py command:=<command> robot_id:=<robot_id>
```

This command will start up either keyboard_joystick_node or ROS2's own joystick node, either of which will send joystick commands to the manual_control_node.

The "command" field can either be "joystick", "keyboard", or "enumerate_devices". The command "enumerate_devices" is used to find the IDs and names of any controllers connected to the computer. If you want to connect a specific joystick, you can use the parameter **device_id** with the command **joystick**.

## Controls

The controls for this package are as follows:
- Left joystick/WASD: Move the robot
- Right joystick/Q and E: Robot heading
- Up/Down on D-Pad or inverted T keys: Increment/Decrement dribbler speed
- Left/Right on D-Pad or inverted T keys: Increment/Decrement kick power
- Left Bumper/J: Chip
- Right Trigger/K: Kick

# Package Documentation

| Package Details | Entry |
| --- | --- |
| **Package name** | rj_joystick |
| **Assigned owner(s)** | James Vogt |
| **Reviewer(s)** |  |
| **Date started revision** | 11/15/2026 |

## 1. Package Identity and Tier

| Field | Details |
| --- | --- |
| **Plain-language purpose** | This package takes in manual controls from a joystick or keyboard and uses those to control a robot active under the manual control mode. |
| **Current responsibilities** | Manual control of robot, listening for controller/keyboard commands. |
| **Out of scope** | Not intended to perform any automated control, planning, or strategy of the robot. Not responsible for final delivery of control messages; these must still be sent by the radio. |

## 2. Dependency Rules

### Dependency Summary

| Field | Details |
| --- | --- |
| **Depends on** | rj_msgs, rj_geometry, sensor_msgs |
| **Depended on by** | None |


## 3. Operational Expectations

| Field | Details |
| --- | --- |
| **Failure behavior** | If sensor messages are not sent, robot should stay dormant. All inputs are cleared if one second passes with no new messages from the joystick/joy/robot_N topic for robot N. |
| **Recovery behavior** | If messages start to be sent to this node, it will begin sending control commands again. Other failures will require a restart of the system. |
| **Configuration** | keyboard_joystick_node relies on launch/manual_controller.launch.py and config/keyboard_params.yaml. |

## 4. Testing

### Test Coverage and Runtime Quality

| Field | Details |
| --- | --- |
| **Unit testing** | All testing performed manually. Tested for build, ran under manual control with both controller and keyboard messages sent to it, observed outputs on topics for motion and manipulator setpoints. |
| **Coverage gaps** | Not tested on physical robots except to confirm that movement and kick work, as the robots currently do not appear to spin up their dribblers or chip. |
| **Observed outliers** | None in testing. |
