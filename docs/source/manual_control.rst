Manual Controller
=================

The ``rj_joystick`` package provides manual control of physical robots using
the RoboCup software stack. It is intended to test the software stack,
communication of motion and manipulator commands, and message delivery over the
radio, or to debug issues. Manual control only works with physical robots
running in manual control mode.

Running the Manual Controller
-----------------------------

From a terminal, start the manual control node:

.. code-block:: bash

   make run-manual

This starts the node that listens for commands from an SDL controller or the
keyboard on:

.. code-block:: text

   joystick/joy/robot_<robot_id>

Physically connect the joystick or keyboard, then start a node to send its
commands to the manual control node:

.. code-block:: bash

   ros2 launch rj_joystick manual_controller.launch.py command:=<command> robot_id:=<robot_id>

This command starts either ``keyboard_joystick_node`` or ROS 2's joystick node.
Both send joystick commands to ``manual_control_node``.

The ``command`` parameter can be ``joystick``, ``keyboard``, or
``enumerate_devices``:

* ``joystick`` connects a joystick.
* ``keyboard`` connects keyboard controls.
* ``enumerate_devices`` lists the IDs and names of controllers connected to the
  computer.

To connect a specific joystick, use the ``device_id`` parameter with the
``joystick`` command.

Controls
--------

* Left joystick/WASD: Move the robot
* Right joystick/Q and E: Robot heading
* Up/Down on D-pad or inverted T keys: Increment/decrement dribbler speed
* Left/Right on D-pad or inverted T keys: Increment/decrement kick power
* Left bumper/J: Chip
* Right trigger/K: Kick
