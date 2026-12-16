# Forward position controller test

This package loads a standard `ForwardCommandController` alongside the unchanged RSI driver.
The driver still loads its joint trajectory controller, but it must remain inactive while the
forward controller is used.

The launch and lifecycle commands are in [`../commands.txt`](../commands.txt). The controller
configuration targets the unprefixed six-axis `kr6_r700_2`; for other joint names, pass a matching
parameter file using `forward_controller_config`.

After activation, publish `std_msgs/msg/Float64MultiArray` to
`/forward_position_controller/commands`, with one position in radians per configured joint, in
order. Use the current commanded position as the starting point and provide a safe, smooth command
sequence. This controller does not interpolate trajectories or offer the FollowJointTrajectory
action. Check the robot and safety setup before sending commands.
