# Forward position controller test

The unchanged RSI launch uses this package's `controller_config_dir` to load a standard
`ForwardCommandController` under the name `joint_trajectory_controller`. Despite that name,
there is no trajectory controller in this setup.

The launch and lifecycle commands are in [`../commands.txt`](../commands.txt). The controller
configuration targets the unprefixed six-axis `kr6_r700_2`. For other joint names, edit a copy of
the configuration directory and pass it using `controller_config_dir`. The configuration files
for the other controllers are copies of the driver's defaults.

After activation, publish `std_msgs/msg/Float64MultiArray` to
`/joint_trajectory_controller/commands`, with one position in radians per configured joint, in
order. Use the current commanded position as the starting point and provide a safe, smooth command
sequence. This controller does not interpolate trajectories or offer the FollowJointTrajectory
action. Check the robot and safety setup before sending commands.
