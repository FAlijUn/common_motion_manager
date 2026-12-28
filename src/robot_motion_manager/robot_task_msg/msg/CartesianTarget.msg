# Absolute end-effector pose, expressed in CartesianCommand.header.frame_id.
# name is the MoveIt arm group. tip_frame must match the configured controlled link.
string name
string tip_frame
geometry_msgs/Pose pose
# Total jaw opening in metres; false holds the measured opening.
bool gripper_valid
float64 gripper_opening_m
# Optional posture reference for this arm, in MoveIt variable names and rad/m.
string[] reference_joint_names
float64[] reference_joint_positions
