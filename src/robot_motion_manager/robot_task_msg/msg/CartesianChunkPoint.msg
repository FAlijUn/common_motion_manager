# Offset from point zero of this window. Starts at zero and increases strictly.
builtin_interfaces/Duration time_from_start
# One absolute pose per target, in CartesianChunk.target_names order.
geometry_msgs/Pose[] poses
# Total jaw openings in metres in the same order. Empty leaves all grippers unchanged.
float64[] gripper_openings
