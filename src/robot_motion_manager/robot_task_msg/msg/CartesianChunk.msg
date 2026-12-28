# Planned ROS time of points[0] and common pose reference frame.
std_msgs/Header header
# Increases per window within one publisher run.
uint64 sequence
# Parallel arrays. Each unique target name maps to the tip frame at the same index.
string[] target_names
string[] tip_frames
# Nonempty window. Each target time is header.stamp + point.time_from_start.
CartesianChunkPoint[] points
