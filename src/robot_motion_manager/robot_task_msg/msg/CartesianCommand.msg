# One atomic sample for both arms and their grippers. Stamp must be current ROS time.
std_msgs/Header header
# One ID per publisher run; sequence increases strictly. Restart the task for a new ID.
string session_id
uint64 sequence
CartesianTarget[] targets
