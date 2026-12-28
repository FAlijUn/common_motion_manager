# Logical input, e.g. left_hand/right_hand. Positions in metres, unit quaternion xyzw.
string name
bool pose_valid
geometry_msgs/Pose pose
uint8 INACTIVE=0
uint8 TRACKING=1
# Persistent state, repeated in every snapshot; not a one-shot button event.
uint8 mode
# Increments on every mode transition so a dropped transition still reanchors.
uint64 reference_id
# Analog trigger: 0=open, 1=closed. Invalid/missing input holds the gripper.
bool gripper_valid
float64 gripper_trigger
