# State of one arm, part of /manipulation/status.
string name            # left_arm, right_arm
bool busy              # a Goal is using this arm
string holding         # type_id of the object in the gripper; empty if none
geometry_msgs/PoseStamped holding_pose  # center of its box, in the frame of the gripper
geometry_msgs/Vector3 holding_size      # m, of its box
