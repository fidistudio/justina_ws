# State of one arm, part of /manipulation/status.
string name            # left_arm, right_arm
bool busy              # a Goal is using this arm
string holding         # type_id of the object in the gripper; empty if none
