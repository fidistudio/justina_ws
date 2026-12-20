# Where an object was seen during this attempt (runtime layer).
uint8 OWNERSHIP_UNKNOWN=0
uint8 OWNERSHIP_AT_LOCATION=1
uint8 OWNERSHIP_HELD_BY_PERSON=2
uint8 OWNERSHIP_HELD_BY_ROBOT=3

string type_id
uint8 ownership
string owner_id                      # location, person or arm, depending on ownership
geometry_msgs/PoseStamped nav_pose
geometry_msgs/PoseStamped grasp_pose
string resting_on
builtin_interfaces/Time stamp
float32 confidence
