# Where an object was last seen during this attempt (runtime layer). One per type.
uint8 OWNERSHIP_UNKNOWN=0
uint8 OWNERSHIP_AT_LOCATION=1
uint8 OWNERSHIP_HELD_BY_PERSON=2
uint8 OWNERSHIP_HELD_BY_ROBOT=3

string type_id
uint8 ownership
string owner_id                      # location, person or arm, depending on ownership
geometry_msgs/PoseStamped nav_pose    # not kept yet, nor the next two
geometry_msgs/PoseStamped grasp_pose
string resting_on
builtin_interfaces/Time stamp
float32 confidence                    # not kept yet
