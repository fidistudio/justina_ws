# Result shared by every manipulation Action.
uint8 SUCCEEDED=0
uint8 NO_IK=1          # target out of reach
uint8 PLAN_FAILED=2
uint8 GRASP_FAILED=3   # gripper closed empty or the object slipped
uint8 ARM_BUSY=4
uint8 COLLISION=5
uint8 TIMEOUT=6
uint8 PREEMPTED=7
uint8 NOT_FOLDED=8     # it did the job, but something is in the way of folding the arm

uint8 code
string arm_used
string message
