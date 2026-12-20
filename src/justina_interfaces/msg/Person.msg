# One person seen by PerceivePeople.
uint8 POSTURE_UNKNOWN=0
uint8 POSTURE_STANDING=1
uint8 POSTURE_SITTING=2
uint8 POSTURE_LYING=3

uint8 GESTURE_NONE=0
uint8 GESTURE_WAVING=1
uint8 GESTURE_RAISING_LEFT_ARM=2
uint8 GESTURE_RAISING_RIGHT_ARM=3
uint8 GESTURE_POINTING_LEFT=4
uint8 GESTURE_POINTING_RIGHT=5

uint32 track_id                      # stable while the person is in view
geometry_msgs/PoseStamped pose       # torso, in the map frame
geometry_msgs/Point head             # so Gaze can look at the face
Keypoint3D[] keypoints               # 17 body keypoints
uint8 posture
uint8 gesture
string person_id                     # knowledge base id if recognized; empty if not
float32 id_score
diagnostic_msgs/KeyValue[] attributes  # clothes, color, glasses; only when requested
