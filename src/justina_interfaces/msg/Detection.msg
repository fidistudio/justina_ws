# One object seen by DetectObjects.
string type_id
string category
float32 score
geometry_msgs/PoseStamped pose       # center, in the map frame
geometry_msgs/Vector3 size           # oriented 3D box
vision_msgs/BoundingBox2D box
sensor_msgs/Image mask               # empty unless requested
diagnostic_msgs/KeyValue[] attributes
string resting_on                    # type_id of the object below if stacked; empty if not
