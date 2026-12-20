# One object seen by DetectObjects: the standard 3D detection plus what it lacks.
vision_msgs/Detection3D detection    # header in the map frame; type_id and score in
                                     # results; center and oriented size in bbox
string category
vision_msgs/BoundingBox2D box
sensor_msgs/Image mask               # empty unless requested
diagnostic_msgs/KeyValue[] attributes
string resting_on                    # type_id of the object below if stacked; empty if not
