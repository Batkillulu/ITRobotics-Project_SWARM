# One detected ArUco marker

int32 id

# Marker centre on the screen, in pixels
# pixel_x = column (0 = left edge), pixel_y = row (0 = top edge)
float32 pixel_x
float32 pixel_y

# Marker pose relative to the camera (camera optical frame, metres)
#   position.x : right (+) / left (-)
#   position.y : down (+)  / up (-)
#   position.z : forward, away from the camera
#   orientation: marker rotation as a quaternion
geometry_msgs/Pose pose

# Straight-line distance from camera to marker centre (metres)
float32 distance
