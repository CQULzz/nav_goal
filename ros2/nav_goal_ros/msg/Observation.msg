# One synchronized measurement. Header is always in map, at sensor time.
uint8 VERSION=1
uint8 NONE=0
uint8 FORWARD=1
uint8 REVERSE=2
std_msgs/Header header
uint8 schema_version 1
uint64 frame_seq
# Vehicle center and fixed goal in map, metres and radians.
geometry_msgs/Pose2D pose
geometry_msgs/Pose2D goal
# Last engaged travel gear reported by the observer.
uint8 gear
# Independently choose body (forward, left) or map (east, north).
bool body_coordinates
bool body_headings
DirectionalCell[] cells
