# Debug only. Echo the input timestamp and sequence even on rejection.
uint8 VERSION=1
uint8 REJECTED=0
uint8 STOP=1
uint8 MOVE=2
uint8 REACHED=3
uint8 HOLD=0
uint8 FORWARD=1
uint8 REVERSE=2
uint8 PIVOT=3
std_msgs/Header header
uint8 schema_version 1
uint64 frame_seq
uint64 map_version
uint8 status
string reason
bool risky
uint8 action
# Gears follow Observation. A pivot preserves the last travel gear.
uint8 gear_in
uint8 gear_out
bool gear_changed
# Nonnegative travel length in either gear, signed change in body yaw.
float64 length_m
float64 delta_yaw_rad
# Only MOVE has samples. Both endpoints included in execution order in map.
geometry_msgs/Pose2D[] samples
