# One 2D LiDAR scan plus the sender's pose AT SCAN TIME, on /swarm/<drone_id>/scan.
# Receivers ray-trace it into their own map with the same code they use for their own scans.
# Only level scans are sent (the sender drops scans taken while tilted).
std_msgs/Header header
string drone_id
uint32 seq
float32 x               # world pose of the sensor origin at scan time
float32 y
float32 z
float32 roll
float32 pitch
float32 yaw
float32 angle_min
float32 angle_increment
float32 range_min
float32 range_max
# Ranges in millimetres. 0 = invalid reading, 65535 = no return (free up to range_max).
uint16[] ranges_mm