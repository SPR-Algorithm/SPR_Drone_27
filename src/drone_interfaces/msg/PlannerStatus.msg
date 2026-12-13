# Draft planning status. header.stamp is the status time on the ROS clock.
std_msgs/Header header
uint8 IDLE=0
uint8 PLANNING=1
uint8 READY=2
uint8 FAILED=3
uint8 state
# Associated LocalTrajectory identifier, zero when none is associated.
uint64 trajectory_id
# Diagnostic text, including the reason for a failed plan when available.
string message
