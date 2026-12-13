# Draft sample relative to LocalTrajectory.header.stamp, starting at zero.
builtin_interfaces/Duration time_from_start
# Body origin in the trajectory frame. SI units m, m/s and m/s².
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 acceleration
# Yaw from +X toward +Y about +Z, in rad and rad/s.
float64 yaw
float64 yaw_rate
