# Draft local reference. Frame odom, stamp = start time on the ROS clock.
std_msgs/Header header
uint64 trajectory_id
# EstimatorStatus.reset_counter for the odometry used to plan this segment.
uint32 estimator_reset_counter
# Absolute expiry on the same clock as header.stamp.
builtin_interfaces/Time valid_until
# Ordered by strictly increasing time_from_start.
TrajectoryPoint[] points
