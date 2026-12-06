# ENU/FLU. header.frame_id must be world.
# header.stamp is the time of the setpoint on the producer's ROS clock.
std_msgs/Header header
geometry_msgs/Point position
# Linear velocity in m/s and acceleration in m/s².
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 acceleration
# Heading in radians and heading rate in rad/s.
float32 yaw
float32 yaw_rate
# Duration in seconds after header.stamp. Zero requests the configured consumer timeout.
float32 valid_until_s
string constraints_json
