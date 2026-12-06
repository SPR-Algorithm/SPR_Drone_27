# Draft VIO status. header.stamp is the producer's status time on the ROS clock.
std_msgs/Header header
uint8 UNINITIALIZED=0
uint8 INITIALIZING=1
uint8 OK=2
uint8 DEGRADED=3
uint8 LOST=4
# Availability of the estimate, using the constants above.
uint8 state
# Source and mode identifiers are pending agreement with the publishing module.
uint8 source
uint8 mode
uint32 feature_count
uint32 msckf_features
uint32 slam_features
# The residual definition, units and unavailable-value convention are still open.
float32 residual_rms
# Seconds. The producer's clock pair and sign convention are still open.
float32 time_offset_s
# Milliseconds. The measurement endpoints are still open.
float32 latency_ms
# Signals estimator resets/reinitializations. Counter behavior across restarts is still open.
uint32 reset_counter
bool xy_valid
bool z_valid
bool v_xy_valid
bool dead_reckoning
string message
