# Local ENU receiver solution. Stamp is acquisition time, before transport delay.
std_msgs/Header header
uint8 NO_FIX=0
uint8 RTK_FLOAT=1
uint8 RTK_FIXED=2
uint8 status
# Ignore position and variance if status is NO_FIX.
geometry_msgs/Point position
float64[3] variance_m2
# Set by the simulator after the estimator's innovation check.
bool fused
