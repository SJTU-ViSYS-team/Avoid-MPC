# Identified diagonal coefficients in header.frame_id (fixed ENU world frame).
# tau is a response RATE, not a time constant. Both arrays have units 1/s.
std_msgs/Header header
float64[3] tau
float64[3] drag
bool[3] valid_axes
float64 position_rmse
float64 velocity_rmse
