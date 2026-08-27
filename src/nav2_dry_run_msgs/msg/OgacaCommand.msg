std_msgs/Header header

# WAITING, ACTIVE, STOPPED, STALE, INVALID_ACKERMANN
string state

# True only while a fresh Nav2 Twist command exists and it is meaningful.
bool has_command

# True when the command is compatible with the Ackermann vehicle model.
bool ackermann_valid

# İLERİ, GERİ, DUR
string direction

# Absolute vehicle speed.
float64 speed_mps

# SOLA, SAĞA, DÜZ
string steering_direction

# Signed equivalent bicycle-model steering angle.
# Positive = left, negative = right.
float64 steering_angle_deg

# SOLA, SAĞA, DÜZ
string yaw_direction

# Signed yaw rate. Positive = left yaw, negative = right yaw.
float64 yaw_rate_deg_s

# Absolute turn radius. Straight motion uses +inf.
float64 turn_radius_m

# Original Nav2 command values, preserved for debugging.
float64 linear_x_mps
float64 angular_z_radps

# Same human-readable information printed by nav2_command_reporter.
string summary
