# A complete Nav2 global path converted to WGS84 GPS points.
# This message is published only after the source /plan has remained
# materially unchanged for the configured stability interval.

std_msgs/Header header

# Increments only when a materially different stable route is published.
uint32 route_id

# Original Nav2 Path frame, normally "map".
string source_frame

# Total 2D length of the source Nav2 path in metres.
float64 total_length_m

# WGS84 points in the same order as the original Nav2 path.
sensor_msgs/NavSatFix[] points
