# Source image exposure (ROS time) and camera frame.
std_msgs/Header header
string calibration_id
# Coordinates are measured from the first rectified pixel centre, along columns and rows.
bool x_valid
bool y_valid
float64 phase_x_m
float64 phase_y_m
float64[] seams_x_m
float64[] seams_y_m
float32 valid_roi_fraction
# Signed observed-minus-target displacement at the ROI midpoint and line tilt.
bool lane_valid
float64 lane_offset_m
float64 lane_angle_rad
