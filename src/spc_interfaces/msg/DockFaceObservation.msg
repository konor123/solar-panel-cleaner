# Source exposure time and optical frame. Coordinates refer to raw image pixels.
std_msgs/Header header
bool detected
uint32 image_width
uint32 image_height
# Top-left corner and extent; geometry fields are zero when detected is false.
uint32 x
uint32 y
uint32 width
uint32 height
float32[2] left_contact_px
float32[2] right_contact_px
