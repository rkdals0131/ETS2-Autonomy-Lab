# Internal traffic actor observation at SDK frame_end; independent of camera visibility.
# World ENU coordinates, dimensions in metres, speed in metres/second, yaw radians.
std_msgs/Header header
uint64 sdk_frame
bool available
string error
uint64[] id
float64[] x
float64[] y
float64[] yaw
float64[] speed_mps
float64[] length_m
float64[] width_m
# Box centre height and box height (m). NaN from a core before 0.47.1, which did not report
# them; consumers then treat the actor as on the truck's level.
float64[] z
float64[] height_m
# From core 0.65.0 (docs/34). Each AI trailer is an entry of its own in the same arrays (its id
# its actor address, its own box and speed). Older cores: these arrays are empty. Core 0.65.0
# publishes at most the 256 entries nearest to the truck (a vehicle and its trailers together);
# error says how many farther ones were left out.
# Acceleration along the heading (m/s^2) from the actor's physics; NaN when unknown.
float64[] accel_mps2
# 0 for a vehicle; for a trailer the id of the vehicle or trailer in front of it.
uint64[] towed_by
# Vehicle name (e.g. traffic.daf.2021.xg_6x2, at most 63 characters); "" for a trailer or unknown.
string[] model
# Vehicle type name (e.g. truck_semi; may be ""); "trailer" for a trailer.
string[] kind
