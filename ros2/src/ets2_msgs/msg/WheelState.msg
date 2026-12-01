# Wheel indices and radii come from the current truck SDK configuration.
std_msgs/Header header
uint32[] index
float64[] angular_velocity_radps
float64[] steering_angle_rad
float64[] radius_m
bool[] on_ground
# Same order (relay with ets2_msgs 0.7.0; the core already reads these SDK channels):
# vertical displacement of the wheel from its axis (SDK truck.wheel.suspension.deflection, m), the
# surface under it (SDK truck.wheel.substance: index into VehicleConfiguration.substances) and its
# lift (SDK truck.wheel.lift, 0 down .. 1 lifted). NaN or 0xFFFFFFFF where the SDK gave no value.
float64[] suspension_deflection_m
uint32[] substance
float64[] lift
