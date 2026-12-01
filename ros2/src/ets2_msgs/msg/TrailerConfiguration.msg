# One SDK trailer configuration (trailer.N) in VehicleConfiguration. Positions are in the trailer's
# SDK model frame turned to ROS axes (x forward, y left, z up), with the origin at the trailer's
# SDK placement (TrailerStatus position_m), in metres.
uint8 index                     # N of trailer.N
string id                       # SDK id
string brand_id
string brand
string name
string cargo_accessory_id
string body_type                # first trailer only (SDK)
string chain_type               # first trailer only (SDK): single, double, b_double, ...
string license_plate
string license_plate_country_id
bool hook_available
float64[3] hook_position_m      # the kingpin (SDK hook.position); NaN when not given
# Wheels by SDK index (the order of TrailerStatus wheel channels).
float64[] wheel_x_m
float64[] wheel_y_m
float64[] wheel_z_m
float64[] wheel_radius_m        # NaN when not given
bool[] wheel_steerable
bool[] wheel_simulated
bool[] wheel_powered
bool[] wheel_liftable
