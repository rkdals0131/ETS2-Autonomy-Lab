# One trailer in TrailerState: the SDK channels of trailer.N in one SDK frame. NaN where the SDK
# gave no value this frame.
uint8 index                         # N of trailer.N
bool connected_available
bool connected                      # SDK trailer.N.connected
# SDK trailer.N.world.placement, published whether or not the trailer is connected (whether the
# value means anything while it is not connected is to be checked in game).
bool pose_available
float64[3] position_m               # world (x east, y north, z up), the trailer's SDK origin
float64[4] orientation_xyzw         # world from the trailer frame (x forward, y left, z up)
float64 yaw_rad                     # world yaw as /ets2/ground_truth/trailer/pose (2*pi*heading + pi/2)
# In the trailer frame (x forward, y left, z up); first trailer only (the core reads these only for
# trailer.0).
float64[3] velocity_mps
float64[3] angular_velocity_radps
float64[3] acceleration_mps2
float64[3] angular_acceleration_radps2
float64 cargo_damage                # 0..1
float64 wear_body                   # 0 new .. 1; a jump means damage
float64 wear_chassis
float64 wear_wheels
