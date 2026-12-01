# The SDK truck, trailer and controls configurations, as the relay publishes them on
# /ets2/vehicle/configuration: latched, once when the relay starts and again whenever one of them
# changes (a trailer connected or disconnected, another trailer, the shifter type). Truck positions
# are in base_link (x forward, y left, z up), like /ets2/sensors/config's wheels.
std_msgs/Header header              # frame_id base_link; stamp: paused simulation time of the state
uint64 truck_generation             # the core's count of truck configurations
uint64 configs_revision             # the core's count of the other configurations (0 before core 0.68.0)
string truck_id                     # SDK truck id
string truck_brand
string truck_name
# SDK controls shifter.type: arcade, automatic, manual or hshifter; empty when unknown. It decides
# which gear presses (DriveCommand) the game honours.
string shifter_type
bool hook_available
float64[3] hook_base_m              # fifth wheel (SDK truck hook.position) in base_link; NaN when not given
float64[3] cabin_base_m             # cabin joint (SDK cabin.position) in base_link; NaN when not given
# Wheel surface names by SDK substance index (SDK substances configuration), for
# WheelState.substance; empty when the game sent none.
string[] substances
# Trailer configurations that have attributes, by index (the SDK sends empty ones for trailers that
# are not there).
TrailerConfiguration[] trailers
