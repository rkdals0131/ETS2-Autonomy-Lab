# Slowly changing vehicle and game state from the SDK channels (/ets2/vehicle/status): wear, cargo
# damage, lamps, engine and electrics, fuel range and warnings, navigation, game time and map scale.
# The relay publishes it every 100 ms of wall time, and at once when a flag or a lamp below changes,
# so a recording keeps every switch with its SDK frame. NaN, false or the stated sentinel where the
# SDK gave no value. Channels marked 0.68.0 need core 0.68.0; with an older core they stay unknown.
std_msgs/Header header              # stamp: paused simulation time
uint64 sdk_frame

# Absolute game time in minutes since 00:00 of the first game day (SDK game.time); -1 unknown.
int64 game_time_min
# Game time per real time on this part of the map (SDK local.scale, 0.68.0); NaN unknown.
float64 local_scale
# Game minutes until the next rest stop and the next mandatory break (SDK rest.stop,
# mandatory.break, 0.68.0); INT32_MIN unknown.
int32 rest_stop_min
int32 mandatory_break_min

# Wear 0 (new) .. 1 (0.68.0). A jump between two messages means damage, e.g. a collision.
float64 wear_engine
float64 wear_transmission
float64 wear_cabin
float64 wear_chassis
float64 wear_wheels
# The job's cargo damage 0..1 (SDK job.cargo.damage, 0.68.0); each trailer's is in TrailerState.
float64 job_cargo_damage

# Engine and electrics switched on (SDK truck.engine.enabled, truck.electric.enabled).
bool engine_enabled
bool electric_enabled

# Lamps as lit, not the switches. The turn signal lamps blink (on and off); the lever is in
# PowertrainState (turn_signal_left/right).
bool light_parking
bool light_low_beam
bool light_high_beam
bool light_brake
bool light_reverse
bool light_beacon                   # 0.68.0
bool light_left_turn                # SDK truck.light.lblinker, 0.68.0
bool light_right_turn               # SDK truck.light.rblinker, 0.68.0
uint8 light_aux_front               # 0 off, 1 dimmed, 2 full; 255 unknown (0.68.0)
uint8 light_aux_roof                # 0 off, 1 dimmed, 2 full; 255 unknown (0.68.0)
bool hazard_warning                 # the hazard switch (SDK truck.hazard.warning)
bool wipers
bool differential_lock
bool lift_axle_indicator            # 0.68.0
bool trailer_lift_axle_raised       # SDK truck.trailer.lift_axle, 0.68.0
bool trailer_lift_axle_indicator    # 0.68.0
bool air_pressure_warning
bool air_pressure_emergency

# Fuel and AdBlue (fuel amount and average consumption are in PowertrainState).
float64 fuel_range_km
bool fuel_warning                   # 0.68.0
bool adblue_warning                 # 0.68.0
float64 adblue_consumption_average_lpkm   # 0.68.0; NaN: the 1.62 SDK has no such channel (core 0.71.0 no longer registers it)

# Navigation as the route advisor shows it (SDK truck.navigation.*); the speed limit is
# PowertrainState.speed_limit_mps.
float64 navigation_distance_m
float64 navigation_time_s
float64 odometer_km
