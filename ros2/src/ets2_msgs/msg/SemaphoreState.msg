# Traffic lights and barriers near the truck, read from the game's memory at the SDK frame end
# (core 0.65.0, docs/34). header, sdk_frame, available, error mean what they mean in
# TrafficState: error names items or fields that were dropped, also while available.
# At most the 64 nearest to the truck (schema traffic_semaphores.publish_limit), nearest first;
# fewer when the state slot is full (error says so).
std_msgs/Header header
uint64 sdk_frame
bool available
string error
# The key to the map: the prefab's uid and the semaphore's number in it (the entry's own number,
# not its position in the game's array). A semaphore found without a prefab has prefab_uid 0.
uint64[] prefab_uid
uint32[] number
# The second word of the game's 16-byte semaphore entry, raw (lights: 3 or 4 seen; meaning unchecked).
uint32[] type_raw
# 1 traffic light, 2 barrier
uint8 KIND_LIGHT=1
uint8 KIND_BARRIER=2
uint8[] kind
# World ENU like TrafficState (m), yaw of the actor's forward axis (rad).
float64[] x
float64[] y
float64[] z
float64[] yaw
# The game's value. Lights: 0 off, 1 amber (to red), 2 red, 4 amber (to green), 8 green,
# 32 sleep (night amber flashing). Barriers: 0 closing, 1 closed, 2 opening, 3 open, 4 unknown.
uint32[] state
# Lights: seconds left in the current state (0 while asleep). Barriers: NaN.
float64[] time_remaining_s
# Lights: the signal plan (s): green, amber, red, amber after red, the cycle and this light's
# offset in it. Barriers, or a value that failed its check: NaN.
float64[] green_s
float64[] amber_s
float64[] red_s
float64[] red_amber_s
float64[] cycle_s
float64[] offset_s
# Lights: the sleep window in minutes of the day (from, to). Barriers or unknown: -1.
int32[] sleep_from_min
int32[] sleep_to_min
