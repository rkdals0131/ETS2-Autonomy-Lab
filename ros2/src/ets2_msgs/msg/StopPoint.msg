# Where the planner wants the truck to stop on the followed lane, at the planner's 10 Hz on
# /ets2/planning/stop (only with the planner's signals:=true). drive_speed places a stationary
# virtual lead so that the front bumper stops its stop_margin_m before s; a message with s NaN
# cancels the stop. A stop stays in force in drive_speed until a newer message cancels it.
std_msgs/Header header
# The map provider's path the stop is on (the lane file's path_id); drive_speed ignores a stop
# for another path than the one it follows.
uint64 path_id
# The stop line's arc length on that path (the provider's s, as the lane file's events), m;
# NaN: no stop.
float64 s
# Why: 0 none, 1 traffic light.
uint8 REASON_NONE=0
uint8 REASON_TRAFFIC_LIGHT=1
uint8 reason
# The traffic light (SemaphoreState's key), 0 when none.
uint64 prefab_uid
uint32 number
# The same stop on the map provider's other lane files (the lanes beside the followed one, which
# drive_speed follows after a lane change until the provider restarts the main path): their
# path_id and the stop line's arc length on each, index for index; empty without a stop or
# without a matching light there. A light on another lane file is the same stop when it has the
# same prefab_uid and its stop line is the nearest of that prefab's lights to this one's, within
# the planner's side_match_m (its semaphore number may differ). drive_speed uses the entry, of
# path_id/s and these, whose path is the one it follows.
uint64[] other_path_id
float64[] other_s
