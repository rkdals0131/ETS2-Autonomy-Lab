# Where the planner wants the truck to stop on the followed lane, at the planner's 10 Hz on
# /ets2/planning/stop (only while at least one of the planner's stop kinds is on: signals:=true,
# barriers:=true, destination_stop:=true, yields:=true or stop_signs:=true). The stop is the nearest
# stop line among the enabled kinds that want a stop: a traffic light, a closed barrier, the end of the
# GPS route, a junction where the truck gives way to other traffic, a stop sign.
# drive_speed places a stationary virtual lead so that the front bumper stops its stop_margin_m
# before s; a message with s NaN cancels the stop. A stop stays in force in drive_speed until a
# newer message cancels it.
std_msgs/Header header
# The map provider's path the stop is on (the lane file's path_id); drive_speed ignores a stop
# for another path than the one it follows.
uint64 path_id
# The stop line's arc length on that path (the provider's s, as the lane file's events), m;
# NaN: no stop.
float64 s
# Why: 0 none, 1 traffic light, 2 barrier (toll gate, level crossing), 3 destination, 4 yield (a
# junction: the planner gives way to crossing or merging traffic; the stop line is the junction's
# stop line, else where the path enters it), 5 stop sign (planner stop_signs:=true: the full stop at
# a junction with a stop sign, at the same place as the yield's; the yield then decides on going).
uint8 REASON_NONE=0
uint8 REASON_TRAFFIC_LIGHT=1
uint8 REASON_BARRIER=2
uint8 REASON_DESTINATION=3
uint8 REASON_YIELD=4
uint8 REASON_STOP_SIGN=5
uint8 reason
# The traffic light's or the barrier's key (SemaphoreState's prefab_uid and number); for a yield the
# junction's prefab uid and number 0; 0 for the destination and when none.
uint64 prefab_uid
uint32 number
# The same stop on the map provider's other lane files (the lanes beside the followed one, which
# drive_speed follows after a lane change until the provider restarts the main path): their
# path_id and the stop line's arc length on each, index for index; empty without a stop or
# without a match there. A traffic light, barrier or junction on another lane file is the same stop
# when it has the same prefab_uid and its stop line is the nearest of that prefab's to this one's, within
# the planner's side_match_m (its semaphore number may differ). For the destination it is the
# point of each lane file beside nearest to the goal. drive_speed uses the entry, of path_id/s and
# these, whose path is the one it follows.
uint64[] other_path_id
float64[] other_s
