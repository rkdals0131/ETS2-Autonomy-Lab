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
# From core 0.69.0 (ets2_msgs 0.8.0, docs/34 AI intent): what the game has planned for an AI
# vehicle. Only the AI vehicles nearest to the truck carry it (48 at most); every other entry has
# count 0. Entry i owns the path segments [path_first[i], path_first[i] + path_count[i]) of the
# path_* arrays, the turn signal spans [blinker_first[i], blinker_first[i] + blinker_count[i])
# of the blinker_* arrays and the slots [slot_first[i], slot_first[i] + slot_count[i]) of the
# slot_* arrays. Older cores and relays: all of these arrays are empty.
uint32[] path_first
uint8[] path_count
# Metres the vehicle has travelled along its segment 0; NaN when unknown (core 0.69.0 does not
# know where to read it on 1.62.3.3).
float32[] path_progress_m
# Segments in path order, at most 8 per entry; segment 0 is the lane or prefab part the vehicle
# is on, segment k starts where segment k - 1 ends.
uint8 SEGMENT_ROAD_LANE=1
uint8 SEGMENT_PREFAB_PART=2
uint8[] path_kind
float32[] path_length_m
# Map item uid (the provider's hex uids): the prefab of a prefab part; for a road lane the smallest
# uid of the map roads the game joined into one traffic road (roads between two prefabs). 0 when
# unknown.
uint64[] path_item_uid
# Prefab part: index of the map node (the prefab item's node list in map order, as the provider's
# map_index) where the part enters / leaves the prefab item; -1 inside it. Road lane: -1.
int8[] path_node_in
int8[] path_node_out
# The uid of those map nodes; 0 when unknown (core 0.69.0 does not read them: take the node
# from the provider's map with path_item_uid and the index).
uint64[] path_node_in_uid
uint64[] path_node_out_uid
# Prefab part: first and last navigation curve of the prefab descriptor the part follows (the
# curve chain between them is the part). Road lane: -1.
int16[] path_curve_first
int16[] path_curve_last
# Turn signal spans on the segments (the map curves' Blinker): side and metres along the path
# from the start of segment 0; end NaN: open. At most 4 per entry.
uint8 BLINKER_LEFT=1
uint8 BLINKER_RIGHT=2
uint32[] blinker_first
uint8[] blinker_count
uint8[] blinker_side
float32[] blinker_start_m
float32[] blinker_end_m
# Junction conflict slots the vehicle will pass (intersection_slot rules on prefab parts): the
# segment (index within the entry) and the descriptor curve of the intersection record. The
# provider's conflict events name the same curve (others[].curve) in the prefab path_item_uid of
# that segment. At most 8 per entry.
uint32[] slot_first
uint8[] slot_count
uint8[] slot_segment
uint16[] slot_curve
