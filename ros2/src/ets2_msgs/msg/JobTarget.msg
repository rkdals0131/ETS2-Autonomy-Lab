# The current job's parking spots and the trailer the player holds, read by the core from the game's
# memory (core 0.70.0, research/job_target/README.md), as the relay publishes them on
# /ets2/game/job_target: latched (reliable, transient_local), whenever the content changes. The core
# reads every 500 ms at Tier 1, also while the game is paused. With an older core, at Tier 0 or before
# the first reading, available is false and the fields below are false, empty, NaN or -1.
# Positions and yaws are world (frame_id world: x = SCS X, y = -SCS Z, z = SCS Y, the frame of
# /ets2/ground_truth/*); a yaw is the nose direction, counterclockwise from world +x, in (-pi, pi].
std_msgs/Header header          # frame_id world; stamp: paused simulation time of the reading
uint64 sdk_frame                # the SDK frame of the reading
bool available                  # the core read the game's memory (version gate, Tier 1, economy global known)
# Why not available, and the values a failed read or check left out ("; "-separated); "" when none.
string error
# The career's economy: false in the main menu and while a profile loads (the fields below are then
# false, empty, NaN or -1).
bool economy
int64 game_time_min             # absolute game minutes (the SDK's game.time, VehicleStatus.game_time_min); -1 unknown
# The current job (player.current_job): false without one; the job fields below are then empty or -1,
# no spot is valid and selected_target is SELECTED_NONE.
bool job
# Company ids (the companies' sort names): the same as the SDK's source.company.id and
# destination.company.id (JobInfo.source_company_id, destination_company_id); "" unknown.
string source_company_id
string target_company_id
int64 start_time_min            # when the job was taken, absolute game minutes; -1 unknown
int64 planned_distance_km       # -1 unknown
int64 time_lower_limit_min      # the job's time limits as the game stores them; -1 unknown
int64 time_upper_limit_min
bool trailer_loaded             # the job's cargo is on the trailer (player_job is_trailer_loaded)
bool company_trailer            # the job provides the trailer (player_job company_trailer set)
# The drop-off spots, indexed by difficulty (target_placement, _medium, _hard, _rigid): spots[SPOT_EASY]
# and so on. A job has an easy spot; medium, hard and rigid only where the company has them.
uint8 SPOT_EASY=0
uint8 SPOT_MEDIUM=1
uint8 SPOT_HARD=2
uint8 SPOT_RIGID=3
JobSpot[4] spots
JobSpot source_spot             # where the job's trailer stood when the job was taken (source_placement)
# The spot the player chose at the destination: a SPOT_* index, or SELECTED_NONE until then.
# selected_target_name: easy, medium, hard, rigid, none, or "unknown N" for another value.
uint32 SELECTED_NONE=4294967295
uint32 selected_target
string selected_target_name
uint8 choice_flag               # 1 when the job has an easy spot and a medium or hard one (player_job + 0xE8)
# The trailer the player actor holds (player actor + 0xC8): the job's trailer from the moment the job
# is taken, coupled or not. Its pose is the trailer object's origin.
bool trailer_present
bool trailer_coupled            # the truck is coupled to it (compare the SDK's trailer.0.connected)
uint8 trailer_chain             # trailers in its chain: 1 single, 2 double, ...; 0 without a trailer
float64 trailer_x_m             # NaN unknown
float64 trailer_y_m
float64 trailer_z_m
float64 trailer_yaw_rad
# The parking check point: the chain's last trailer at its local (0, 0, parking_reference_local_z_m)
# (SCS local +z points backwards). The game accepts the trailer when this point is within 1.2 m of
# the selected spot horizontally and the last trailer's nose within 10 degrees of the spot's yaw
# (research/job_target/README.md 3, inferred). NaN unknown.
float64 parking_reference_local_z_m
float64 parking_reference_x_m
float64 parking_reference_y_m
float64 parking_reference_z_m
float64 parking_reference_yaw_rad   # the last trailer's nose direction
