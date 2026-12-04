# The current job's parking spots and the trailer the player holds, read by the core from the game's
# memory (core 0.70.0, research/job_target/README.md), as the relay publishes them on
# /ets2/game/job_target: latched (reliable, transient_local), whenever the content changes. The core
# reads at Tier 1, also while the game is paused: core 0.70.0 every 500 ms; 0.71.0 every 100 ms, a change
# of anything but the poses, the legs and the game time at once, those every 500 ms. With an older core, at Tier 0 or before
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
# ---- Runtime state (core 0.71.0, ets2_msgs 0.10.0) ----------------------------------------------------
# Values the game keeps only in memory, found by static analysis of 1.62.3.3 (research/job_target/README.md
# 9, S41) and not yet seen in the game: the meanings below are that analysis. The core reads every 100 ms
# and publishes a change of these values at once (poses and the legs every 500 ms). Each group has a
# *_read flag: false without its object (no economy or player, no truck, no job, no trailer) or when a
# check fails (the reason in error); its values are then VALUE_UNKNOWN, -1, NaN, 0 or false.
uint32 VALUE_UNKNOWN=4294967295
# The local gameplay mode ([base_ctrl + 0x2B30]; read only when its vtable is the one analysed).
bool hud_read
# HUD activation (mode + 0x14): what the activate key (Enter) would start now. JOB_DELIVERY: the
# company's marker is under the tractor and the speed below 1.5 m/s; Enter opens the choice screen
# (README 9.4). AUTOPARK_OFFER: the adviser's automatic parking offer near the selected spot; Enter
# parks automatically (9.2, 9.5). UNLOAD / LOAD: the player's own trailer in its spot (9.3 B).
# Other values (0 included) are not named by the analysis.
uint32 ACTIVATION_AUTOPARK_OFFER=13
uint32 ACTIVATION_JOB_DELIVERY=14
uint32 ACTIVATION_LOAD=19
uint32 ACTIVATION_UNLOAD=20
uint32 ACTIVATION_AUTOLOAD_OFFER=23
uint32 hud_activation
# Delivery HUD state (mode + 0x198, 0x92F740), written on the player's own trailer path only (9.2):
# a company trailer's job leaves it unchanged. 6 and 7 come from another branch, meaning unknown.
uint32 JOB_STATE_NONE=0
uint32 JOB_STATE_AUTOPARK_OFFER=1
uint32 JOB_STATE_STOP_ENGINE=2
uint32 JOB_STATE_ENGINE_STOPPING=3
uint32 JOB_STATE_PARKING_BRAKE=4
uint32 JOB_STATE_READY=5
uint32 JOB_STATE_NEAR_SPOT=8      # within 200 m of the spot with a preset parking difficulty
uint32 hud_job_state
int64 hud_parked_spot             # mode + 0x1A0: the 0-based spot the parking check accepts (own trailer path); -1 none or unknown
# The parking marker colour (player + 0xC4, RGBA 0-1): green (0, 1, 0, 1) while the parking check
# (README 9.1: the check point within 1.2 m, every trailer within 10 degrees) accepts the trailer,
# white (1, 1, 1, 1) otherwise (9.2). The HUD writes it while a job runs; it keeps the last colour after.
bool marker_read
uint8 MARKER_UNKNOWN=0
uint8 MARKER_WHITE=1
uint8 MARKER_GREEN=2
uint8 MARKER_OTHER=3
uint8 parking_marker
float64[4] parking_marker_rgba    # NaN unknown
# The truck's coupling (truck vehicle + 0x14B8, README 9.6). Coupling: COUPLED_LEGS_DOWN -> COUPLING
# (legs going up, about 3 s) -> COUPLED. Uncoupling: COUPLED -> UNCOUPLE_REQUESTED -> UNCOUPLING (legs
# going down, about 3 s) -> NONE; a company trailer's job is delivered when that ends inside the
# parking check (9.3 A).
bool coupling_read
uint32 COUPLING_NONE=0
uint32 COUPLING_UNCOUPLING=1
uint32 COUPLING_UNCOUPLE_REQUESTED=2
uint32 COUPLING_COUPLED_LEGS_DOWN=3
uint32 COUPLING_COUPLING=4
uint32 COUPLING_COUPLED=5
uint32 coupling_state
float64 legs_fraction             # truck + 0x4C4: the legs' position 0-1, moving 1/3 per second; NaN unknown
bool attach_disabled              # player actor + 0x52: "Trailer connection disabled" (the attach key does nothing); with coupling_read
bool detach_disabled              # player actor + 0x53: "Trailer disconnection disabled"; with coupling_read
# With trailer_present: the trailer's + 0xFB0 holds the truck it is attached to (the choice screen's
# autopark button is enabled only then, 9.5).
bool trailer_attached
# The job's flags (with job_flags_read: a job and the core's runtime offsets).
bool job_flags_read
bool auto_load_used               # job + 0x130 (autoload_used, also in the save)
bool auto_park_used               # job + 0x131: set by the automatic parking (skip button or adviser offer, 0x9302C0); the SDK's job.delivered auto.park.used
bool auto_park_not_placed         # job + 0x132: set when the automatic parking delivered although moving the rig failed (meaning inferred)
uint32 delivered_spot             # job + 0x134: the 1-based spot written when the delivery ends (0x92FDC0); 0 before
