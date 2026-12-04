# One reference trajectory for drive_speed to follow (docs/42 C5): points with direction segments and
# an end condition. Topics: /ets2/planning/yard_path (the yard planner, reliable + transient_local),
# /ets2/planning/trajectory (the learned planner, 10 Hz, volatile).
# Rules (docs/42): a change of direction starts a new segment; the last point of each segment has
# v_mps 0 and the next segment's first point stands at the same place (within 1 cm). Points at most
# 1.0 m apart, and at most 0.5 s when timed. A learned trajectory looks 5-8 s ahead at 0.1-0.5 s and
# goes forward only; a follower treats one older than 0.5 s as absent. A yard trajectory holds until
# it is replaced or cancelled. x_m, y_m, yaw_rad, s_m and v_mps are finite.
std_msgs/Header header    # stamp: the simulation time (paused simulation time) the plan was made at; frame_id world
uint8 SOURCE_YARD_PARK=1    # backing the trailer into a drop-off spot
uint8 SOURCE_YARD_COUPLE=2  # reversing the tractor alone under a trailer
uint8 SOURCE_LEARNED=3      # the learned planner
uint8 SOURCE_RULE=4         # the rule stack, for recording
uint8 SOURCE_YARD_EXIT=5    # driving the coupled rig out of a yard onto a lane (ets2_msgs 0.10.0)
uint8 source
uint64 plan_id            # grows with each new plan; a plan sent again keeps its number
TrajectoryPoint[] points  # empty: cancels this source's trajectory
bool stop_at_end          # stop at the last point (true for the yard)
uint8 GOAL_NONE=0
uint8 GOAL_TRAILER_SPOT=1   # the last trailer's check point onto the spot (the spot's node position, trailer nose yaw: docs/42 C6)
uint8 GOAL_KINGPIN=2        # the fifth wheel onto the kingpin (kingpin position, trailer nose yaw)
uint8 goal_kind
float64 goal_x_m          # the point and direction to meet, world
float64 goal_y_m
float64 goal_yaw_rad
float64 tol_long_m        # end tolerances along and across the spot's axis, m, and in direction, rad
float64 tol_lat_m
float64 tol_yaw_rad
float64 hitch_offset_m    # c the plan used (tractor's no-slip point to the fifth wheel); NaN without a trailer
float64 trailer_wheelbase_m  # L2 the plan used (kingpin to the trailer's no-slip point); NaN when none
