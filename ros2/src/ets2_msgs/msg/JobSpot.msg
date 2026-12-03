# One parking spot of the current job (ets2_msgs/JobTarget): a placement of the game's player_job in
# world coordinates (x = SCS X, y = -SCS Z, z = SCS Y, the frame of /ets2/ground_truth/*). The point is
# the spot's map node, which the game copies from the company's spawn point when the job is taken; the
# parking check compares the last trailer's check point with it (research/job_target/README.md 3).
# Yaw points from the trailer's rear end to its nose, as the yard file's spots (docs/42 C6: the same
# spot within 0.05 m and 0.5 degrees).
bool valid        # the job has this spot (stored, finite, unit quaternion, y < 1e20); false: the rest is NaN
float64 x_m
float64 y_m
float64 z_m
float64 yaw_rad   # (-pi, pi], counterclockwise from world +x
