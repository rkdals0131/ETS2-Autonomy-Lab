# One point of a reference trajectory (ets2_msgs/Trajectory, docs/42 C5): the reference point's
# (base_link) state. Units and meanings are docs/42's table.
float64 t_s               # s since the trajectory's stamp; NaN for a path without times (yard plans)
float64 s_m               # reference point distance travelled since the first point, in either direction
float64 x_m               # world position of the reference point
float64 y_m
float64 yaw_rad           # tractor nose direction (also when reversing)
float64 hitch_rad         # articulation angle beta; NaN without a trailer or when the plan does not know it
float64 curvature_per_m   # curvature of the reference point's path, + where the front wheels turn left (either direction)
float64 steer_wheel_rad   # feed-forward front wheel angle, left +; NaN when not given
float64 v_mps             # target speed magnitude (>= 0)
float64 a_mps2            # target acceleration along the direction of travel; NaN when not given
int8 direction            # +1 forward, -1 reverse
