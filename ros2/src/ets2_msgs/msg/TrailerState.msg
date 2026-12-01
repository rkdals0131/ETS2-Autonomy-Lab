# The trailers' SDK channels in one SDK frame (/ets2/vehicle/trailers, every SDK frame). One entry
# per trailer whose channels the state carries: trailer.0 always, trailer.1-9 (core 0.68.0) once the
# game has reported them. /ets2/ground_truth/trailer/pose stays as before (connected first trailer,
# yaw only).
std_msgs/Header header              # frame_id world; stamp: paused simulation time
uint64 sdk_frame
TrailerStatus[] trailers
