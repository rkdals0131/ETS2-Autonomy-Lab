# Owner is a controller identity, not an authentication token.
string owner
uint64 epoch
# Strictly increasing within the epoch. Start at 1 after successful arm.
uint64 sequence
# Sender's std::chrono::steady_clock in ns, taken when the command is computed:
# CLOCK_MONOTONIC on Linux, QPC on Windows (Python: time.perf_counter_ns, never
# time.monotonic). The receiver on the same host drops commands older than
# max_command_age_ms; the relay then grants a 200 ms window from receipt, like a
# drive-by-wire heartbeat.
uint64 sent_steady_ns
# Positive-left normalized profile input [-1,1]; normalized pedals [0,1].
# In c_relatsteer=1 profiles steering requests position change, not wheel position.
float32 steering
float32 throttle
float32 brake
# Ownership: 1 steering, 2 throttle+brake, 3 both, plus 4 for the auxiliary brakes
# (only with 2: 6 ACC with retarder, 7 all). 0 retains legacy both-axis mode.
uint8 axes
# With axes bit 4: retarder step 0..5 (0 off) and the engine brake held. The loader
# pulses the step on change and every 0.5 s, and step 0 once when control ends.
int8 retarder_step
bool engine_brake
# Turn signal lever presses since arming, left and right, counted up by the sender: the relay
# presses the lever (the game's lblinker/rblinker toggles) once for each count it has not seen
# in this owner's epoch, starting from the counts in the first command it sees. A dropped or
# repeated command neither loses nor repeats a press. Needs core and loader 0.48.0.
uint32 left_signal_presses
uint32 right_signal_presses
# Presses of the game's activate input (the "activate" mix, Enter by default: e.g. paying at a
# manual toll booth) since arming, counted up by the sender with the same rule: one press for each
# count the relay has not seen in this owner's epoch, starting from the count in the first command
# it sees. A press holds the input 100 ms, 100 ms apart. Needs core 0.67.0 and loader 0.49.0.
uint32 activate_presses
