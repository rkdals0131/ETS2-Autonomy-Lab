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
# Presses of game controls since arming, counted up by the sender with the same rule (one press for
# each count the relay has not seen in this owner's epoch, starting from the count in the first
# command it sees; 100 ms each, 100 ms apart). Each presses the game's semantical mix named in
# brackets; both user profiles bind these mixes to semantical inputs already. The loader keeps one
# queue (8) for all of them, so they reach the game in the order sent; within one command the relay
# sends them in the order of these fields. The parking brake, gear, engine and cruise control
# presses need the pedals (axes bit 2) in this epoch, the others any axes. Needs core 0.68.0 and
# loader 0.50.0; older ones refuse them and the relay counts them as rejected (diagnostics
# drive_commands.rejected_control_presses). Which gear mixes act depends on the shifter type
# (VehicleConfiguration.shifter_type); what each does in the game is to be checked in game.
uint32 attach_presses               # [attach] trailer connect or disconnect (T)
uint32 parking_brake_presses        # [parkingbrake] toggle (Space)
uint32 gear_up_presses              # [gearup]
uint32 gear_down_presses            # [geardown]
uint32 gear_neutral_presses         # [gear0]
uint32 gear_drive_presses           # [geardrive]
uint32 gear_reverse_presses         # [gearreverse]
uint32 drive_presses                # [drive]
uint32 reverse_presses              # [reverse]
uint32 light_presses                # [light] cycles the lights (L)
uint32 high_beam_presses            # [hblight] (K)
uint32 hazard_presses               # [flasher4way] (F)
uint32 horn_presses                 # [horn] 100 ms of horn (H)
uint32 lift_axle_presses            # [liftaxle] the truck's lift axle (U)
uint32 trailer_lift_axle_presses    # [liftaxlet]
uint32 engine_presses               # [engine] start or stop (E)
uint32 cruise_control_presses       # [cruiectrl] set (or off)
uint32 cruise_speed_up_presses      # [cruiectrlinc]
uint32 cruise_speed_down_presses    # [cruiectrldec]
uint32 cruise_resume_presses        # [cruiectrlres]
