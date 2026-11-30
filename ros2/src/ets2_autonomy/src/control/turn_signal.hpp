#pragma once
// The turn signal as the assistance sets it (plan stage 3): the state the planner wants
// (-1 left, 0 off, 1 right; /ets2/planning/turn_signal) against the lever state the SDK
// reports, turned into lever presses (the game's lblinker/rblinker toggle; DriveCommand
// counts them), and who set the current state: a change within attribute_s of an own press
// is the assistance's, any other the driver's.
// - Presses at most every retry_s and max_presses times per wanted state, so a press the
//   game did not take is repeated but a lever that does not follow is left alone.
// - The driver's signal is never cancelled or switched: with the driver's lever on, nothing
//   is pressed until it is off again.
// - The driver cancelling the assistance's signal (off without an own press) stands until the
//   wanted state changes (cancelled; the planner reads it as the driver saying no).
// - Hazards (both on) are never touched.
// - Dead-man: without a current request (the planner stopped publishing) the assistance's own
//   signal is turned off, as if off were wanted (same retry and press limit); a driver's signal
//   or none is left alone.
// - One object lives across the node's sessions (t on one clock), so a signal the assistance
//   left on is still its own at the next engagement; between sessions observe() follows the
//   lever, and a change there (no own press) is the driver's.
// - What the assistance's own signal is for (2026-12-01, docs/39): the planner wants -1/1 for its
//   lane change and -2/2 for a junction's turn (the same lever side). turn says the current own
//   signal is a turn signal: set from the press that turned it on, and from the planner's current
//   request on the side the lever is on (a switch between the two on one side needs no press).
//   drive_speed's lane change request reads the lever through lane_change_signal(): a turn signal
//   is no request (any lever state of the assistance started a lane change after 3 s before).
//   Off, a request for the other side, or none (the planner gone: the dead-man turns it off) leave
//   turn as it is. The driver's lever and hazards are never a turn signal.
#include <cstdint>
#include <cstdlib>
#include <optional>

struct TurnSignalControl {
    double retry_s=1,attribute_s=1;
    int max_presses=3;
    uint32_t left=0,right=0;   // presses so far (DriveCommand left/right_signal_presses)
    int by=0;                  // who set the current state: 0 off, 1 the driver, 2 the assistance
    bool cancelled=false;      // the driver turned the assistance's signal off
    bool turn=false;           // the assistance's current signal is a junction's turn signal

    // The lever state without pressing (t: s; lever: -1, 0, 1, or 2 for hazards) and, when given,
    // the planner's current request (-2..2; what the assistance's own signal is for).
    void observe(double t,int lever,std::optional<int> wanted=std::nullopt) {
        if(lever!=lever_) {
            const bool own=t-pressed_<=attribute_s;
            if(lever==0 && by==2 && !own) cancelled=true;
            by=lever==0?0:own?2:1;lever_=lever;
            turn=by==2 && lever!=2 && pressed_turn_;
        }
        if(wanted && by==2 && (lever_==-1 || lever_==1) && side_of(*wanted)==lever_) turn=std::abs(*wanted)==2;
    }
    // t: s; wanted: nullopt without a (current) request, else -1/1 a lane change's signal, -2/2 a
    // junction's turn signal (the same lever), 0 off; lever: -1, 0, 1, or 2 for hazards.
    void update(double t,std::optional<int> wanted,int lever) {
        observe(t,lever,wanted);
        if(lever==2) {tries_=0;return;}
        const bool for_turn=wanted && std::abs(*wanted)==2;
        int want;
        if(wanted) want=side_of(*wanted);
        else {
            if(by!=2) {tries_=0;return;}
            want=0; // dead-man: the assistance's own signal goes off
        }
        // A switch between a lane change's and a turn signal on one side is the same lever state.
        if(want!=wanted_) {wanted_=want;tries_=0;cancelled=false;}
        if(lever==want || (lever!=0 && by==1) || (cancelled && want!=0)) return;
        if(tries_>=max_presses || t-pressed_<retry_s) return;
        // On: press that side. Off: press the side that is on (each lever toggles its side).
        const int side=want!=0?want:lever;
        ++(side<0?left:right);pressed_=t;++tries_;pressed_turn_=want!=0 && for_turn;
    }
    // The lever as drive_speed's lane change request takes it (signal: -1, 0, 1): the assistance's
    // turn signal is no request.
    int lane_change_signal(int signal) const {return by==2 && turn?0:signal;}
private:
    static int side_of(int v) {return v<0?-1:v>0?1:0;}
    int lever_=0,wanted_=0,tries_=0;
    double pressed_=-1e9;
    bool pressed_turn_=false;  // the last press was for a turn signal
};
