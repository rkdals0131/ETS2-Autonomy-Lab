#pragma once
// drive_speed's autopilot mode (engage:=autopilot, P1-15): the player turns the assistance on and the
// truck drives itself along the provider's lane (the GPS route's exits when the game has a destination,
// else the walker's default rule) at the road's limit plus the player's offset, also from a standstill,
// and hands over at the destination. No ROS here.
//
// The target speed (target_speed): the road's limit L with the offset, L (1 + offset_percent / 100) +
// offset_kmh / 3.6 (the player chose +10 % as the default, 2026-12-01), at most max_kmh, the truck's top
// speed (the game's speed limiter, 90 km/h in the EU; not read from the game: no SDK channel is known
// for that setting). L is the game's limit (SDK navigation, PowertrainState.speed_limit_mps) where it
// gives one; else the lane file's limit at the truck (the provider's rule: the posted signs, else the
// country's truck default for the lane's speed class: bridge/map_lane_provider/README.md, its speed_limit
// events and the top-level speed_limit_mps);
// else (no limit known or none posted: a company yard, a ferry port, a fuel station; the fourth drive's
// ferry port read 0) no_limit_kmh. The curve speed, the junction cap, the speed limit preview (the same
// rule for the limits ahead), the stop points and the leads lower it as in cruise mode. Cruise mode's
// road cap (speed_limit_tolerance 9 %, less speed_limit_margin_mps) is not applied on top: the offset
// takes its place, so +10 % is 10 % (the game's own tolerance is 9 %, parameters.hpp: a fine is possible).
//
// The start (StartSequence), in an armed session with the pedals (the game control presses need them in
// the epoch, and the game window in front) while drive_speed holds the brake and the ACC waits:
//   0. At once: already at the destination (its stop line where the truck stands): no start. Rolling
//      backwards: no start. Driving forward (over 1 m/s, the gear not reverse): nothing to do (no brake).
//      Else first_press_s (0.2 s) after the arm: the relay takes the first command's press counts as its base.
//   1. The engine off (below 100 rpm): press engine, wait for 300 rpm (5 s); once more, else fail.
//   2. The parking brake on: press parkingbrake, wait for it off (2 s); once more, else fail. Unknown
//      (no powertrain state) for 1 s: fail.
//   3. The gear not forward: press gearup (the automatic: R -> N -> D, two presses, docs/29), wait for
//      the gear to change (1.5 s, then 0.3 s to settle); three presses at most, else fail. Unknown (no
//      actuation state) for 1 s: fail. Forward: the engine gear's sign, at a standstill the displayed
//      gear's (the automatic shows its start gear with the engine gear 0; turn_model.gear_dir).
//   A failure after the parking brake was released by it (and the wait for the lane after the sequence,
//   abort()) sets the parking brake again first (one press, at most 2 s), then the session ends.
// Then the ACC starts and drive_speed gives its resume input as the driver's start (acc_leads.hpp
// HoldRelease::start): at once when nothing holds the truck, else once what holds it goes (a stopped
// vehicle or a stop line within the ACC's creep limit; a stop point that is not placed on the lane).
// With LCC on, the start waits for LCC to steer (the truck settled in a lane), at most 10 s (drive_speed).
//
// The arrival (Arrival): the ACC holding the truck at standstill at the planner's destination stop (stop
// reason 3), or at the lane's end where the lane file ends at the route's end (end_reason route_end:
// without the planner's destination stop), for hold_s (1 s): press parkingbrake, wait for it on (3 s;
// once more), then the session ends (destination_arrived) and the driver drives on.
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

namespace autopilot {

// ---- The target speed.
struct TargetSettings {
    double offset_percent=10,offset_kmh=0;  // the player's offset over the limit
    double max_kmh=90;                      // the truck's top speed (the speed limiter)
    double no_limit_kmh=40;                 // where no limit is known
};
// The speed for limit limit_mps (> 0) with the offset, before the top speed.
inline double limit_rule(double limit_mps,const TargetSettings& s) {return limit_mps*(1+s.offset_percent/100)+s.offset_kmh/3.6;}
struct Target {
    double mps=0;                           // the target
    double limit_mps=NAN;                   // the limit it came from (NaN: none known)
    const char* source="none";              // "game" (SDK), "map" (the lane file), "none" (no_limit_kmh)
    bool capped=false;                      // the top speed lowered it
};
// game_mps: the game's limit (> 0 a limit; 0 none applies; NaN unknown); map_mps: the lane file's at the
// truck (the same meanings). The header's rule.
inline Target target_speed(double game_mps,double map_mps,const TargetSettings& s) {
    Target out;
    if(std::isfinite(game_mps) && game_mps>0) {out.limit_mps=game_mps;out.source="game";out.mps=limit_rule(game_mps,s);}
    else if(std::isfinite(map_mps) && map_mps>0) {out.limit_mps=map_mps;out.source="map";out.mps=limit_rule(map_mps,s);}
    else out.mps=s.no_limit_kmh/3.6;
    const double top=s.max_kmh/3.6;
    if(out.mps>top) {out.mps=top;out.capped=true;}
    out.mps=std::max(0.0,out.mps);
    return out;
}

// ---- The destination: the provider's route file (<path_file stem>.route.json, map_lane_provider
// --game-route): a route when it has a polyline of at least two points and no "unavailable" (the
// planner's route_goal_from_json reads it the same way).
inline std::string route_file(const std::string& path_file) {
    if(path_file.empty()) return {};
    std::filesystem::path p(path_file);
    return (p.parent_path()/(p.stem().string()+".route.json")).string();
}
// True: a route; false: none ("unavailable": the game has no destination); none: no file or unreadable.
inline std::optional<bool> route_present(const nlohmann::json& data) {
    if(!data.is_object()) return std::nullopt;
    if(data.contains("unavailable")) return false;
    const auto it=data.find("polyline");
    return it!=data.end() && it->is_array() && it->size()>=2;
}
inline std::optional<bool> route_present(const std::string& file) {
    if(file.empty()) return std::nullopt;
    try {
        std::ifstream input(file);
        if(!input) return std::nullopt;
        return route_present(nlohmann::json::parse(input));
    } catch(const std::exception&) {return std::nullopt;}
}

// ---- The gear's direction (ActuationState).
enum class Gear : int8_t {Unknown,Reverse,Neutral,Forward};
inline const char* gear_name(Gear g) {
    return g==Gear::Reverse?"reverse":g==Gear::Neutral?"neutral":g==Gear::Forward?"drive":"unknown";
}
// known: a current actuation state with a gear; the engine gear (0 neutral or at a standstill in the
// automatic) and the displayed gear.
inline Gear gear_direction(bool known,int32_t engine_gear,int32_t displayed_gear) {
    if(!known) return Gear::Unknown;
    if(engine_gear) return engine_gear>0?Gear::Forward:Gear::Reverse;
    if(displayed_gear) return displayed_gear>0?Gear::Forward:Gear::Reverse;
    return Gear::Neutral;
}

// ---- The start (the header's rule).
struct StartSettings {
    double first_press_s=.2;
    double engine_off_rpm=100,engine_on_rpm=300,engine_wait_s=5;
    double brake_wait_s=2,state_wait_s=1;
    double gear_wait_s=1.5,gear_settle_s=.3;int gear_presses=3;
    double moving_mps=1,backwards_mps=-.5;
    int presses=2;                          // engine and parking brake: presses before giving up
};
struct StartInputs {
    double t=0;                             // s since the session armed
    double speed=NAN;                       // m/s, negative backwards
    double engine_rpm=NAN;
    std::optional<bool> parking_brake;      // none: no current powertrain state
    Gear gear=Gear::Unknown;
    bool at_destination=false;              // the destination's stop line is where the truck stands
};
class StartSequence {
public:
    enum class Phase : uint8_t {Wait,Engine,ParkingBrake,Gear,Done,Restore,Failed};
    StartSettings settings;
    // The presses asked so far in this session (DriveCommand's counters: the relay presses each new one).
    uint32_t engine_presses=0,parking_brake_presses=0,gear_up_presses=0;
    // Each control frame; the lines for drive.log of what happened in it.
    std::vector<std::string> update(const StartInputs& in) {
        std::vector<std::string> lines;
        const auto fail=[&](std::string why) {fail_(in,std::move(why),lines);};
        const auto enter=[&](Phase p) {phase_=p;since_=in.t;tries_=0;changed_at_=NAN;};
        const auto rpm=[&] {return std::to_string(std::lround(in.engine_rpm));};
        for(int pass=0;pass<4;++pass) switch(phase_) {
        case Phase::Done:case Phase::Failed:
            return lines;
        case Phase::Restore:
            if((in.parking_brake && *in.parking_brake) || in.t-since_>settings.brake_wait_s) {
                phase_=Phase::Failed;
                lines.push_back(in.parking_brake && *in.parking_brake?"Autopilot: the parking brake is on again":"Autopilot: the parking brake did not come on again");
            }
            return lines;
        case Phase::Wait:
            // What needs no press is decided at once (engaged while driving: no brake held at all).
            if(in.at_destination) {fail("already at the destination");return lines;}
            if(in.speed<settings.backwards_mps) {fail("rolling backwards at "+std::to_string(std::lround(-in.speed*3.6))+" km/h");return lines;}
            if(in.speed>settings.moving_mps && in.gear!=Gear::Reverse) {
                phase_=Phase::Done;standing_=false;lines.push_back("Autopilot: already driving, no start needed");return lines;
            }
            if(in.t<settings.first_press_s) return lines;
            enter(Phase::Engine);continue;
        case Phase::Engine: {
            const bool off=std::isfinite(in.engine_rpm) && in.engine_rpm<settings.engine_off_rpm;
            if(!tries_) {
                if(!off) {enter(Phase::ParkingBrake);continue;}
                ++engine_presses;++tries_;since_=in.t;done_.push_back("engine");
                lines.push_back("Autopilot: the engine is off ("+rpm()+" rpm): pressing engine");
                return lines;
            }
            if(std::isfinite(in.engine_rpm) && in.engine_rpm>=settings.engine_on_rpm) {
                lines.push_back("Autopilot: the engine runs ("+rpm()+" rpm)");enter(Phase::ParkingBrake);continue;
            }
            if(in.t-since_>settings.engine_wait_s) {
                if(tries_>=settings.presses) {fail("the engine did not start ("+rpm()+" rpm after "+std::to_string(tries_)+" engine presses; the game window in front?)");return lines;}
                ++engine_presses;++tries_;since_=in.t;lines.push_back("Autopilot: the engine did not start: pressing engine again");
            }
            return lines;
        }
        case Phase::ParkingBrake:
            if(!in.parking_brake) {
                if(in.t-since_>settings.state_wait_s) fail("the parking brake's state is unknown (no powertrain state)");
                return lines;
            }
            if(!*in.parking_brake) {
                if(tries_) {lines.push_back("Autopilot: the parking brake is off");released_parking_=true;}
                enter(Phase::Gear);continue;
            }
            if(!tries_ || in.t-since_>settings.brake_wait_s) {
                if(tries_>=settings.presses) {fail("the parking brake is still on after "+std::to_string(tries_)+" parkingbrake presses (the game window in front?)");return lines;}
                ++parking_brake_presses;++tries_;since_=in.t;
                if(tries_==1) done_.push_back("parking brake");
                lines.push_back(tries_==1?"Autopilot: the parking brake is on: pressing parkingbrake":"Autopilot: the parking brake is still on: pressing parkingbrake again");
            }
            return lines;
        case Phase::Gear:
            if(in.gear==Gear::Forward) {
                if(tries_) lines.push_back("Autopilot: drive engaged after "+std::to_string(tries_)+" gearup press"+(tries_>1?"es":""));
                phase_=Phase::Done;return lines;
            }
            if(in.gear==Gear::Unknown) {
                if(in.t-since_>settings.state_wait_s) fail("the gear is unknown (no actuation state)");
                return lines;
            }
            if(tries_) {
                if(in.gear!=pressed_gear_) {           // a step on the way (R -> N): let it settle, then press again
                    if(!std::isfinite(changed_at_)) changed_at_=in.t;
                    if(in.t-changed_at_<settings.gear_settle_s) return lines;
                } else if(in.t-since_<settings.gear_wait_s) return lines;
                if(tries_>=settings.gear_presses) {
                    fail("drive not engaged after "+std::to_string(tries_)+" gearup presses (gear "+gear_name(in.gear)+"; the game window in front?)");return lines;
                }
            }
            if(!tries_) done_.push_back("gear");
            ++gear_up_presses;++tries_;since_=in.t;pressed_gear_=in.gear;changed_at_=NAN;
            lines.push_back(std::string("Autopilot: gear ")+gear_name(in.gear)+": pressing gearup");
            return lines;
        }
        return lines;
    }
    // A failure after the sequence was done (drive_speed's wait for LCC to take the lane): as one in it.
    std::vector<std::string> abort(const StartInputs& in,std::string why) {
        std::vector<std::string> lines;
        if(phase_!=Phase::Failed && phase_!=Phase::Restore) fail_(in,std::move(why),lines);
        return lines;
    }
    Phase phase() const {return phase_;}
    bool done() const {return phase_==Phase::Done;}
    bool failed() const {return phase_==Phase::Failed;}
    // Done from a standstill (else the truck was driving already: the ACC goes on as in cruise mode).
    bool standing() const {return standing_;}
    const std::string& failure() const {return failure_;}
    // What it did, in order ("engine", "parking brake", "gear"), for the debug record.
    const std::vector<std::string>& steps() const {return done_;}
    static const char* phase_name(Phase p) {
        switch(p) {
        case Phase::Wait: return "wait";case Phase::Engine: return "engine";case Phase::ParkingBrake: return "parking_brake";
        case Phase::Gear: return "gear";case Phase::Done: return "done";case Phase::Restore: return "restore";case Phase::Failed: return "failed";
        }
        return "?";
    }
private:
    // A failure: after it released the parking brake (and it is off now) it sets it again first (Restore,
    // at most brake_wait_s), else at once.
    void fail_(const StartInputs& in,std::string why,std::vector<std::string>& lines) {
        failure_=std::move(why);
        if(released_parking_ && in.parking_brake && !*in.parking_brake) {
            phase_=Phase::Restore;since_=in.t;++parking_brake_presses;
            lines.push_back("Autopilot start failed: "+failure_+"; setting the parking brake again");
            return;
        }
        phase_=Phase::Failed;lines.push_back("Autopilot start failed: "+failure_);
    }
    Phase phase_=Phase::Wait;double since_=0,changed_at_=NAN;int tries_=0;Gear pressed_gear_=Gear::Unknown;bool standing_=true,released_parking_=false;
    std::string failure_;std::vector<std::string> done_;
};

// ---- The arrival (the header's rule).
struct ArrivalSettings {double hold_s=1,brake_wait_s=3;int presses=2;};
class Arrival {
public:
    enum class Phase : uint8_t {Driving,Standing,Parking,Done};
    ArrivalSettings settings;
    uint32_t parking_brake_presses=0;       // DriveCommand's counter, with the start's
    // holding: the ACC holds the truck at standstill at the destination this frame; parking_brake: none
    // without a current powertrain state. The lines for drive.log.
    std::vector<std::string> update(double t,bool holding,std::optional<bool> parking_brake,const std::string& where) {
        std::vector<std::string> lines;
        switch(phase_) {
        case Phase::Driving:
            if(holding) {phase_=Phase::Standing;since_=t;lines.push_back("Autopilot: stopped at the destination ("+where+")");}
            break;
        case Phase::Standing:
            if(!holding) {phase_=Phase::Driving;break;}
            if(t-since_<settings.hold_s) break;
            if(parking_brake && *parking_brake) {phase_=Phase::Done;parked_=true;lines.push_back("Autopilot: the parking brake is on");break;}
            if(!parking_brake) {                   // unknown: a press could release it; wait, then hand over
                if(t-since_>=settings.hold_s+settings.brake_wait_s) {phase_=Phase::Done;lines.push_back("Autopilot: the parking brake's state is unknown; not pressed");}
                break;
            }
            ++parking_brake_presses;++tries_;phase_=Phase::Parking;since_=t;
            lines.push_back("Autopilot: setting the parking brake");
            break;
        case Phase::Parking:
            if(parking_brake && *parking_brake) {phase_=Phase::Done;parked_=true;lines.push_back("Autopilot: the parking brake is on");break;}
            if(t-since_<=settings.brake_wait_s) break;
            if(tries_<settings.presses && parking_brake) {++parking_brake_presses;++tries_;since_=t;lines.push_back("Autopilot: the parking brake is not on: pressing parkingbrake again");break;}
            phase_=Phase::Done;lines.push_back("Autopilot: the parking brake did not come on");
            break;
        case Phase::Done:
            break;
        }
        return lines;
    }
    Phase phase() const {return phase_;}
    bool done() const {return phase_==Phase::Done;}
    bool parked() const {return parked_;}
    static const char* phase_name(Phase p) {
        switch(p) {
        case Phase::Driving: return "driving";case Phase::Standing: return "standing";case Phase::Parking: return "parking";case Phase::Done: return "done";
        }
        return "?";
    }
private:
    Phase phase_=Phase::Driving;double since_=0;int tries_=0;bool parked_=false;
};

} // namespace autopilot
