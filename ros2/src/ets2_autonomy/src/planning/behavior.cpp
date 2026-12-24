#include "planning/behavior.hpp"
#include "control/acc_leads.hpp"
#include "control/defaults.hpp"
#include "prediction/predict.hpp"

namespace planning {

void Context::end() {
    const auto& lane=w.side(want_side==0?fsm.side():want_side);
    // The driver turning the assistance's signal off says no to its lane change.
    const bool wanted=want_side!=0 && !(want_reason!="driver" && w.signal_cancelled);
    // Why it waits: a target lane that does not stay one lane over along the change
    // (lane_along_problem, as drive_speed's request), else the gap.
    std::string problem=want_side!=0 && lane?lane_along_problem(w,*lane,want_side):"";
    if(problem.empty() && want_side!=0 && lane) problem=gap_problem(w,*lane);
    // The route's change waits for the lane that leads to its exit (route_lane_beside).
    const bool target=want_side!=0 && lane && (want_reason!="route" || route_lane_beside(w));
    LaneChangeFsm::Input in{w.t,wanted,want_side,target,
                            problem,w.change_active,want_reason=="driver",signal_since,w.change_interrupted};
    // Another lane to the same side after Done (lane_change_fsm.hpp): the lever and the truck on
    // the planner's followed lane.
    in.lever=w.signal;in.followed=fsm.state()==LaneChangeFsm::Done && on_followed_lane(w);
    // The route's exit within route_early_s at the speed (at least route_early_m): signal before its
    // lane is there (lane_change_fsm.hpp early); so does one whose lane appears within the signal's time
    // at the speed (route_lane_start_distance), so the change can start where the lane begins. A lane
    // end's change always (LaneEndMerge holds without the lane only that near).
    const double v=std::max(0.0,w.speed);
    in.early=(want_reason=="route" && (route_distance(w)<std::max(route_early_m,route_early_s*v) || route_lane_start_distance(w)<=fsm.min_signal_s*v))
             || want_reason=="lane end";
    const auto before=fsm.state();const std::string waited=fsm.note();const int waited_side=fsm.side();
    fsm.update(in);
    // A route lane change that ends without moving over (the exit passed, or the route no longer
    // wants it, whatever is wanted instead): the decision says so with what it waited for.
    const bool waiting=before==LaneChangeFsm::Signal || before==LaneChangeFsm::WaitGap;
    const std::string not_made=waiting && fsm.state()==LaneChangeFsm::Abort && (!wanted || want_reason!="route") && active_reason=="route"
        ?std::string("the route's lane change to the ")+(waited_side<0?"left":"right")+" not made ("+waited+")":"";
    if(fsm.state()!=LaneChangeFsm::WaitGap) wait_gap_since=NAN;
    else if(!std::isfinite(wait_gap_since)) wait_gap_since=w.t;
    if(wanted) active_reason=want_reason;
    // drive_speed moving over without the tree wanting it this tick: the lever's owner is the reason (the
    // assistance's lever, the neural policy's in neural drive, keeps its signal on through Execute: turn_signal).
    else if(before!=LaneChangeFsm::Execute && fsm.state()==LaneChangeFsm::Execute) active_reason=w.signal_by==2?"lever":"driver";
    // drive_speed moving over: its change is the decision while it lasts, whatever the tree wants
    // now (after the provider's reset the followed lane is the target and the tree keeps it).
    if(fsm.state()==LaneChangeFsm::Execute && decision=="keep lane") decision.clear();
    if(decision.empty() && fsm.state()!=LaneChangeFsm::Idle)
        decision=std::string("lane change ")+(fsm.side()<0?"left":"right")+(want_reason.empty()?"":" ("+want_reason+")")+": "+fsm.note();
    if(!not_made.empty()) decision+="; "+not_made;
    // The light ahead, when there is one (no numbers: the node prints the decision on change).
    if(signal_stop.light) decision+=std::string("; traffic light: ")+(signal_stop.stop?"stop":"go")+" ("+signal_stop.reason+")"+(signals?"":" [shown only]");
    if(barrier_stop.barrier) decision+=std::string("; barrier: ")+(barrier_stop.stop?"stop":"go")+" ("+barrier_stop.reason+")"+(barriers?"":" [shown only]");
    if(!toll.status.empty()) decision+="; barrier: "+toll.status+(barriers && toll_activate?"":" [shown only]");
    if(destination_stop.stop) decision+=std::string("; ")+(destination_stop.arrived?destination_stop.reason:"destination: stop")+(destination_stops?"":" [shown only]");
    if(stop_sign.junction) decision+="; stop sign: "+stop_sign.reason+(stop_signs?"":" [shown only]");
    if(obstacle_stop.stop && !obstacle_emergency)
        decision+=std::string("; obstacle: stop")+(!obstacle_stop.acts?" [shown only: "+obstacle_stop.shown_why+"]":obstacles?"":" [shown only]");
    if(yield_stop.junction) decision+=std::string("; junction: ")+yield_words(yield_stop)+" ("+yield_stop.reason+")"+(yields?"":" [shown only]");
    if(yield_settings.c9 && yield_compare && (yield_stop.junction || yield_plain.junction) && yield_stop.stop!=yield_plain.stop)
        decision+=std::string("; junction without C9: ")+(yield_plain.stop?"yield":"go")+" ("+yield_plain.reason+")";
    if(const int side=junction_side)
        decision+=std::string("; turn signal ")+(side<0?"left":"right")+" for the junction"+(turn_blinkers?"":" [shown only]");
}

std::optional<StopOutput> stop_output(const Context& c) {
    if(!c.stops_on()) return std::nullopt;
    StopOutput out;
    out.path_id=c.w.lane?uint64_t(c.w.lane->path_id):0;
    const auto stop=c.stop_in_force();
    if(stop.reason!=stop_reason::none) {
        out.s=stop.s;out.reason=stop.reason;out.prefab_uid=stop.prefab_uid;out.number=stop.number;
        const auto lines=stop.reason==stop_reason::traffic_light?side_stop_lines(c.w,c.signal_stop,c.signal_settings):
                         stop.reason==stop_reason::barrier?barrier_side_stop_lines(c.w,c.barrier_stop,c.barrier_settings):
                         stop.reason==stop_reason::yield?yield_side_stop_lines(c.w,c.yield_stop,c.yield_settings):
                         stop.reason==stop_reason::stop_sign?stop_sign_side_stop_lines(c.w,c.stop_sign,c.yield_settings):
                         stop.reason==stop_reason::destination?destination_side_stop_lines(c.w,c.destination_stop):std::vector<SideStopLine>{};
        for(const auto& line:lines) {out.other_path_id.push_back(line.path_id);out.other_s.push_back(line.s);}
    }
    return out;
}

bool keep_right_ready(Context& c,double route_range) {
    auto& k=c.keep_right;const auto& w=c.w;
    if(std::isfinite(k.last) && w.t-k.last>.5) k.since=NAN;
    k.last=w.t;k.failed.clear();
    const auto fail=[&k](const char* condition) {k.since=NAN;k.failed=condition;return false;};
    const auto state=c.fsm.state();
    const bool ours=c.fsm.side()==1 && c.active_reason=="keep right";
    const bool changing=state==LaneChangeFsm::Signal || state==LaneChangeFsm::WaitGap || state==LaneChangeFsm::Execute;
    if(ours && state==LaneChangeFsm::Execute) {k.since=NAN;return true;}
    if(ours && (state==LaneChangeFsm::Done || state==LaneChangeFsm::Abort)) return fail("own change ended");
    if(changing && !ours) return fail("another lane change");
    // drive_speed's own lane change (a request waiting for a gap, or moving over): only ours to the right.
    const bool own=changing && ours;
    if(own?(w.change_active<0 || w.change_request<0):(w.change_active!=0 || w.change_request!=0)) return fail("drive_speed lane change");
    if(!w.acc) return fail("acc off");
    const bool behind_standing_lead=c.standing.last==w.t && c.standing.held;
    if(!(w.speed>=acc_leads::lead_moving_mps) && !behind_standing_lead) return fail("standing");
    if(!keep_right_road(w)) return fail("town road");
    if(!w.right) return fail("no right lane");
    // Do not signal a discretionary return if the truck would already be
    // inside StopNotNear's destination exclusion when the notice expires.
    // A change in progress still follows the ordinary stop and gap checks.
    if(!own && c.destination_stops && c.destination_stop.stop &&
       c.destination_stop.distance_m<=c.signal_no_change_m+std::max(0.,w.speed)*c.fsm.min_signal_s)
        return fail("destination during notice");
    if(!lane_beside_problem(w,*w.right,1,1,k.range_m).empty()) return fail("right lane not beside");   // as LaneFree: the change and its range
    // Its own change waits for the gap in WaitGap with the signal on, as a route change does.
    if(!own && !gap_problem(w,*w.right).empty()) return fail("right gap");
    if(vehicle_reached_ahead(w,*w.right,k.range_m,k.clear_s,k.free_accel_mps2)) return fail("slower vehicle in the right lane");
    if(route_side(w,route_range)<0) return fail("route wants the left");
    // Not into a lane that misses the route's exit nearer than this one (as the overtake's RouteAllows,
    // De-city's keep right moved back into the lane the route wanted to leave, and the route
    // moved left again).
    if(!route_allows(w,1,route_range)) return fail("route misses its exit to the right");
    if(merges_back(w,*w.right,1,route_range)) return fail("right lane ends");
    if(std::isnan(k.since)) k.since=w.t;
    if(own || behind_standing_lead || w.t-k.since>=k.hold_s) return true;
    k.failed="hold";
    return false;
}

namespace {
bool lead_in_queue(const World& w) {return lead_queued(w,prediction::PredictSettings{}.held_gap_m,acc_leads::lead_moving_mps);}
}

int standing_lead_side(Context& c,double route_range) {
    auto& h=c.standing;const auto& w=c.w;
    if(std::isfinite(h.last) && w.t-h.last>.5) h.since=NAN;
    h.last=w.t;h.failed.clear();h.held=false;
    const auto state=c.fsm.state();
    const bool ours=c.active_reason=="standing lead" && (state==LaneChangeFsm::Signal || state==LaneChangeFsm::WaitGap || state==LaneChangeFsm::Execute);
    if(ours && state==LaneChangeFsm::Execute) return c.fsm.side();
    const char* not_still=!w.acc?"acc off":!w.lead?"no lead":!(w.lead_gap<c.slow.range_m)?"lead beyond range":
                          !(w.lead_speed<acc_leads::lead_moving_mps)?"lead moving":nullptr;
    if(not_still) {h.since=NAN;h.failed=not_still;return 0;}
    if(std::isnan(h.since)) h.since=w.t;
    if(w.t-h.since<c.slow.hold_s) {h.failed="hold";return 0;}
    if(auto stop=lead_queue_stop(w,prediction::PredictSettings{}.held_gap_m,acc_leads::lead_moving_mps);!stop.empty()) {h.failed="queue: "+stop;return 0;}
    h.held=true;
    // Why a side is not taken, "" when it is.
    const auto problem=[&](int side)->std::string {
        const auto& lane=w.side(side);
        if(!lane || lane->points.size()<2 || !w.lane || w.lane->points.size()<2) return "no lane";
        // Same direction as the followed lane where the truck is: never into a lane the other way.
        const double along=std::cos(lane->heading(lane->project(w.x,w.y).s)-w.lane->heading(w.lane->project(w.x,w.y).s));
        if(!(along>0)) return "other direction";
        if(auto beside=lane_beside_problem(w,*lane,side,2,w.lead_gap);!beside.empty()) return beside;
        // The route only up to the change back past the lead: a lane that leaves the route farther on is passed through.
        if(!route_allows(w,side,std::min(route_range,lane_beside_length(w,*lane,2,w.lead_gap)))) return "route";
        return "";
    };
    if(ours && problem(c.fsm.side()).empty()) return c.fsm.side();
    const auto left=problem(-1);
    if(left.empty()) return -1;
    const bool keep_right=keep_right_road(w);
    const auto right=keep_right?std::string("keep right road"):problem(1);
    if(right.empty()) return 1;
    h.failed="left: "+left+"; right: "+right;
    return 0;
}

void register_nodes(BT::BehaviorTreeFactory& f,Context& c) {
    using BT::NodeStatus;
    const auto ok=[](bool b) {return b?NodeStatus::SUCCESS:NodeStatus::FAILURE;};
    f.registerSimpleCondition("AssistEngaged",[&c,ok](BT::TreeNode&) {return ok(c.w.acc || c.w.lcc);});
    f.registerSimpleCondition("CollisionImminent",[&c,ok](BT::TreeNode& n) {
        const double limit=n.getInput<double>("ttc_s").value_or(2.0);
        const double ttc=lead_ttc(c.w);
        if(ttc<limit) {char text[64];std::snprintf(text,sizeof text,"emergency: lead %.1f s away",ttc);c.decision=text;}
        return ok(ttc<limit);
    },{BT::InputPort<double>("ttc_s")});
    // The driver's own signal (one the assistance turned on is its plan, not the driver's intent).
    // The obstacle stop with its obstacle within the distance to stop from the front bumper (1 s of
    // reaction plus braking at decel_mps2 times World::brake_factor, plus a margin); once it holds, until
    // the stop ends.
    f.registerSimpleCondition("ObstacleAhead",[&c,ok](BT::TreeNode& n) {
        const double decel=n.getInput<double>("decel_mps2").value_or(4)*rig_brake_share(c.w.brake_factor),margin=n.getInput<double>("margin_m").value_or(8);
        const double v=std::max(0.0,c.w.speed),stop=v+v*v/(2*decel)+margin;
        const auto& o=c.obstacle_stop;
        c.obstacle_emergency=c.obstacle_acts() && (c.obstacle_emergency || o.obstacle_m<=stop);
        if(c.obstacle_emergency) c.decision=std::string("emergency: obstacle on the lane")+(c.obstacles?"":" [shown only]");
        return ok(c.obstacle_emergency);
    },{BT::InputPort<double>("decel_mps2"),BT::InputPort<double>("margin_m")});
    // A lever change not attributed yet (signal_by 0: drive_speed's AssistState has not caught up
    // with the lever) on the side the planner itself commands (a lane change's or a junction's turn
    // signal) is its own press, not the driver's.
    f.registerSimpleCondition("DriverSignal",[&c,ok](BT::TreeNode& n) {
        const int commanded=published_lever(c).command;
        const bool own_pending=c.commands_signal && c.w.signal_by==0 && (commanded>0)-(commanded<0)==c.w.signal;
        const bool driver=c.w.signal!=0 && c.w.signal_by!=2 && !own_pending;
        if(driver) n.setOutput("side",c.w.signal);
        return ok(driver);
    },{BT::OutputPort<int>("side")});
    // A route change that is not under way yet waits inside a turning junction when it fits after it
    // (route_change_waits_for_junction: the state machine's minimum signal time and the change at the speed).
    f.registerSimpleCondition("RouteExitLane",[&c,ok](BT::TreeNode& n) {
        const double range=n.getInput<double>("range_m").value_or(1500);
        const int side=route_side(c.w,range);
        if(side==0) return ok(false);
        const auto state=c.fsm.state();
        const bool ours=c.active_reason=="route" && c.fsm.side()==side && (state==LaneChangeFsm::Signal || state==LaneChangeFsm::WaitGap || state==LaneChangeFsm::Execute);
        if(!ours && c.w.lane) {
            const double v=std::max(0.0,c.w.speed);
            const DrivingParameters d;
            const double fit=c.fsm.min_signal_s*v+LaneMerge::start(0,c.w.lane->width,0,v,d.lane_change_lateral_acceleration_mps2,d.lane_change_min_s).length;
            if(route_change_waits_for_junction(c.w,route_distance(c.w,range),fit)) {
                if(c.decision.empty()) c.decision=std::string("route lane change ")+side_name(side)+" waits: inside a turning junction";
                return ok(false);
            }
        }
        n.setOutput("side",side);
        return ok(true);
    },{BT::InputPort<double>("range_m"),BT::OutputPort<int>("side")});
    // The followed lane ends ahead by merging into the lane beside (lane_end_side): within range_m once
    // that lane runs one lane over the truck, or within the route's early signal distance before it is
    // there (Context::route_early_s, route_early_m).
    f.registerSimpleCondition("LaneEndMerge",[&c,ok](BT::TreeNode& n) {
        const auto state=c.fsm.state();
        const bool ours=c.active_reason=="lane end" && (state==LaneChangeFsm::Signal || state==LaneChangeFsm::WaitGap || state==LaneChangeFsm::Execute);
        const double signal_m=std::max(c.route_early_m,c.route_early_s*std::max(0.0,c.w.speed));
        const int side=lane_end_side(c.w,n.getInput<double>("range_m").value_or(400),signal_m,ours?c.fsm.side():0);
        if(side!=0) n.setOutput("side",side);
        return ok(side!=0);
    },{BT::InputPort<double>("range_m"),BT::OutputPort<int>("side")});
    // A lead that stands or crawls in a queue at a stop is no lead to pass (lead_queued).
    f.registerSimpleCondition("SlowLead",[&c,ok](BT::TreeNode&) {
        return ok(c.slow.update(c.w) && !(c.w.lead_speed<acc_leads::lead_moving_mps && lead_in_queue(c.w)));
    });
    f.registerSimpleCondition("StandingLead",[&c,ok](BT::TreeNode& n) {
        const int side=standing_lead_side(c,n.getInput<double>("route_range_m").value_or(1500));
        if(side!=0) n.setOutput("side",side);
        return ok(side!=0);
    },{BT::InputPort<double>("route_range_m"),BT::OutputPort<int>("side")});
    // A lane on that side, one lane over for the overtake (lane_beside_problem: the change, the lead's gap
    // and the change back; not while already moving over to it) and its gap free. Without the first,
    // the third drive's overtakes (11:12:07, 11:12:16, 11:14:22, 11:14:50) signalled for a lane that
    // merged with, left or ended beside the followed one, drive_speed waited ("within the lane change")
    // and the planner withdrew them after 1-4 s.
    f.registerSimpleCondition("LaneFree",[&c,ok](BT::TreeNode& n) {
        const int side=n.getInput<int>("side").value_or(-1);
        const auto& lane=c.w.side(side);
        if(!lane) return ok(false);
        const bool moving=c.fsm.state()==LaneChangeFsm::Execute && c.fsm.side()==side;
        return ok((moving || lane_beside_problem(c.w,*lane,side,2,c.w.lead?c.w.lead_gap:0).empty()) && gap_problem(c.w,*lane).empty());
    },{BT::InputPort<int>("side")});
    // Not against the route (route_allows): the lane on that side does not miss the route's exit
    // within range_m nearer than the followed lane does.
    f.registerSimpleCondition("RouteAllows",[&c,ok](BT::TreeNode& n) {
        return ok(route_allows(c.w,n.getInput<int>("side").value_or(-1),n.getInput<double>("range_m").value_or(1500)));
    },{BT::InputPort<int>("side"),BT::InputPort<double>("range_m")});
    f.registerSimpleCondition("OvertakePolicy",[&c,ok](BT::TreeNode& n) {return ok(c.overtake_policy==n.getInput<std::string>("is").value_or(""));},
        {BT::InputPort<std::string>("is")});
    f.registerSimpleAction("ProposeOvertake",[&c](BT::TreeNode& n) {
        c.decision=std::string("overtake possible: signal ")+side_name(n.getInput<int>("side").value_or(-1))+" to confirm";
        return NodeStatus::SUCCESS;
    },{BT::InputPort<int>("side")});
    // Back to the right lane after overtaking (keep_right_ready); route_range_m as RouteExitLane's.
    f.registerSimpleCondition("KeepRightReady",[&c,ok](BT::TreeNode& n) {return ok(keep_right_ready(c,n.getInput<double>("route_range_m").value_or(1500)));},
        {BT::InputPort<double>("route_range_m")});
    f.registerSimpleAction("ProposeKeepRight",[&c](BT::TreeNode&) {
        c.decision="keep right possible: signal right to confirm";
        return NodeStatus::SUCCESS;
    });
    // Leaves that only say what the planner would do: the executor is drive_speed (an obstacle's
    // braking is its stop point, ObstacleStop's).
    f.registerSimpleAction("EmergencyBrake",[](BT::TreeNode&) {return NodeStatus::SUCCESS;});
    f.registerSimpleAction("Standby",[&c](BT::TreeNode&) {c.decision="standby (assistance off)";return NodeStatus::SUCCESS;});
    f.registerSimpleAction("KeepLane",[&c](BT::TreeNode&) {if(c.decision.empty()) c.decision="keep lane";return NodeStatus::SUCCESS;});
    f.registerNodeType<ChangeLane>("ChangeLane",std::ref(c));
    // The traffic light decision (signal_stop.hpp), every tick: always succeeds; the decision is in
    // the context (the status line, the stop point, StopNotNear).
    f.registerSimpleAction("SignalStop",[&c](BT::TreeNode&) {
        c.signal_stop=signal_stop(c.w,c.signal_settings,c.signal_stop);
        return NodeStatus::SUCCESS;
    });
    // The barrier decision (barrier_stop.hpp) and the destination's (destination_stop.hpp), every
    // tick, the same way; after the barrier, the manual booth's payment (toll_activate.hpp: its press
    // counter goes up only with barriers and toll_activate on).
    f.registerSimpleAction("BarrierStop",[&c](BT::TreeNode&) {
        c.barrier_stop=barrier_stop(c.w,c.barrier_settings,c.barrier_stop);
        c.toll.update(c.w,c.barrier_stop,c.toll_settings,c.barriers && c.toll_activate);
        return NodeStatus::SUCCESS;
    });
    // An obstacle the LiDAR sees on the lane (obstacle_stop.hpp) with this tick's low-speed zones, every
    // tick, the same way.
    f.registerSimpleAction("ObstacleStop",[&c](BT::TreeNode&) {
        c.zones=zone_map(c.w,c.yards,c.zone_settings);
        c.obstacle_stop=obstacle_stop(c.w,c.obstacle_settings,c.obstacle_stop,c.zones,c.barriers && c.barrier_stop.stop?c.barrier_stop.s:NAN,c.near_map);
        if(!c.obstacle_acts()) c.obstacle_emergency=false;
        return NodeStatus::SUCCESS;
    });
    f.registerSimpleAction("DestinationStop",[&c](BT::TreeNode&) {
        c.destination_stop=destination_stop(c.w,c.destination_settings,c.destination_stop);
        return NodeStatus::SUCCESS;
    });
    // Stop signs (stop_sign.hpp), every tick, the same way; before JunctionYield, which decides on
    // going once the stop is made.
    f.registerSimpleAction("StopSign",[&c](BT::TreeNode&) {
        c.stop_sign=stop_sign(c.w,c.stop_sign_settings,c.stop_sign);
        return NodeStatus::SUCCESS;
    });
    // Giving way at the junctions ahead (junction_yield.hpp), every tick, the same way; with the AI's exit
    // intent looked at, also the decision the other way (Context::yield_other).
    f.registerSimpleAction("JunctionYield",[&c](BT::TreeNode&) {
        c.yield_stop=junction_yield(c.w,c.yield_settings,c.yield_stop,c.trace?&c.yield_trace:nullptr);
        if(c.yield_settings.c9 && c.yield_compare) {
            auto plain=c.yield_settings;plain.c9=false;
            c.yield_plain=junction_yield(c.w,plain,c.yield_plain);
        } else c.yield_plain={};
        if(c.yield_settings.intent==YieldSettings::Intent::Off) c.yield_other={};
        else {
            auto other=c.yield_settings;
            other.intent=other.intent==YieldSettings::Intent::On?YieldSettings::Intent::Off:YieldSettings::Intent::On;
            c.yield_other=junction_yield(c.w,other,c.yield_other);
        }
        return NodeStatus::SUCCESS;
    });
    // No stop the planner acts on (the one in force: the nearest of the enabled kinds) within
    // signal_no_change_m: a route or overtake lane change may start. One already moving over
    // (Execute) carries on.
    f.registerSimpleCondition("StopNotNear",[&c,ok](BT::TreeNode& n) {
        const auto stop=c.stop_in_force();
        const bool blocked=stop.reason!=stop_reason::none && std::isfinite(stop.distance_m) && stop.distance_m<=c.signal_no_change_m && c.fsm.state()!=LaneChangeFsm::Execute;
        // No distance in the words: the node prints the decision when it changes.
        if(blocked && c.decision.empty())
            c.decision=n.getInput<std::string>("for").value_or("a")+" lane change held: stopping at "+
                       (stop.reason==stop_reason::traffic_light?"a traffic light":stop.reason==stop_reason::barrier?"a barrier":
                        stop.reason==stop_reason::yield?"a junction to give way":stop.reason==stop_reason::stop_sign?"a stop sign":
                        stop.reason==stop_reason::obstacle?"an obstacle":"the destination");
        return ok(!blocked);
    },{BT::InputPort<std::string>("for")});
    // The truck's body not in a barrier's plaza (low_speed_zone.hpp's barrier_plaza): a lane change may start. One
    // already moving over (Execute) carries on.
    f.registerSimpleCondition("NotInBarrierPlaza",[&c,ok](BT::TreeNode& n) {
        const auto plaza=barrier_plaza(c.w,c.zone_settings);
        const bool approach=c.w.lane && c.w.lane->approaching_booth(c.w.path_s+c.w.gap_front_m);
        const bool blocked=(plaza || approach) && c.fsm.state()!=LaneChangeFsm::Execute;
        if(blocked && c.decision.empty())
            c.decision=n.getInput<std::string>("for").value_or("a")+" lane change held: "+
                       (!plaza?"approaching a truck booth":plaza->prefab?"in a barrier's prefab":plaza->gate?"near a gate":"near a barrier");
        return ok(!blocked);
    },{BT::InputPort<std::string>("for")});
    // The learned policy: PolicyCommands holds while it commands (the Overtake and Keep
    // right branches are skipped under an Inverter of it); PolicyWants holds when its last valid
    // decision wants a side, which it puts on side. With the policy off neither ever holds, and the
    // tree is as without them.
    f.registerSimpleCondition("PolicyCommands",[&c,ok](BT::TreeNode&) {return ok(c.policy=="command");});
    f.registerSimpleCondition("PolicyWants",[&c,ok](BT::TreeNode& n) {
        const bool wants=c.policy=="command" && c.policy_ready && c.policy_side!=0;
        if(wants) n.setOutput("side",c.policy_side);
        return ok(wants);
    },{BT::OutputPort<int>("side")});
}

} // namespace planning
