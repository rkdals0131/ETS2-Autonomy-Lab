#include "control/drive_debug.hpp"

namespace drive_debug {

nlohmann::json to_json(const Frame& f) {
    using detail::put;using detail::num;
    nlohmann::json out={{"t",num(f.t,2)},{"seq",f.sequence},{"armed",true},{"axes",f.axes}};
    if(f.stamp_ns) out["stamp_ns"]=f.stamp_ns;
    if(f.taken) out["taken"]=f.taken;
    put(out,"cruise_mps",f.cruise_mps,2);
    nlohmann::json speed={{"acc",f.acc}};
    put(speed,"v",f.speed,2);put(speed,"target",f.target,2);
    nlohmann::json caps=nlohmann::json::object();
    for(int c=0;c<cap_count;++c) if(f.caps.applied(c)) caps[cap_names[size_t(c)]]=num(f.caps.mps[size_t(c)],2);
    speed["caps"]=std::move(caps);
    put(speed,"winner",f.winner);
    if(f.mpc) speed["acc_mode"]=acc_mode_name(f.acc_mode);
    if(f.lead!=LeadKind::None) speed["lead"]=lead_name(f.lead);
    nlohmann::json leads=nlohmann::json::object();
    if(f.vehicle_id) {
        nlohmann::json v={{"id",*f.vehicle_id}};put(v,"gap",f.vehicle_gap,1);put(v,"speed",f.vehicle_speed,2);
        if(f.vehicle_withheld) v["withheld"]=true;
        leads["vehicle"]=std::move(v);
    }
    if(std::isfinite(f.lane_end_gap)) {leads["lane_end"]={{"gap",num(f.lane_end_gap,1)}};if(f.lane_end_withheld) leads["lane_end"]["withheld"]=true;}
    if(std::isfinite(f.stop_line_gap)) {leads["stop_line"]={{"gap",num(f.stop_line_gap,1)}};if(f.stop_line_withheld) leads["stop_line"]["withheld"]=true;}
    if(std::isfinite(f.zone_hold_m)) {
        auto& line=leads["stop_line"];
        line["zone_hold_m"]=num(f.zone_hold_m,2);
        if(f.zone_override) {
            line["source"]="zone_detour";
            put(line,"previous_gap",f.previous_stop_gap,2);
        }
    }
    if(std::isfinite(f.curve_lead_gap)) {nlohmann::json cv={{"gap",num(f.curve_lead_gap,1)}};put(cv,"speed",f.curve_lead_speed,2);leads["curve"]=std::move(cv);}
    if(!leads.empty()) speed["leads"]=std::move(leads);
    put(speed,"stopped_lead_range_m",f.stopped_lead_range_m,1);
    put(speed,"resume",f.resume);
    put(speed,"speed_limit_mps",f.speed_limit_mps,2);
    if(f.turn_wait) speed["turn_wait_m"]=num(f.turn_line_m,1);
    if(!f.junction_prefab.empty()) {
        nlohmann::json j={{"prefab",f.junction_prefab}};put(j,"radius_m",f.junction_radius_m,1);put(j,"distance_m",f.junction_distance_m,1);
        speed["junction"]=std::move(j);
    }
    if(std::isfinite(f.preview_limit_mps)) {
        nlohmann::json p={{"limit_mps",num(f.preview_limit_mps,2)},{"passed",f.preview_passed}};
        put(p,"s",f.preview_s,1);put(p,"distance_m",f.preview_distance_m,1);
        speed["preview"]=std::move(p);
    }
    out["speed"]=std::move(speed);
    nlohmann::json steer={{"lcc",f.lcc},{"source",f.steer.empty()?"off":f.steer}};
    if(f.mpc_status>=0) steer["mpc_status"]=lcc_status_name(uint8_t(f.mpc_status));
    put(steer,"baseline_wheel_rad",f.baseline_wheel_rad,4);put(steer,"wheel_rad",f.wheel_rad,4);
    steer["on_lane"]=f.on_lane;steer["settled"]=f.settled;
    if(f.driver_steering) steer["driver"]=true;
    if(std::isfinite(f.merge_length_m)) {
        nlohmann::json m={{"length_m",num(f.merge_length_m,1)}};put(m,"left_m",f.merge_left_m,1);
        steer["merge"]=std::move(m);
    }
    put(steer,"rig_over_m",f.rig_over_m,2);
    put(steer,"wide_turn",f.wide_turn);
    if(f.trailer) {steer["trailer"]=true;put(steer,"hitch_rad",f.hitch_rad,3);}
    out["steer"]=std::move(steer);
    if(!f.prediction.is_null()) out["prediction"]=f.prediction;
    if(!f.neural.is_null()) out["neural"]=f.neural;
    if(!f.change_log.is_null()) out["lane_change_log"]=f.change_log;
    nlohmann::json lane={{"in_use",f.lane}};
    if(f.lane) {
        lane["path_id"]=f.path_id;lane["revision"]=f.revision;lane["side"]=side_name(f.side);
        put(lane,"end_reason",f.end_reason);
        put(lane,"start_s",f.start_s,2);put(lane,"progress_m",f.progress_m,2);put(lane,"provider_s",f.provider_s,2);
        put(lane,"distance_m",f.distance_m,3);put(lane,"remaining_m",f.remaining_m,1);put(lane,"width_m",f.width_m,2);
    }
    put(lane,"problem",f.lane_problem);
    put(lane,"file_problem",f.file_problem);
    if(f.files_checked) {
        nlohmann::json files=nlohmann::json::object();
        const char* names[3]={"left","main","right"};
        for(size_t i=0;i<3;++i) files[names[i]]=f.file_path_id[i]?nlohmann::json(f.file_path_id[i]):nlohmann::json(nullptr);
        lane["files"]=std::move(files);
    }
    out["lane"]=std::move(lane);
    if(f.request || f.changing || !f.waiting.empty() || (f.planner_signal && *f.planner_signal)) {
        nlohmann::json change={{"request",f.request},{"changing",f.changing}};
        put(change,"waiting",f.waiting);
        if(f.planner_signal) change["planner_signal"]=*f.planner_signal;
        out["lane_change"]=std::move(change);
    }
    if(f.stop) {
        nlohmann::json stop={{"reason",stop_reason_name(f.stop_reason)},{"path_id",f.stop_path_id},{"on_path",f.stop_on_path},{"held",f.stop_held}};
        if(f.stop_prefab) stop["prefab"]=detail::hex(f.stop_prefab);
        if(f.stop_reason==stop_reason::traffic_light || f.stop_reason==stop_reason::barrier) stop["number"]=f.stop_number;
        put(stop,"s",f.stop_s,2);put(stop,"ahead_m",f.stop_ahead_m,1);put(stop,"line_m",f.stop_line_m,1);
        out["stop"]=std::move(stop);
    }
    if(f.autopilot) {
        nlohmann::json pilot={{"source",f.pilot_source.empty()?"none":f.pilot_source},{"started",f.pilot_started}};
        put(pilot,"limit_mps",f.pilot_limit_mps,2);
        if(f.pilot_capped) pilot["capped"]=true;
        put(pilot,"start",f.pilot_start);put(pilot,"wait",f.pilot_wait);put(pilot,"arrival",f.pilot_arrival);
        put(pilot,"arrival_at",f.pilot_arrival_at);put(pilot,"unsteered",f.pilot_unsteered);
        if(!f.pilot_steps.empty()) pilot["steps"]=f.pilot_steps;
        out["autopilot"]=std::move(pilot);
    }
    nlohmann::json timing=nlohmann::json::object();
    put(timing,"frame_ms",f.frame_ms,3);put(timing,"frame_ms_max",f.frame_ms_max,3);put(timing,"debug_ms",f.debug_ms,3);
    put(timing,"rig_path_ms",f.rig_path_ms,3);
    if(!timing.empty()) out["timing"]=std::move(timing);
    return out;
}

std::string winner_text(const Frame& f) {
    char text[200];
    const auto kmh=[](double v) {return std::isfinite(v)?int(std::lround(v*3.6)):-1;};
    if(f.winner.empty()) return "none";
    const auto vehicle=[&] {
        if(!f.vehicle_id) return std::string("lead");
        std::snprintf(text,sizeof text,"lead %llu %.0f m ahead at %d km/h",static_cast<unsigned long long>(*f.vehicle_id),f.vehicle_gap,kmh(f.vehicle_speed));
        return std::string(text);
    };
    if(f.winner=="lead") {
        auto what=vehicle();
        if(!f.mpc && f.caps.applied(Lead)) what+=", target "+std::to_string(kmh(f.caps.mps[Lead]))+" km/h";
        return what;
    }
    if(f.winner=="emergency")
        return "emergency ("+(f.lead==LeadKind::Vehicle?vehicle():f.lead==LeadKind::None?std::string("no lead"):std::string(lead_name(f.lead)))+")";
    if(f.winner=="lane_end") {
        std::snprintf(text,sizeof text,"lane end in %.0f m (path %lld revision %lld%s%s)",f.remaining_m,f.path_id,f.revision,f.end_reason.empty()?"":", ",f.end_reason.c_str());
        return text;
    }
    if(f.winner=="stop_line" && f.zone_override) {
        std::snprintf(text,sizeof text,"우회 대기 정지 위치까지 %.1f m",f.zone_hold_m);
        return text;
    }
    if(f.winner=="stop_line" && f.turn_wait) {
        const std::string what=f.prediction.is_object()?f.prediction.value("what",std::string("turn")):std::string("turn");
        std::snprintf(text,sizeof text,"%s wait line in %.0f m",what.c_str(),f.turn_line_m);
        return text;
    }
    if(f.winner=="stop_line") {
        std::string key=detail::hex(f.stop_prefab);
        if(f.stop_reason==stop_reason::traffic_light || f.stop_reason==stop_reason::barrier) key+=":"+std::to_string(f.stop_number);
        std::snprintf(text,sizeof text,"stop line (%s %s) in %.0f m",stop_reason_name(f.stop_reason),key.c_str(),f.stop_line_m);
        return text;
    }
    for(int c=0;c<cap_count;++c) if(f.winner==cap_names[size_t(c)]) {
        std::string what=f.winner;
        if(c==Junction && !f.junction_prefab.empty()) what+=" "+f.junction_prefab;
        if(c==LimitPreview && std::isfinite(f.preview_limit_mps)) what+=" (limit "+std::to_string(kmh(f.preview_limit_mps))+" ahead)";
        std::snprintf(text,sizeof text,"%s %d km/h",what.c_str(),kmh(f.caps.mps[size_t(c)]));
        return text;
    }
    return f.winner;
}

} // namespace drive_debug
