#include "drive_speed/drive_node.hpp"
#include "control/kinematic_axles.hpp"
#include <cmath>
#include <limits>

using namespace std::chrono_literals;

namespace drive_speed {

bool DriveNode::stopped() const {return stop->requested();}

uint8_t DriveNode::axes() const {const auto a=configuration.load()->axes()&~taken;return uint8_t(a|(auxiliary && (a&2)?4:0));}

void DriveNode::control(bool enabled) {epoch=drive_io::request_control(node,service,owner,enabled,epoch,enabled?axes():0);}

double DriveNode::cruise_speed(const FrameInputs& in) const {
    return in.powertrain && Clock::now()-in.powertrain_time<=1s?in.powertrain->cruise_control_mps:std::numeric_limits<double>::quiet_NaN();
}

std::array<double,2> DriveNode::rear_point(const FrameInputs& in) {
    const auto axles=kinematic_axles(in.axle_wheels,in.grounded);
    return std::array<double,2>{in.ego_x+axles.rear_x*std::cos(in.ego_yaw),in.ego_y+axles.rear_x*std::sin(in.ego_yaw)};
}

std::unique_ptr<LanePath> DriveNode::read_lane(int side) {return lane_source.read(side);}

std::pair<std::unique_ptr<LanePath>,int> DriveNode::find_lane(const FrameInputs& in) {
    if(initial.path_file.empty()) {lane_problem="no path_file";return {nullptr,0};}
    const auto [x,y]=rear_point(in);
    std::pair<std::unique_ptr<LanePath>,int> best{nullptr,0};double best_d=0;
    lane_problem.clear();
    for(const int side:{0,-1,1}) {
        std::unique_ptr<LanePath> fresh;
        try {fresh=lane_source.load(side);}
        catch(const std::exception& e) {if(!side) lane_problem=is_no_lane_error(e.what())?std::string(e.what()):std::string("lane file unusable: ")+e.what();continue;}
        const auto p=fresh->track(x,y,in.ego_yaw);
        if(p.d<=fresh->width/2 && fresh->remaining()>50) {if(!best.first || p.d<best_d) {best_d=p.d;best={std::move(fresh),side};}}
        else if(!side) lane_problem="lane file is "+std::to_string(p.d)+" m from the truck, "+std::to_string(fresh->remaining())+" m ahead";
    }
    if(best.first) lane_problem.clear();
    return best;
}

End DriveNode::ending(End end,const char* reason,std::string detail) {end_reason=reason;end_detail=std::move(detail);return end;}

std::optional<int> DriveNode::signal_lever(const FrameInputs& in,Clock::time_point now) const {
    if(!in.powertrain || now-in.powertrain_time>1s) return std::nullopt;
    return in.powertrain->turn_signal_left && in.powertrain->turn_signal_right?2:in.powertrain->turn_signal_left?-1:in.powertrain->turn_signal_right?1:0;
}

double DriveNode::signal_t(Clock::time_point now) const {return std::chrono::duration<double>(now-signal_clock).count();}

bool DriveNode::frame_fresh(Clock::time_point since) const {return live.drive_time>since && live.vehicle_time>since;}

bool DriveNode::frame_complete() const {return !ground_truth || (live.pose_time>=live.drive_time && live.traffic_time>=live.drive_time);}

void DriveNode::publish_debug(const nlohmann::json& record) const {
    std_msgs::msg::String text;text.data=record.dump();debug_topic->publish(text);
}

}  // namespace drive_speed
