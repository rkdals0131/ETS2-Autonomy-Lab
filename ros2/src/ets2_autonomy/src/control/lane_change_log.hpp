#pragma once
// drive_speed's record of each lane change: who asked (the driver's lever, the planner's tree, the neural policy's lever), when
// the planner asked, when the turn signal went on, when the lane in use switched (the turn signal lane change's
// start, or the truck re-found in the lane on that side while the neural policy drives) and how it ended. One log line per
// event, one summary line per change, and the open change for the debug record.
#include <nlohmann/json.hpp>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

namespace lane_change_log {

enum class By {Driver,Tree,Neural};
inline const char* by_name(By b) {return b==By::Driver?"driver":b==By::Tree?"tree":"neural";}

// One frame's facts. planner: the planner's lane change request (-1/1; 0 none or a junction's turn signal);
// planner_neural: the neural policy's lever (the newest answer in drive mode) is that side; lever: the game's lever (-1, 0, 1);
// lever_by: who set it (TurnSignalControl::by: 1 the driver, 2 the assistance); started: the turn signal lane
// change started (the lane in use is its target); changing: the side of the change under way (0 none); refound: the side of the lane the truck was re-found in while
// the neural policy drives (0 none); ended: the side of the change that ended (LaneChangeRequest::finish), interrupted how;
// withdrawn: the lever went off while the request waited.
struct Frame {
    double t=0;int planner=0;bool planner_neural=false;int lever=0,lever_by=0;
    bool started=false;int changing=0,refound=0,ended=0;bool interrupted=false,withdrawn=false;
};

class Log {
public:
    struct Change {int side=0;By by=By::Tree;double asked=NAN,lever_on=NAN,switched=NAN;std::string how;};
    const std::optional<Change>& open() const {return open_;}
    // The log lines of this frame's events.
    std::vector<std::string> update(const Frame& f) {
        std::vector<std::string> lines;
        if(f.planner!=closed_ && f.lever!=closed_) closed_=0;
        if(!open_) {
            if(f.planner && f.planner!=closed_) {
                open_=Change{f.planner,f.planner_neural?By::Neural:By::Tree,f.t};
                lines.push_back("Lane change asked: "+side(f.planner)+" by "+asker(open_->by));
            } else if(f.lever && f.lever_by==1 && f.lever!=closed_) {
                open_=Change{f.lever,By::Driver,f.t,f.t};
                lines.push_back("Lane change asked: "+side(f.lever)+" by the driver's turn signal");
            }
        }
        if(!open_) return lines;
        auto& c=*open_;
        const std::string head="Lane change "+side(c.side)+" by "+asker(c.by)+": ";
        if(std::isnan(c.lever_on) && f.lever==c.side) {
            c.lever_on=f.t;
            lines.push_back(head+"turn signal on, "+after(f.t,c.asked)+" after the request");
        }
        if(std::isnan(c.switched) && (f.started || f.refound==c.side)) {
            c.switched=f.t;
            lines.push_back(head+"lane in use switched to the target lane ("+(f.started?"the change started":"the truck re-found in it while the neural policy drives")+"), "
                            +after(f.t,std::isnan(c.lever_on)?c.asked:c.lever_on)+" after the turn signal");
        }
        std::string end;
        if(f.ended==c.side) end=f.interrupted?"interrupted":"done";
        else if(f.withdrawn && std::isnan(c.switched)) end="withdrawn";
        else if(!f.planner && !f.lever && f.changing!=c.side) end=std::isnan(c.switched)?"not made":"done";
        if(!end.empty()) {
            c.how=end;
            std::string text=head+end+"; asked at "+number(c.asked)+" s, turn signal "+(std::isnan(c.lever_on)?"never":"+"+after(c.lever_on,c.asked))
                             +", lane switched "+(std::isnan(c.switched)?"never":"+"+after(c.switched,c.asked))+", ended +"+after(f.t,c.asked);
            lines.push_back(std::move(text));
            closed_=f.planner==c.side || f.lever==c.side?c.side:0;open_.reset();
        }
        return lines;
    }
    // The open change (null without one).
    nlohmann::json json() const {
        if(!open_) return nullptr;
        const auto& c=*open_;
        const auto t=[](double v) {return std::isnan(v)?nlohmann::json(nullptr):nlohmann::json(std::round(v*100)/100);};
        return {{"side",c.side},{"by",by_name(c.by)},{"asked",t(c.asked)},{"lever_on",t(c.lever_on)},{"switched",t(c.switched)}};
    }
private:
    std::optional<Change> open_;
    int closed_=0;   // the side of the change that just ended, until neither the planner nor the lever is on it
    static std::string side(int s) {return s<0?"left":"right";}
    static std::string asker(By b) {return b==By::Driver?"the driver":b==By::Tree?"the planner's tree":"the neural policy";}
    static std::string number(double v) {char b[32];std::snprintf(b,sizeof b,"%.2f",v);return b;}
    static std::string after(double t,double from) {return number(t-from)+" s";}
};

} // namespace lane_change_log
