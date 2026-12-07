#pragma once
// drive_speed's control frames on a grid of period: a frame starts when the game state of a new frame is in,
// within [its grid point - (period - min_spacing), its grid point + late] and at least min_spacing after the
// last frame; without new state it starts at the window's end. A frame later than the next window's start
// restarts the grid from it instead of catching up. The relay sends one game frame's topics back to back
// (vehicle, drive state, then the GT pose and traffic); once the frame's first topics are in, the start
// waits up to settle for the rest.
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <optional>

struct FramePacing {
    std::chrono::steady_clock::duration period,min_spacing,late,settle;
};

class FramePacer {
public:
    using Clock=std::chrono::steady_clock;
    FramePacer(rclcpp::Node::SharedPtr node,FramePacing pacing):node_(std::move(node)),pacing_(pacing) {}
    FramePacer(const FramePacer&)=delete;
    FramePacer& operator=(const FramePacer&)=delete;
    // Serves the node's callbacks until the next frame is due and returns its start. fresh(since): the
    // state of a frame that arrived after since is in; complete(): the rest of that frame is in too. The
    // first call returns at once, after the callbacks already waiting.
    template<class Fresh,class Complete>
    Clock::time_point wait(const Fresh& fresh,const Complete& complete) {
        const Added added(executor_,node_);
        executor_.spin_some();
        if(!last_) return start(Clock::now());
        const auto last=*last_;
        const auto earliest=std::max(last+pacing_.min_spacing,grid_-(pacing_.period-pacing_.min_spacing));
        std::optional<Clock::time_point> fresh_at;
        for(;;) {
            const auto now=Clock::now();
            if(!fresh_at && fresh(last)) fresh_at=now;
            auto due=grid_+pacing_.late;
            if(fresh_at) due=std::min(due,std::max(earliest,complete()?*fresh_at:*fresh_at+pacing_.settle));
            if(now>=due) return start(now);
            executor_.spin_once(due-now);
        }
    }
private:
    Clock::time_point start(Clock::time_point now) {
        grid_=last_ && now<grid_+pacing_.min_spacing?grid_+pacing_.period:now+pacing_.period;
        return *(last_=now);
    }
    struct Added {
        rclcpp::executors::SingleThreadedExecutor& executor;const rclcpp::Node::SharedPtr& node;
        Added(rclcpp::executors::SingleThreadedExecutor& e,const rclcpp::Node::SharedPtr& n):executor(e),node(n) {executor.add_node(node,false);}
        ~Added() {executor.remove_node(node,false);}
        Added(const Added&)=delete;
        Added& operator=(const Added&)=delete;
    };
    rclcpp::Node::SharedPtr node_;
    FramePacing pacing_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    std::optional<Clock::time_point> last_;
    Clock::time_point grid_{};   // the next frame's grid point
};
