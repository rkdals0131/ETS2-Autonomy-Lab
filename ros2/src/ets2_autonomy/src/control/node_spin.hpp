#pragma once
// The callback loop of the timer-driven nodes (hud, occupancy, planner): the executor blocks until a
// message arrives or a timer is due, until the process is asked to stop.
#include "control/drive_session.hpp"
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#ifdef _WIN32
#include <timeapi.h>
#pragma comment(lib,"winmm.lib")
#endif

// Win32 timed waits (sleep_for, the executor's wait for its next timer) end on the system timer tick,
// 15.6 ms unless the process asks for a finer one; since Windows 10 2004 the request is per process.
class TimerResolution {
public:
#ifdef _WIN32
    TimerResolution():raised_(timeBeginPeriod(1)==TIMERR_NOERROR) {}
    ~TimerResolution() {if(raised_) timeEndPeriod(1);}
#endif
    TimerResolution(const TimerResolution&)=delete;
    TimerResolution& operator=(const TimerResolution&)=delete;
private:
    [[maybe_unused]] bool raised_=false;
};

// stop_check bounds how long a stop request waits when neither data nor a timer wakes the executor.
inline void spin_until_stopped(const rclcpp::Node::SharedPtr& node,const StopSignal& stop,
                               std::chrono::milliseconds stop_check=std::chrono::milliseconds(100)) {
    const TimerResolution resolution;
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while(rclcpp::ok() && !stop.requested()) executor.spin_once(stop_check);
}
