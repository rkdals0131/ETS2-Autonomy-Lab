#pragma once
// The planner's MPPI child (apps/sim/python/traj_policy.py mppi, the same process and line protocol as
// sim_city --traj-policy) on a thread of its own: the planner's tick offers the newest scene and never
// waits; the thread sends the newest scene it has whenever the child is free (older ones are dropped) and
// hands every answer, with its solve time, to the publish callback as control/mppi_drive.hpp's answer
// message. The child starts with the object, before the first scene, so that its warm-up (traj_policy.py
// mppi solves its warm-up scenes before it reads a line) is done by then. A child that exits or does not
// start is reported ("child" message) and started again after restart_s, scenes or not. Scenes are offered at
// the planner's 10 Hz; a child slower than that answers every other one.
#include "planning/line_process.hpp"
#include <nlohmann/json.hpp>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

class MppiChild {
public:
    struct Settings {
        std::string command;   // the whole command line
        std::string log_file;  // the child's stderr; ".<n>" before the extension from the second start on
        std::string mode;      // "shadow" or "drive", put in every answer
        double restart_s=5;
    };
    using Publish=std::function<void(const nlohmann::json&)>;
    using Clock=std::function<int64_t()>;   // steady nanoseconds
    MppiChild(Settings settings,Publish publish,Clock clock);
    ~MppiChild();
    MppiChild(const MppiChild&)=delete;MppiChild& operator=(const MppiChild&)=delete;
    // The newest scene and its steady time; replaces one not yet sent.
    void offer(nlohmann::json scene,int64_t stamp_ns);
    struct Counts {uint64_t offered=0,sent=0,answered=0,dropped=0,failed=0,starts=0;};
    Counts counts() const;
    // The answer message for one exchange (pure: the tests use it): the child's answer line, the scene's steady
    // time and t, the steady times it was sent and answered (solve_ms: sent to answered; latency_ms: the scene's
    // time to answered, the wait for a busy child included); pose: the scene's "pose" (the frame of the answer's "traj"),
    // put in the message when not null.
    static nlohmann::json answer_message(const std::string& line,int64_t stamp_ns,double t,int64_t sent_ns,int64_t answered_ns,const std::string& mode,
                                         const nlohmann::json& pose=nullptr);
private:
    void run();
    bool start();
    Settings settings_;Publish publish_;Clock clock_;
    mutable std::mutex mutex_;std::condition_variable wake_;
    std::optional<std::pair<nlohmann::json,int64_t>> pending_;
    bool stop_=false;
    std::shared_ptr<LineProcess> process_;
    int64_t next_start_ns_=0;
    Counts counts_;
    std::thread thread_;
};
