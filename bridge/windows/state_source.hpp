#pragma once
#include "motion_sensors.hpp"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>

namespace bridge {
struct StateSample {
    json telemetry;
    MotionSample motion;
};

// Reads SDK/physics and advances sensor models independently of ROS sockets.
class StateSource {
public:
    StateSource(const VehicleProfile& vehicle,const json& settings,const std::string& core_version);
    ~StateSource();
    std::shared_ptr<const StateSample> latest() const;
    // The latest sample once it differs from `seen` (several new ones: the newest), or the
    // latest after `timeout`; wakes as soon as the reader stores a sample.
    std::shared_ptr<const StateSample> next(const std::shared_ptr<const StateSample>& seen,std::chrono::milliseconds timeout) const;
    // SDK frames the game could not put in OT_State (OT_State header's dropped count).
    uint64_t dropped() const {return dropped_.load();}
    const json& configuration() const {return configuration_;}
    // The worker ended on GameSessionChanged.
    bool game_session_changed() const {
        std::lock_guard lock(mutex_);
        if(!error_) return false;
        try {std::rethrow_exception(error_);} catch(const GameSessionChanged&) {return true;} catch(...) {return false;}
    }
private:
    MotionSensors sensors_;
    json truck_attributes_;
    json configuration_;
    mutable std::mutex mutex_;
    mutable std::condition_variable ready_;
    std::atomic<uint64_t> dropped_{0};
    std::shared_ptr<const StateSample> latest_;
    std::exception_ptr error_;
    std::jthread worker_;
};
}
