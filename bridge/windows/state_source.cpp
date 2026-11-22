#include "state_source.hpp"
#include "game_ipc.hpp"
#include "windows_support.hpp"
#include <chrono>
#include <iostream>

namespace bridge {
StateSource::StateSource(const VehicleProfile& vehicle,const json& settings,const std::string& core_version):
    sensors_(vehicle,settings),truck_attributes_(vehicle.truck_attributes),configuration_(sensors_.configuration()) {
    configuration_["sensor_session"]=uuid_string();
    configuration_["core_version"]=core_version;
    configuration_["msgs_version"]=msgs_version;
    configuration_["vehicle"]=vehicle.configuration;
    worker_=std::jthread([this](std::stop_token stop) {
        try {
            // OT_State is a consuming single-reader ring: a second reader would take frames from
            // this one. Tools (otpy StateReader) hold the same named mutex. It is owned by the
            // thread that acquires it, so this worker releases it when it ends.
            Handle reader(CreateMutexW(nullptr,FALSE,L"Local\\OT_State_Reader"));
            const auto acquired=reader.h?WaitForSingleObject(reader.h,0):WAIT_FAILED;
            if(acquired!=WAIT_OBJECT_0 && acquired!=WAIT_ABANDONED)
                throw std::runtime_error("Another OT_State reader is running (Local\\OT_State_Reader is held, e.g. by ot.cmd watch or a sysid script); stop it before starting the relay");
            struct ReaderEnd {HANDLE h;~ReaderEnd(){ReleaseMutex(h);}} reader_end{reader.h};
            Mapping mapping(false);
            if(!mapping.available()) throw std::runtime_error("SDK shared state unavailable");
            // Poll OT_State every 1 ms; the game offers no event to wait on. sleep_for rounds up
            // to the system timer resolution (15.6 ms by default, and nothing here raises it);
            // a high-resolution waitable timer keeps the period without timeBeginPeriod.
            HANDLE raw=CreateWaitableTimerExW(nullptr,nullptr,CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,TIMER_ALL_ACCESS);
            if(!raw) raw=CreateWaitableTimerExW(nullptr,nullptr,0,TIMER_ALL_ACCESS); // before Windows 10 1803
            Handle timer(raw);
            if(!timer.h) throw std::runtime_error("Cannot create the SDK state poll timer");
            LARGE_INTEGER period{};period.QuadPart=-10000; // 1 ms, relative, in 100 ns
            uint64_t last_stamp=0,last_frame=0;
            Bytes bytes;
            while(!stop.stop_requested()) {
                dropped_=mapping.dropped();
                if(mapping.read(bytes)) {
                    auto telemetry=json::parse(bytes);
                    const auto time=telemetry.at("paused_simulation_time_us").get<uint64_t>();
                    const auto frame=telemetry.at("frame_id").get<uint64_t>();
                    if(last_frame && (time<last_stamp || (telemetry.at("timer_flags").get<uint32_t>()&1)))
                        throw GameSessionChanged("SDK clock restarted (a save loaded); a new relay session starts");
                    if(frame!=last_frame) {
                        // The game sends the truck configuration again by itself (job market, delivery
                        // and service screens, 2026-10-21): the same truck keeps the session; another
                        // truck or other geometry still needs a restart (MotionSensors throws).
                        const auto generation=telemetry.at("truck_generation").get<uint64_t>();
                        for(int attempt=0;generation!=sensors_.generation() && attempt<5;++attempt) {
                            const auto truck=command({{"cmd","truck_config"}});
                            if(truck.at("truck_generation").get<uint64_t>()==generation) {
                                if(truck.at("attributes")==truck_attributes_) {
                                    sensors_.accept_generation(generation);
                                    std::cerr<<"Truck configuration sent again (generation "<<generation<<"), same truck; session continues"<<std::endl;
                                }
                                break;
                            }
                            std::this_thread::sleep_for(std::chrono::milliseconds(50));
                        }
                        auto sample=std::make_shared<StateSample>();
                        sample->motion=sensors_.update(telemetry);
                        sample->telemetry=std::move(telemetry);
                        last_frame=frame;last_stamp=time;
                        {std::lock_guard lock(mutex_);latest_=std::move(sample);}
                        ready_.notify_all();
                    }
                }
                if(!SetWaitableTimer(timer.h,&period,0,nullptr,nullptr,FALSE) || WaitForSingleObject(timer.h,INFINITE)!=WAIT_OBJECT_0)
                    throw std::runtime_error("SDK state poll timer failed");
            }
        } catch(...) {{std::lock_guard lock(mutex_);error_=std::current_exception();}ready_.notify_all();}
    });
}
StateSource::~StateSource() {
    worker_.request_stop();
    if(worker_.joinable()) worker_.join();
}
std::shared_ptr<const StateSample> StateSource::latest() const {
    std::lock_guard lock(mutex_);
    if(error_) std::rethrow_exception(error_);
    return latest_;
}
std::shared_ptr<const StateSample> StateSource::next(const std::shared_ptr<const StateSample>& seen,std::chrono::milliseconds timeout) const {
    std::unique_lock lock(mutex_);
    ready_.wait_for(lock,timeout,[&]{return error_ || latest_!=seen;});
    if(error_) std::rethrow_exception(error_);
    return latest_;
}
}
