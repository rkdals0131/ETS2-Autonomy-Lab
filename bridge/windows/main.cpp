#include "messages.hpp"
#include "gpu_readback.hpp"
#include "game_ipc.hpp"
#include "relay_workers.hpp"
#include "state_source.hpp"
#include "render_capture.hpp"
#include "ros_endpoint.hpp"
#include "overlay_writer.hpp"
#include <filesystem>
#include <fstream>
#include <wincodec.h>
#include <wrl/client.h>

using namespace bridge;
using namespace std::chrono_literals;
namespace fs=std::filesystem;
static std::atomic<bool> stopped{false};
static BOOL WINAPI signal_handler(DWORD) {stopped=true;return TRUE;}
int main(int argc,char** argv) {
    // The game renders synchronously; relay queues can discard old bundles.
    // Yield CPU scheduling priority to the game and the desktop.
    if(SetPriorityClass(GetCurrentProcess(),BELOW_NORMAL_PRIORITY_CLASS))
        std::cout<<"Relay CPU priority: below normal"<<std::endl;
    else std::cerr<<"Could not lower relay CPU priority: "<<GetLastError()<<std::endl;
    SetConsoleCtrlHandler(signal_handler,TRUE);
    try {
        // Relay arguments come first; anything from --ros-args on belongs to rclcpp.
        int positional=argc;
        for(int i=1;i<argc;++i) if(std::string_view(argv[i])=="--ros-args") {positional=i;break;}
        const bool input_only=positional>2 && std::string_view(argv[positional-1])=="--input-only";
        const auto arguments=positional-(input_only?1:0);
        if(arguments!=2 && arguments!=3) throw std::runtime_error("Usage: ets2_relay.exe path/to/bridge.local.json [stop-event] [--input-only]");
        Handle stop_event(arguments==3?OpenEventA(SYNCHRONIZE,FALSE,argv[2]):nullptr);
        if(arguments==3 && !stop_event.h) throw std::runtime_error("Launcher stop event unavailable");
        std::jthread stop_watch([&](std::stop_token stop){while(!stop.stop_requested()) {
            if(stop_event.h && WaitForSingleObject(stop_event.h,100)==WAIT_OBJECT_0) {stopped=true;break;}
            if(!stop_event.h) std::this_thread::sleep_for(100ms);
        }});
        const fs::path path=fs::absolute(argv[1]);std::ifstream file(path);json config;file>>config;
        const auto sensor_stage=config.value("diagnostic_sensor_stage",std::string("publish"));
        if(sensor_stage!="gpu_copy" && sensor_stage!="readback" && sensor_stage!="encode" && sensor_stage!="publish")
            throw std::runtime_error("diagnostic_sensor_stage must be gpu_copy, readback, encode or publish");
        if(sensor_stage=="gpu_copy" && !config.value("shared_gpu",true))
            throw std::runtime_error("gpu_copy profiling requires shared_gpu");
        const bool map_images=sensor_stage!="gpu_copy";
        const bool encode_sensors=sensor_stage=="encode" || sensor_stage=="publish";
        const bool publish_sensors=sensor_stage=="publish";
        std::ifstream preset(path.parent_path()/config.at("rig").get<std::string>());json rig;preset>>rig;
        const auto selected=input_only?json::array():config.value("slots",json::array({0}));
        if(!selected.empty()) (void)rig.at("truck_id").get<std::string>();
        const auto core_version=require_core_version();
        // The launcher reads the waiting line and keeps its start timeout from running out.
        const auto truck=await_truck([]{return command({{"cmd","truck_config"}});},[waits=0]() mutable {
            if(waits++%10==0) std::cout<<json{{"waiting","truck"}}.dump()<<std::endl;
            std::this_thread::sleep_for(500ms);
            return !stopped.load();
        });
        if(truck.is_null()) return 0;
        // A truck the rig was not calibrated for runs without rendered sensors (state, input and
        // the HUD stay); the 1 Hz line says why.
        std::string sensors_missing=input_only?"input-only":"";
        const auto vehicle=[&] {
            try {return resolve_vehicle(rig,truck,selected);}
            catch(const SensorMountMismatch& e) {
                std::cerr<<e.what()<<"; continuing without cameras and LiDAR"<<std::endl;
                sensors_missing=e.what();
                return resolve_vehicle(rig,truck,json::array());
            }
        }();
        rig=vehicle.rig;
        rig["ego_full_model"]=true;
        const auto base=rig.at("base_origin").get<std::array<double,3>>();
        std::ifstream lidar_file(path.parent_path()/config.value("lidar",std::string("../../ot/presets/phase1-lidar.json")));json lidar_profile;lidar_file>>lidar_profile;
        const auto patterns=lidar_patterns(rig,lidar_profile);
        const auto duration=config.value("duration_s",60.0);
        if(!std::isfinite(duration) || duration<=0) throw std::runtime_error("duration_s must be positive");
        const auto camera_hz=config.value("camera_hz",30.0),lidar_hz=config.value("lidar_hz",10.0);
        const auto lidar_range_hz=config.value("lidar_range_hz",2.0),lidar_range_still_hz=config.value("lidar_range_still_hz",0.5);
        const auto preview_hz=config.value("preview_hz",10.0);
        const auto preview_still_hz=config.value("preview_still_hz",preview_hz);
        const auto preview_stride=config.value("lidar_preview_stride",4u);
        // true until a stack localization publishes odom->base_link (docs/19 D3).
        const bool gt_localization_tf=config.value("gt_localization_tf",true);
        if(!std::isfinite(preview_hz) || preview_hz<=0 || !preview_stride)
            throw std::runtime_error("Preview rate and LiDAR preview stride must be positive");
        if(!std::isfinite(preview_still_hz) || preview_still_hz<0)
            throw std::runtime_error("preview_still_hz must be non-negative");
        if(!std::isfinite(camera_hz) || camera_hz<=0 || !std::isfinite(lidar_hz) || lidar_hz<=0 || lidar_hz>camera_hz)
            throw std::runtime_error("Rates require 0 < lidar_hz <= camera_hz");
        if(!std::isfinite(lidar_range_hz) || lidar_range_hz<=0 || !std::isfinite(lidar_range_still_hz) || lidar_range_still_hz<0)
            throw std::runtime_error("lidar_range_hz must be positive and lidar_range_still_hz non-negative");
        const auto owner=uuid_string();
        command({{"cmd","lease"},{"action","claim"},{"owner",owner}});
        struct Lease {std::string owner;~Lease(){try{command({{"cmd","lease"},{"action","release"},{"owner",owner}});}catch(const std::exception& e){std::cerr<<"Lease cleanup: "<<e.what()<<std::endl;}}} lease{owner};
        std::atomic<bool> lease_ok{true};
        std::jthread keepalive([&](std::stop_token stop){while(!stop.stop_requested()) {
            try {command({{"cmd","lease"},{"action","heartbeat"},{"owner",owner}});}
            catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;lease_ok=false;break;}
            for(int i=0;i<10 && !stop.stop_requested();++i) std::this_thread::sleep_for(50ms);
        }});
        const auto owned=[&](json request){request["owner"]=owner;return command(std::move(request));};
        owned({{"cmd","tier"},{"value",1}});
        StateSource source(vehicle,config,core_version);
        // HUD path: the stack's base_link path becomes world with the relay's own
        // SDK pose history; the core draws it (docs/24).
        PoseHistory poses;OverlayWriter overlay_writer;
        std::mutex overlay_mutex;std::string overlay_reason;
        RosEndpoint ros(argc,argv,owned,[&](const OverlayMarks& marks) {
            // The ROS executor thread: nothing may escape (it would end the relay).
            std::string reason;
            try {overlay_writer.write(overlay_content(marks,poses,&reason));}
            catch(const std::exception& e) {reason=std::string("overlay write failed: ")+e.what();}
            std::lock_guard lock(overlay_mutex);overlay_reason=std::move(reason);
        });
        const auto run=[&](double remaining) {
        struct DriveEnd {std::function<json(json)> control;~DriveEnd(){try{control({{"cmd","drive"},{"action","disconnect"}});}catch(...) {}}} drive_end{owned};
        const auto session=uuid_string();
        Handle reader(CreateMutexW(nullptr,FALSE,L"Local\\OT_Bundles_Reader"));
        const auto acquired=reader.h?WaitForSingleObject(reader.h,0):WAIT_FAILED;
        if(acquired!=WAIT_OBJECT_0 && acquired!=WAIT_ABANDONED) throw std::runtime_error("Another bundle reader is active");
        struct ReaderEnd {HANDLE h;~ReaderEnd(){ReleaseMutex(h);}} reader_end{reader.h};
        if(!lease_ok || stopped) return false;
        RenderCapture capture(owned,rig,patterns,config);
        std::atomic<uint64_t> stream_id{0};
        std::atomic<bool> capture_active{false};
        std::atomic<uint64_t> dropped{0},sent{0},bytes_sent{0};Latency copy_time,encode_time,send_time,encode_wait,send_wait;
        std::atomic<uint64_t> consumed{0},encoded{0},encoded_bytes{0};
        // LiDAR scans left out of a bundle because their source views came from different frames.
        std::atomic<uint64_t> mixed_frame_lidars{0};
        LatestQueue<SensorBundle> read_queue;LatestQueue<Packet> send_queue;ReadBuffers read_buffers;
        std::mutex capture_access;
        Workers workers;
        workers.wake_on_stop([&]{read_queue.close();send_queue.close();});
        workers.start([&]{
            auto fixed=static_messages(rig,patterns,session,source.configuration());add_sensor_configuration(fixed,source.configuration());ros.publish(fixed);
            uint64_t diagnostic_time=0,last_stamp=0,last_frame=0,last_gnss_us=0;
            std::shared_ptr<const StateSample> seen;
            // Gameplay events from this session on (the core's steady clock is this host's).
            GameEventPublisher game_events(static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count()));
            // The job, truck and trailer configurations (latched, on change) and the slow status.
            ConfigPublisher configs([](const char* cmd){return command({{"cmd",cmd}});},base);
            StatusPublisher status;
            // The job's spots and the job trailer (core 0.70.0, Tier 1), latched, on change.
            JobTargetPublisher job_target;
            while(workers.alive) {Packet packet{{{"session",session}}, {}};
                // Wakes when StateSource stores a sample (the newest wins), or after 20 ms for the
                // 1 Hz diagnostics and shutdown; the frame check skips a sample already sent.
                seen=source.next(seen,20ms);
                if(const auto& sample=seen) {
                    const auto& telemetry=sample->telemetry;
                    const auto frame=telemetry.at("frame_id").get<uint64_t>();
                    if(frame!=last_frame) {
                        last_frame=frame;last_stamp=telemetry.at("paused_simulation_time_us").get<uint64_t>();
                        packet=state_messages(telemetry,session,base,gt_localization_tf);append_motion_messages(packet,sample->motion,*ros.demand(),last_gnss_us);
                        game_events.append(packet,telemetry);
                        status.append(packet,telemetry,ticks());
                        job_target.append(packet,telemetry);
                        if(const auto pose=engine_base_pose(telemetry,base)) poses.push(last_stamp,*pose);
                    }
                    // Also between new frames, so a finished fetch is published while paused.
                    configs.append(packet,telemetry,ticks());
                }
                if(ticks()-diagnostic_time>=1000) {add_diagnostics(packet,{{"stamp_us",last_stamp},{"sent_bundles",sent.load()},{"bytes",bytes_sent.load()},
                    {"queue_dropped",dropped.load()},{"state_dropped",source.dropped()},{"mixed_frame_lidars",mixed_frame_lidars.load()},{"capture_active",capture_active.load()},{"drive_commands",ros.diagnostics()},{"slow_publishes",ros.publish_stats()},
                    {"game_events",game_events.status()},{"configurations",configs.status()},{"status_published",status.published()},{"job_target",job_target.status()},{"copy_elapsed",copy_time.snapshot()},{"encode_wait",encode_wait.snapshot()},{"encode_elapsed",encode_time.snapshot()},{"send_wait",send_wait.snapshot()},{"send_elapsed",send_time.snapshot()}});diagnostic_time=ticks();}
                if(!packet.data.empty()) ros.publish(packet);}
        });
        // The core signals no event for OT_Bundles: its stream worker publishes finished bundles
        // from a 2 ms loop, and the mapping appears with the first bundle.
        workers.start([&]{std::unique_ptr<Mapping> mapping;Bytes bytes;GpuReadback gpu;PollTimer timer;while(workers.alive) {
            std::unique_lock access(capture_access);
            if(!mapping || !mapping->available()) mapping=std::make_unique<Mapping>(true);
            bool got=false;
            if(mapping->available()) {if(bytes.empty()) bytes=read_buffers.take();const auto begin=microseconds();
                if((got=mapping->read(bytes))) {
                    auto bundle=decode_bundle(std::move(bytes));
                    if(bundle.manifest.at("stream_id")==stream_id.load()) {
                        gpu.read(bundle,mapping->producer(),map_images);copy_time.add(begin);++consumed;
                        if(encode_sensors) {
                            SensorBundle retired;
                            if(read_queue.push(std::move(bundle),&retired)) ++dropped;read_buffers.put(std::move(retired.data));
                        } else read_buffers.put(std::move(bundle.data));
                    } else read_buffers.put(std::move(bundle.data));
                }}
            const bool mapped=mapping->available();
            access.unlock();
            if(!got) timer.sleep(mapped?2ms:20ms);
        }});
        if(encode_sensors) workers.start([&]{const auto hr=CoInitializeEx(nullptr,COINIT_MULTITHREADED);if(FAILED(hr)) throw std::runtime_error("COM worker initialization failed");
            struct ComEnd{~ComEnd(){CoUninitialize();}} com;
            Microsoft::WRL::ComPtr<IWICImagingFactory> imaging;
            if(FAILED(CoCreateInstance(CLSID_WICImagingFactory,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&imaging)))) throw std::runtime_error("WIC initialization failed");
            LidarBeamPublisher beams;MotionSchedule range_schedule(lidar_range_hz,lidar_range_still_hz);
            PreviewSchedule preview_schedule(preview_hz,preview_still_hz);
            while(workers.alive) {SensorBundle bundle;uint64_t pushed_us{};if(read_queue.pop_wait(bundle,100ms,&pushed_us)) {
                encode_wait.add(pushed_us);
                const auto demand=ros.demand();
                if(publish_sensors) {
                    Packet latched{{{"session",session}},{}};beams.append(latched,bundle,*demand);
                    if(!latched.data.empty()) ros.publish(latched);
                }
                const auto begin=microseconds();auto packet=sensor_messages(bundle,session,*demand,dropped,stream_id,rig,imaging.Get(),preview_stride,&range_schedule,&preview_schedule);
                encode_time.add(begin);read_buffers.put(std::move(bundle.data));
                if(const auto mixed=packet.meta.find("mixed_frame_lidars");mixed!=packet.meta.end()) mixed_frame_lidars+=mixed->size();
                if(!packet.data.empty()) {++encoded;encoded_bytes+=packet.data.size();
                    if(publish_sensors && send_queue.push(std::move(packet))) ++dropped;}
            }}
        });
        workers.start([&]{while(workers.alive) {
            Packet packet;uint64_t pushed_us{};
            if(send_queue.pop_wait(packet,100ms,&pushed_us)) {send_wait.add(pushed_us);if(packet.meta.at("native_stream")!=stream_id.load()) continue;
                const auto begin=microseconds();ros.publish(packet);send_time.add(begin);++sent;bytes_sent+=packet.data.size();}
        }});
        const auto start=ticks();uint64_t report=0;Demand previous_demand;json outputs=json::object();bool overlay_was=false;
        while(workers.alive && !stopped && lease_ok && ticks()-start<remaining*1000) {
            const auto requested=ros.demand();
            if(*requested!=previous_demand) {
                outputs=capture_outputs(rig,patterns,*requested);
                // Traffic (with AI trailers) and semaphores are read only while someone subscribes.
                owned({{"cmd","traffic_observation"},{"enabled",requested->contains("/ets2/ground_truth/traffic")},
                       {"semaphores",requested->contains("/ets2/ground_truth/semaphores")}});
                previous_demand=*requested;
            }
            {
                std::lock_guard access(capture_access);
                const bool overlay=ros.overlay_wanted();
                const auto next=capture.reconcile(ros.capture_wanted(),outputs,remaining-(ticks()-start)/1000.0,overlay);
                if(next!=stream_id) {stream_id=next;read_queue.clear();send_queue.clear();}
                capture_active=capture.active();
                // A path left behind by a stopped publisher must not reappear later.
                if(overlay_was && !overlay) overlay_writer.clear();
                overlay_was=overlay;
            }
            if(ticks()-report>=1000) {
                // The launcher reads this line; ACC/LCC ownership comes from the same SDK sample.
                json drive=nullptr,paused=nullptr;
                if(const auto sample=source.latest()) {
                    paused=sample->telemetry.value("paused",false);
                    if(sample->telemetry.contains("drive")) {
                        const auto& d=sample->telemetry.at("drive");
                        drive={{"armed",d.value("armed",false)},{"axes",d.value("axes",0u)},{"reason",d.value("reason",std::string{})}};
                    }
                }
                std::cout<<json{{"elapsed_ms",ticks()-start},{"sent_bundles",sent.load()},{"bytes",bytes_sent.load()},
                {"session",session},{"capture_active",capture_active.load()},{"demand_topics",requested->size()},{"paused",paused},{"drive",drive},
                {"diagnostic_sensor_stage",sensor_stage},
                {"sensors",{{"available",sensors_missing.empty()},{"reason",sensors_missing},{"enabled",ros.sensors_enabled()}}},{"consumed_bundles",consumed.load()},
                {"overlay",{{"active",capture.overlay_active()},{"writer",overlay_writer.status()},
                    {"last_reason",[&]{std::lock_guard lock(overlay_mutex);return overlay_reason;}()}}},
                {"encoded_bundles",encoded.load()},{"encoded_bytes",encoded_bytes.load()},
                {"camera_hz",camera_hz},{"lidar_hz",lidar_hz},{"preview_hz",preview_hz},{"preview_still_hz",preview_still_hz},
                {"queue_dropped",dropped.load()},{"state_dropped",source.dropped()},{"mixed_frame_lidars",mixed_frame_lidars.load()},{"drive_commands",ros.diagnostics(false)},{"slow_publishes",ros.publish_stats()},
                {"copy_elapsed",copy_time.snapshot()},{"encode_wait",encode_wait.snapshot()},{"encode_elapsed",encode_time.snapshot()},
                {"send_wait",send_wait.snapshot()},{"send_elapsed",send_time.snapshot()}}.dump()<<std::endl;report=ticks();}
            std::this_thread::sleep_for(20ms);
        }
        workers.stop();
        if(workers.fatal && source.game_session_changed()) throw GameSessionChanged("Relay session ended: the game session changed");
        if(workers.fatal) throw std::runtime_error("Relay session ended on a data or game error; explicit restart required");
        return true;
        };
        run(duration);
        return lease_ok?0:1;
    } catch(const SensorMountMismatch& e) {std::cerr<<e.what()<<std::endl;return 2;}
    catch(const GameSessionChanged& e) {std::cerr<<e.what()<<std::endl;return 3;}
    catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;return 1;}
}
