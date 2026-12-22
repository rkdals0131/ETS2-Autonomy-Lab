#pragma once
#include <string>
#include <string_view>
#include <vector>

namespace bridge {
// ets2_msgs/package.xml version whose layouts the relay serializes (checked by tests/topics_test).
inline constexpr std::string_view msgs_version="0.11.0";
// state: reliable, published from the SDK-frame path. latched: transient local. depth: history
// (0: 1 latched, 3 otherwise).
struct Topic {std::string name,type;bool state=false,latched=false;size_t depth=0;};
inline std::vector<Topic> topics() {
    std::vector<Topic> result{
        {"/clock","rosgraph_msgs/msg/Clock",true},
        {"/ets2/vehicle/state","ets2_msgs/msg/VehicleState",true},
        {"/ets2/vehicle/actuation","ets2_msgs/msg/ActuationState",true},
        {"/ets2/vehicle/powertrain","ets2_msgs/msg/PowertrainState",true},
        {"/ets2/drive/state","ets2_msgs/msg/DriveState",true},
        {"/ets2/imu/data_raw","sensor_msgs/msg/Imu",true},
        {"/ets2/wheels/state","ets2_msgs/msg/WheelState",true},
        {"/ets2/wheels/odometry","nav_msgs/msg/Odometry",true},
        {"/ets2/gnss/fix","sensor_msgs/msg/NavSatFix",true},
        {"/ets2/sensors/config","std_msgs/msg/String",true,true},
        {"/ets2/ground_truth/ego/pose","geometry_msgs/msg/PoseStamped",true},
        {"/ets2/ground_truth/trailer/pose","geometry_msgs/msg/PoseStamped",true},
        {"/ets2/ground_truth/traffic","ets2_msgs/msg/TrafficState",true},
        {"/ets2/ground_truth/semaphores","ets2_msgs/msg/SemaphoreState",true},
        // SDK gameplay events (fines, tolls, ferries, jobs) as JSON lines, each once; several can
        // come in one SDK frame, so a deeper history (core 0.67.0 with loader 0.49.0).
        {"/ets2/game/events","std_msgs/msg/String",true,false,50},
        // SDK configurations, latched and published when they change: the job (B1), the truck's
        // fifth wheel, the trailers' kingpins and wheels, the shifter type (A7, A21, A26).
        {"/ets2/game/job","ets2_msgs/msg/JobInfo",true,true},
        // The current job's parking spots and the job trailer read from the game's memory (core
        // 0.70.0, Tier 1), latched and published when they change (docs/42 C6, P5-2).
        {"/ets2/game/job_target","ets2_msgs/msg/JobTarget",true,true},
        {"/ets2/vehicle/configuration","ets2_msgs/msg/VehicleConfiguration",true,true},
        // The truck's and each trailer's bounding box about its own origin (core 0.75.0, Tier 1), JSON.
        {"/ets2/vehicle/boxes","std_msgs/msg/String",true,true},
        // Every SDK frame: each trailer's connection, pose, motion, damage and wear (A22, A23, A27).
        {"/ets2/vehicle/trailers","ets2_msgs/msg/TrailerState",true},
        // Every 100 ms and on each switch: wear, lamps, engine, fuel warnings, navigation, game time
        // (A8, A9, A11, A12, A13, A28, A29, C3).
        {"/ets2/vehicle/status","ets2_msgs/msg/VehicleStatus",true},
        {"/diagnostics","diagnostic_msgs/msg/DiagnosticArray",true},
        {"/tf_static","tf2_msgs/msg/TFMessage",true,true},
        // Reliable: the SDK-frame path publishes world TF; render bundles add the cabin frame.
        {"/tf","tf2_msgs/msg/TFMessage",true},
        {"/ets2/frame_info","ets2_msgs/msg/FrameInfo"},
        {"/ets2/frame_info/exposure","ets2_msgs/msg/FrameExposure"}};
    for(const auto* name:{"C_FN","C_FW","C_RL","C_RR"}) {
        const std::string base=std::string("/ets2/camera/")+name;
        result.push_back({base+"/image_raw","sensor_msgs/msg/Image"});
        result.push_back({base+"/depth/image_raw","sensor_msgs/msg/Image"});
        result.push_back({base+"/camera_info","sensor_msgs/msg/CameraInfo"});
        result.push_back({base+"/preview/image/compressed","sensor_msgs/msg/CompressedImage"});
        result.push_back({base+"/preview/camera_info","sensor_msgs/msg/CameraInfo"});
        result.push_back({base+"/perception/image_raw","sensor_msgs/msg/Image"});
        result.push_back({base+"/perception/camera_info","sensor_msgs/msg/CameraInfo"});
        result.push_back({std::string("/ets2/ground_truth/")+name+"/objects","vision_msgs/msg/Detection3DArray"});
        result.push_back({std::string("/ets2/ground_truth/")+name+"/markers","visualization_msgs/msg/MarkerArray"});
    }
    for(const auto* name:{"L_F","L_PL","L_PR"}) {
        result.push_back({std::string("/ets2/lidar/")+name+"/points","sensor_msgs/msg/PointCloud2"});
        result.push_back({std::string("/ets2/lidar/")+name+"/preview/points","sensor_msgs/msg/PointCloud2"});
        result.push_back({std::string("/ets2/lidar/")+name+"/range","sensor_msgs/msg/Image"});
        result.push_back({std::string("/ets2/lidar/")+name+"/range/compressed","sensor_msgs/msg/CompressedImage"});
        result.push_back({std::string("/ets2/lidar/")+name+"/beams","sensor_msgs/msg/PointCloud2",true,true});
    }
    return result;
}
}
