#include "city/lane_source.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace city {

std::string ProviderLaneSource::snapshot_line(double x,double y,double z,double yaw,double t_s) {
    const double heading=(yaw*180/std::numbers::pi-90)/360;
    char text[256];
    std::snprintf(text,sizeof text,R"({"sdk": {"truck.world.placement": {"value": {"position_m": [%.4f, %.4f, %.4f], "euler_rotations": [%.8f, 0, 0]}}})",x,z,-y,heading);
    std::string line=text;
    if(std::isfinite(t_s)) {std::snprintf(text,sizeof text,R"(, "t_s": %.3f)",t_s);line+=text;}
    return line+"}";
}

#ifdef _WIN32
ProviderLaneSource::ProviderLaneSource(const Options& options):options_(options) {
    std::filesystem::create_directories(std::filesystem::path(options.out_file).parent_path());
    if(!options.pipe.empty()) {
        process_=LineProcess::connect(options.pipe,120);
        process_->send(nlohmann::json{{"out",options.out_file},{"route",options.route_file},
                                      {"log",options.log_file.empty()?options.out_file+".provider.log":options.log_file},
                                      {"distance_m",int(options.distance_m)},{"scene_radius_m",int(options.scene_radius_m)}}.dump());
        return;
    }
    std::string command=LineProcess::quote(options.dotnet)+" "+LineProcess::quote(options.dll)+" --game "+LineProcess::quote(options.game)+" --follow --snapshot - --out "+
                        LineProcess::quote(options.out_file)+" --distance-m "+std::to_string(int(options.distance_m))+" --scene-radius-m "+std::to_string(int(options.scene_radius_m));
    if(!options.route_file.empty()) command+=" --route "+LineProcess::quote(options.route_file);
    SetEnvironmentVariableW(L"DOTNET_CLI_TELEMETRY_OPTOUT",L"1");
    process_=std::make_unique<LineProcess>(command,options.log_file.empty()?options.out_file+".provider.log":options.log_file);
}

ProviderLaneSource::~ProviderLaneSource()=default;

std::string ProviderLaneSource::update(double x,double y,double z,double yaw,double t_s) {
    return process_->ask(snapshot_line(x,y,z,yaw,t_s));
}
#else
ProviderLaneSource::ProviderLaneSource(const Options& options):options_(options) {throw std::runtime_error("The provider process is implemented for Windows only");}
ProviderLaneSource::~ProviderLaneSource()=default;
std::string ProviderLaneSource::update(double,double,double,double,double) {return "";}
#endif

} // namespace city
