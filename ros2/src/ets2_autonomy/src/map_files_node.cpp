// The map provider's files whole in recordings (record/map_files.hpp, P1-10): every version of the
// followed lane file and the lanes beside it, the route and the scene of path_file (the provider's follow
// output, the launcher's bridge/recordings/gt-path/follow-lane.json), each as one JSON message
// (std_msgs/String) on its own latched topic (reliable, transient local, the last version kept), so a
// recorder that starts later still gets the versions in force, and a recording read from any point has
// the latest of each before it:
//   /ets2/map/lane_file/main, /ets2/map/lane_file/left, /ets2/map/lane_file/right, /ets2/map/route,
//   /ets2/map/scene
// Parameters: path_file (required), period_s (0.1: how often the files are looked at), route and scene
// (true: also those files). A line every 60 s says the versions and bytes sent per file.
#include "record/map_files.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>

using namespace std::chrono_literals;

int main(int argc,char** argv) {
    rclcpp::init(argc,argv);
    int result=0;
    try {
        auto node=std::make_shared<rclcpp::Node>("ets2_map_files");
        const auto path_file=node->declare_parameter<std::string>("path_file","");
        const double period_s=node->declare_parameter("period_s",.1);
        const bool route=node->declare_parameter("route",true),scene=node->declare_parameter("scene",true);
        if(path_file.empty()) throw std::runtime_error("path_file is required (the provider's follow output)");
        if(!std::isfinite(period_s) || period_s<.01 || period_s>5) throw std::runtime_error("period_s must be within 0.01..5");
        std::vector<map_files::Watch> watches;
        std::vector<rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> topics;
        const auto latched=rclcpp::QoS(1).reliable().transient_local();
        for(const auto& source:map_files::sources(path_file,route,scene)) {
            const std::string topic=source.side=="route"?"/ets2/map/route":source.side=="scene"?"/ets2/map/scene":"/ets2/map/lane_file/"+source.side;
            topics.push_back(node->create_publisher<std_msgs::msg::String>(topic,latched));
            watches.emplace_back(source);
        }
        std::cout<<"Map files: "<<path_file<<" and its "<<(watches.size()-1)<<" siblings every "<<period_s<<" s -> /ets2/map/lane_file/{main,left,right}"
                 <<(route?", /ets2/map/route":"")<<(scene?", /ets2/map/scene":"")<<std::endl;
        // Per file over the last minute: versions sent and their bytes.
        std::vector<size_t> sent(watches.size(),0),bytes(watches.size(),0);
        auto summary=std::chrono::steady_clock::now()+60s;
        auto timer=node->create_wall_timer(std::chrono::duration<double>(period_s),[&] {
            for(size_t i=0;i<watches.size();++i)
                if(auto text=watches[i].poll()) {
                    ++sent[i];bytes[i]+=text->size();
                    std_msgs::msg::String message;message.data=std::move(*text);
                    topics[i]->publish(message);
                }
            if(const auto now=std::chrono::steady_clock::now();now>=summary) {
                summary=now+60s;
                size_t total=0;
                std::cout<<"Map files, last 60 s:";
                for(size_t i=0;i<watches.size();++i) {
                    std::cout<<(i?",":"")<<" "<<watches[i].source().side<<" "<<sent[i]<<(sent[i]==1?" version ":" versions ")<<std::fixed<<std::setprecision(1)<<bytes[i]/1024.0<<" KiB"<<std::defaultfloat;
                    if(watches[i].invalid) std::cout<<" ("<<watches[i].invalid<<" not JSON so far)";
                    total+=bytes[i];sent[i]=bytes[i]=0;
                }
                std::cout<<"; "<<std::fixed<<std::setprecision(2)<<total/1048576.0<<" MiB in all"<<std::defaultfloat<<std::endl;
            }
        });
        rclcpp::spin(node);
    } catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;result=1;}
    rclcpp::shutdown();
    return result;
}
