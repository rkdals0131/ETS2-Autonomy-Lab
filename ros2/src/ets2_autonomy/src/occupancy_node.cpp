// LiDAR occupancy fused with GT traffic and GT barriers (plan stage 5, perception/occupancy.hpp), 10 Hz:
// - /ets2/perception/occupancy (OccupancyGrid, world, ego-aligned 120 x 40 m, 0.5 m): -1
//   unknown, 0 observed road, 30 overhead (hanging, not counted), 60 an obstacle a GT vehicle or a
//   raised GT barrier arm's band explains, 100 one they do not (a closed or closing arm too); the band
//   of an arm the game has raised (opening, open; /ets2/ground_truth/semaphores) 0, so the zone
//   detour's and the planner's maps (perception/local_map.hpp) forget the arm also where the LiDAR
//   does not see the ground;
// - /ets2/perception/occupancy_near (OccupancyGrid, world-aligned, built only while it has subscribers):
//   the same values in the near window (perception/occupancy.hpp Params::near_*), in the cells of the
//   zone detour's local map (perception/local_map.hpp), -1 outside that window. Value 1 reports
//   that later LiDAR rays cleared the previous obstacle voxels in that cell;
// - /ets2/perception/obstacles (MarkerArray, Foxglove; built only while it has subscribers):
//   unexplained obstacle points red, overhead
//   orange, explained grey, the rig's swept body blue, and a bar across the lane at the first
//   blocked stretch;
// - /ets2/perception/blocked_m (Float32): distance along the followed lane (provider file)
//   from the truck's latest GT pose (its origin) to where the front bumper is when the rig's swept
//   body first meets an unexplained obstacle; inf when clear, NaN without LiDAR.
// The clouds trail GT (2026-10-22 live, 80 km/h behind a lead: traffic stamp minus cloud
// stamp median 133 ms, p95 517 ms, and the lead's rear returns 2-3 m behind its GT box, all
// unexplained), so the GT boxes and the truck go back to the clouds' time: traffic along
// its speed, the truck from its pose history.
// The LiDAR renders only while its topics have subscribers and the relay's lidar_enabled is
// on, so without LiDAR this node publishes NaN and costs nothing in the game.
#include "control/node_spin.hpp"
#include "control/neural_drive.hpp"
#include "control/path_following.hpp"
#include "control/vehicle_geometry.hpp"
#include "control/traj_reference.hpp"
#include "perception/barrier_arm.hpp"
#include "perception/lidar_input.hpp"
#include "perception/local_map.hpp"
#include "perception/near_visibility.hpp"
#include "perception/occupancy.hpp"
#include <rclcpp/rclcpp.hpp>
#include <ets2_msgs/msg/assist_state.hpp>
#include <ets2_msgs/msg/semaphore_state.hpp>
#include <ets2_msgs/msg/traffic_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <cstring>
#include <deque>
#include <filesystem>
#include <iostream>
#include <map>
#include <numbers>
#include <set>

using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;

namespace {
double yaw_of(const geometry_msgs::msg::Quaternion& q) {return std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));}
std::array<double,3> up_of(const geometry_msgs::msg::Quaternion& q) {
    return {2*(q.x*q.z+q.w*q.y),2*(q.y*q.z-q.w*q.x),1-2*(q.x*q.x+q.y*q.y)};
}
double seconds(const builtin_interfaces::msg::Time& t) {return t.sec+t.nanosec*1e-9;}
// What the mirrors' LiDARs see past the trailer's end, where it reverses to.
constexpr double kSeenBehindTrailerM=20;
// up: base_link's z axis in the world.
struct Pose2 {double t,x,y,yaw,z;std::array<double,3> up;};
// One subscription template instance per message type: without /bigobj an object file holds at most
// 65279 COFF sections, and each callback type instantiates rclcpp's subscription templates anew.
using CloudCallback=std::function<void(sensor_msgs::msg::PointCloud2::SharedPtr)>;
using PoseCallback=std::function<void(geometry_msgs::msg::PoseStamped::SharedPtr)>;
// The pose at t, interpolated in the history (the nearest end outside it).
Pose2 pose_at(const std::deque<Pose2>& history,double t) {
    if(t<=history.front().t) return history.front();
    if(t>=history.back().t) return history.back();
    const auto b=std::upper_bound(history.begin(),history.end(),t,[](double v,const Pose2& p){return v<p.t;});
    const auto& a=*(b-1);const double u=(t-a.t)/(b->t-a.t);
    std::array<double,3> up;
    for(size_t k=0;k<3;++k) up[k]=a.up[k]+u*(b->up[k]-a.up[k]);
    return {t,a.x+u*(b->x-a.x),a.y+u*(b->y-a.y),a.yaw+u*std::remainder(b->yaw-a.yaw,2*std::numbers::pi),a.z+u*(b->z-a.z),up};
}
}

int main(int argc,char** argv) {
    rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    int result=0;
    try {
        StopSignal stop(argc,argv);
        auto node=std::make_shared<rclcpp::Node>("ets2_occupancy");
        const auto path_file=node->declare_parameter<std::string>("path_file","");
        const bool replay_shadow=node->declare_parameter("use_shadow_trajectory",false);
        // /ets2/lidar/<name>/<lidar_input>: "range" (16UC1 at the LiDAR's rate), "range/compressed"
        // (the recordings' range images) or "points" (the full clouds).
        const auto lidar_input=node->declare_parameter<std::string>("lidar_input","range");
        if(lidar_input!="range" && lidar_input!="range/compressed" && lidar_input!="points")
            throw std::invalid_argument("lidar_input must be range, range/compressed or points, not "+lidar_input);
        tf2_ros::Buffer tf(node->get_clock());tf2_ros::TransformListener listener(tf);
        // The latest cloud of each LiDAR, with its arrival: in world coordinates once placed with the
        // transform at its stamp, until then in its sensor frame.
        struct Cloud {
            std::vector<perception::Point> points;Clock::time_point at;double stamp=NAN;
            std::vector<perception::SensorPoint> sensor;std::string frame;builtin_interfaces::msg::Time header_stamp;bool placed=false;
            perception::Point origin{};
            double traced_stamp=NAN;
        };
        std::map<std::string,Cloud> clouds;
        std::map<std::string,perception::BeamTable> beams;
        std::set<std::string> reported;
        const auto report_once=[&](const std::string& key,const std::string& line) {if(reported.insert(key).second) std::cout<<line<<std::endl;};
        std::vector<perception::SensorPoint> sensor_points;
        // The relay's cabin transform of a scan comes about 1 ms after the scan, and the latest transform
        // before it is 30-120 ms older: the truck's travel meanwhile (1.8 m at 80 km/h) would put every point
        // behind where it was seen. A cloud is placed only with the transform at its own stamp.
        const auto place=[&](Cloud& cloud) {
            geometry_msgs::msg::TransformStamped t;
            try {t=tf.lookupTransform("world",cloud.frame,rclcpp::Time(cloud.header_stamp));}
            catch(const tf2::TransformException&) {return;}
            const auto& r=t.transform.rotation;const auto& o=t.transform.translation;
            const tf2::Matrix3x3 R(tf2::Quaternion(r.x,r.y,r.z,r.w));
            cloud.origin={o.x,o.y,o.z};
            cloud.points.clear();cloud.points.reserve(cloud.sensor.size());
            for(const auto& q:cloud.sensor) {
                if(!std::isfinite(q[0]) || !std::isfinite(q[1]) || !std::isfinite(q[2])) continue;
                const tf2::Vector3 w=R*tf2::Vector3(q[0],q[1],q[2]);
                cloud.points.push_back({w.x()+o.x,w.y()+o.y,w.z()+o.z});
            }
            cloud.sensor.clear();cloud.placed=true;
        };
        const auto store=[&](const std::string& name,const std_msgs::msg::Header& header) {
            auto& cloud=clouds[name];
            if(!cloud.placed && !cloud.sensor.empty())
                report_once(name+"/tf","LiDAR "+name+": a scan without a transform at its stamp until the next one (not used)");
            cloud.sensor=sensor_points;cloud.frame=header.frame_id;cloud.header_stamp=header.stamp;cloud.placed=false;cloud.points.clear();
            cloud.at=Clock::now();cloud.stamp=seconds(header.stamp);
            place(cloud);
        };
        const auto from_range=[&](const std::string& name,const std_msgs::msg::Header& header,const std::optional<perception::RangeImage>& image) {
            if(!image) {report_once(name+"/image","LiDAR "+name+": range image not readable ("+lidar_input+")");return;}
            const auto table=beams.find(name);
            if(table==beams.end()) {report_once(name+"/beams","LiDAR "+name+": waiting for /ets2/lidar/"+name+"/beams");return;}
            if(!perception::range_points(*image,table->second,sensor_points)) {
                report_once(name+"/shape","LiDAR "+name+": range image "+std::to_string(image->shape.rows)+"x"+std::to_string(image->shape.columns)+
                            " and beam table "+std::to_string(table->second.shape.rows)+"x"+std::to_string(table->second.shape.columns)+" differ");
                return;
            }
            store(name,header);
        };
        std::vector<rclcpp::SubscriptionBase::SharedPtr> lidar;
        for(const std::string name:{"L_F","L_PL","L_PR"}) {
            const auto topic="/ets2/lidar/"+name+"/";
            if(lidar_input=="points") {
                lidar.push_back(node->create_subscription<sensor_msgs::msg::PointCloud2>(topic+"points",rclcpp::SensorDataQoS(),
                    CloudCallback([&,name](sensor_msgs::msg::PointCloud2::SharedPtr m) {
                        if(perception::cloud_points(*m,sensor_points)) store(name,m->header);
                        else report_once(name+"/points","LiDAR "+name+": cloud without float32 x, y, z or shorter than its layout");
                    })));
                continue;
            }
            lidar.push_back(node->create_subscription<sensor_msgs::msg::PointCloud2>(topic+"beams",rclcpp::QoS(1).reliable().transient_local(),
                CloudCallback([&,name](sensor_msgs::msg::PointCloud2::SharedPtr m) {
                    if(auto table=perception::beam_table(*m)) beams[name]=std::move(*table);
                    else report_once(name+"/table","LiDAR "+name+": beam table without float32 x, y, z");
                })));
            if(lidar_input=="range")
                lidar.push_back(node->create_subscription<sensor_msgs::msg::Image>(topic+"range",rclcpp::SensorDataQoS(),
                    [&,name](sensor_msgs::msg::Image::SharedPtr m) {from_range(name,m->header,perception::range_image(*m));}));
            else
                lidar.push_back(node->create_subscription<sensor_msgs::msg::CompressedImage>(topic+"range/compressed",rclcpp::SensorDataQoS(),
                    [&,name](sensor_msgs::msg::CompressedImage::SharedPtr m) {from_range(name,m->header,perception::range_image(*m));}));
        }
        geometry_msgs::msg::PoseStamped::SharedPtr ego,trailer;Clock::time_point ego_time{},trailer_time{},traffic_time{};
        control::VehicleGeometry geometry;
        control::RigModel configured;
        neural::State forecast;
        auto forecast_sub=node->create_subscription<std_msgs::msg::String>("/ets2/planning/neural",rclcpp::QoS(1),
            [&](std_msgs::msg::String::SharedPtr m) {
                if(configured.following_trailers.empty()) return;
                forecast.receive(nlohmann::json::parse(m->data,nullptr,false));
            });
        ets2_msgs::msg::TrailerState::SharedPtr trailers;Clock::time_point trailers_time{};
        auto config_sub=node->create_subscription<ets2_msgs::msg::VehicleConfiguration>("/ets2/vehicle/configuration",rclcpp::QoS(1).transient_local(),
            [&](ets2_msgs::msg::VehicleConfiguration::SharedPtr m){geometry.set_configuration(std::move(m));configured=geometry.model();});
        const auto parsed=[&](std_msgs::msg::String::SharedPtr m,auto&& use) {
            try {use(nlohmann::json::parse(m->data));configured=geometry.model();}
            catch(const std::exception& e) {std::cerr<<"Ignored a vehicle geometry message: "<<e.what()<<std::endl;}
        };
        auto truck_sub=node->create_subscription<std_msgs::msg::String>("/ets2/sensors/config",rclcpp::QoS(1).transient_local(),
            [&](std_msgs::msg::String::SharedPtr m){parsed(m,[&](const nlohmann::json& data){geometry.truck=control::truck_geometry(data);});});
        auto boxes_sub=node->create_subscription<std_msgs::msg::String>("/ets2/vehicle/boxes",rclcpp::QoS(1).transient_local(),
            [&](std_msgs::msg::String::SharedPtr m){parsed(m,[&](const nlohmann::json& data){geometry.boxes=control::vehicle_boxes(data);});});
        auto trailers_sub=node->create_subscription<ets2_msgs::msg::TrailerState>("/ets2/vehicle/trailers",rclcpp::QoS(1),
            [&](ets2_msgs::msg::TrailerState::SharedPtr m){trailers=std::move(m);trailers_time=Clock::now();});
        ets2_msgs::msg::TrafficState::SharedPtr traffic;
        double truck_front=control::RigModel{}.front_m;
        perception::NearVisibility near_visibility{[] {perception::LocalMapSettings s;s.decay_s=perception::kYardDecayS;return s;}()};
        std::deque<Pose2> ego_history; // the last 2 s of ego poses, by stamp
        auto es=node->create_subscription<geometry_msgs::msg::PoseStamped>("/ets2/ground_truth/ego/pose",rclcpp::QoS(1),PoseCallback([&](geometry_msgs::msg::PoseStamped::SharedPtr m){
            const double t=seconds(m->header.stamp);
            if(!ego_history.empty() && t<=ego_history.back().t) {
                if(t<ego_history.back().t) near_visibility.clear();
                ego_history.clear();
            }
            ego_history.push_back({t,m->pose.position.x,m->pose.position.y,yaw_of(m->pose.orientation),m->pose.position.z,up_of(m->pose.orientation)});
            while(ego_history.size()>2 && ego_history.back().t-ego_history.front().t>2) ego_history.pop_front();
            ego=std::move(m);ego_time=Clock::now();
        }));
        auto trs=node->create_subscription<geometry_msgs::msg::PoseStamped>("/ets2/ground_truth/trailer/pose",rclcpp::QoS(1),
            PoseCallback([&](geometry_msgs::msg::PoseStamped::SharedPtr m){trailer=std::move(m);trailer_time=Clock::now();}));
        auto ts=node->create_subscription<ets2_msgs::msg::TrafficState>("/ets2/ground_truth/traffic",rclcpp::QoS(1),[&](ets2_msgs::msg::TrafficState::SharedPtr m){traffic=std::move(m);traffic_time=Clock::now();});
        ets2_msgs::msg::SemaphoreState::SharedPtr semaphores;Clock::time_point semaphores_time{};
        auto ss=node->create_subscription<ets2_msgs::msg::SemaphoreState>("/ets2/ground_truth/semaphores",rclcpp::QoS(1),
            [&](ets2_msgs::msg::SemaphoreState::SharedPtr m){semaphores=std::move(m);semaphores_time=Clock::now();});
        auto as=node->create_subscription<ets2_msgs::msg::AssistState>("/ets2/drive/assist",rclcpp::QoS(10),[&](ets2_msgs::msg::AssistState::SharedPtr m) {
            if(m->truck_front_m>0) truck_front=m->truck_front_m;
        });
        auto grid_pub=node->create_publisher<nav_msgs::msg::OccupancyGrid>("/ets2/perception/occupancy",rclcpp::QoS(1));
        auto near_pub=node->create_publisher<nav_msgs::msg::OccupancyGrid>("/ets2/perception/occupancy_near",rclcpp::QoS(1));
        auto marker_pub=node->create_publisher<visualization_msgs::msg::MarkerArray>("/ets2/perception/obstacles",rclcpp::QoS(1));
        auto blocked_pub=node->create_publisher<std_msgs::msg::Float32>("/ets2/perception/blocked_m",rclcpp::QoS(1));
        // The followed lane: path_file read again when its modification time changes (checked every second).
        std::optional<LanePath> lane;auto next_lane=Clock::now();
        std::optional<std::filesystem::file_time_type> lane_written;
        std::cout<<"Occupancy: /ets2/lidar/*/"<<lidar_input<<" + GT -> /ets2/perception/{occupancy,occupancy_near,obstacles,blocked_m}"<<std::endl;
        double last_blocked=NAN;
        const auto started=Clock::now();
        auto timer=node->create_wall_timer(100ms,[&] {
            const auto now=Clock::now();
            std_msgs::msg::Float32 blocked;blocked.data=NAN;
            std::vector<perception::Point> points;
            std::vector<Cloud*> untraced;
            const bool publish_near=near_pub->get_subscription_count()>0;
            double first=INFINITY,last=-INFINITY;
            for(auto& [name,cloud]:clouds) {
                if(now-cloud.at>300ms) continue;
                if(!cloud.placed) place(cloud);
                if(!cloud.placed) continue;
                points.insert(points.end(),cloud.points.begin(),cloud.points.end());
                if(publish_near && cloud.stamp!=cloud.traced_stamp) untraced.push_back(&cloud);
                first=std::min(first,cloud.stamp);last=std::max(last,cloud.stamp);
            }
            if(points.empty() || !ego || now-ego_time>300ms || ego_history.empty()) {blocked_pub->publish(blocked);return;}
            // Everything at the clouds' time (their mean; GT boxes lengthened over their spread).
            const double cloud_t=(first+last)/2,spread=last-first;
            const auto at=pose_at(ego_history,cloud_t);
            const struct {double x,y,z;} p{at.x,at.y,ego->pose.position.z};const double yaw=at.yaw;
            // The truck and its trailer (control/rig_model.hpp's bodies and kingpin; the front bumper from
            // drive_speed's AssistState). The trailer's yaw changes slowly; its latest is close enough.
            const auto chain=trailers && now-trailers_time<=500ms?control::connected_trailers(*trailers,yaw):control::ConnectedTrailers{};
            const bool two=chain.pose_count==2 && configured.trailer_count()==2;
            auto rig=configured;rig.front_m=truck_front;
            const double trailer_yaw=two?yaw-chain.hitch_rad:trailer && now-trailer_time<=500ms?yaw_of(trailer->pose.orientation):NAN;
            const double second_hitch=two?chain.following_hitches[0]:NAN;
            const auto body_now=perception::rig_boxes(p.x,p.y,yaw,trailer_yaw,rig,second_hitch);
            std::vector<perception::Box> own;
            body_now.each([&](const auto& box){own.push_back(box);});
            std::vector<perception::Box> objects;
            if(traffic && now-traffic_time<=500ms) {
                const double dt=cloud_t-seconds(traffic->header.stamp);
                for(size_t i=0;i<traffic->id.size();++i)
                    objects.push_back(perception::moved({traffic->x[i],traffic->y[i],traffic->yaw[i],traffic->length_m[i],traffic->width_m[i]},
                                                        i<traffic->speed_mps.size()?traffic->speed_mps[i]:0,dt,spread));
            }
            // GT barrier arms: a raised arm's band explained and cleared; a closed or closing arm stays an obstacle.
            std::vector<perception::Box> raised;
            if(semaphores && semaphores->available && now-semaphores_time<=500ms) {
                const perception::Params grid;
                const double grid_reach_m=std::hypot(std::max(grid.behind,grid.ahead),grid.side)+perception::BarrierArm{}.reach_m;
                const auto& m=*semaphores;
                const size_t n=std::min({m.kind.size(),m.x.size(),m.y.size(),m.yaw.size(),m.state.size()});
                for(size_t i=0;i<n;++i) {
                    if(m.kind[i]!=ets2_msgs::msg::SemaphoreState::KIND_BARRIER || !perception::arm_raised(m.state[i])) continue;
                    if(!std::isfinite(m.x[i]) || !std::isfinite(m.y[i]) || !std::isfinite(m.yaw[i]) || std::hypot(m.x[i]-p.x,m.y[i]-p.y)>grid_reach_m) continue;
                    const auto band=perception::arm_band(m.x[i],m.y[i],m.yaw[i]);
                    objects.push_back(band);
                    raised.push_back(band);
                }
            }
            if(!path_file.empty() && now>=next_lane) {
                next_lane=now+1s;
                std::error_code error;
                const auto written=std::filesystem::last_write_time(path_file,error);
                if(error) {lane.reset();lane_written.reset();}
                else if(written!=lane_written) {
                    // A file being replaced: no lane until it reads whole.
                    try {
                        LanePath next(path_file);
                        if(lane && lane->tracked && lane->path_id==next.path_id) {
                            next.progress=lane->start_s+lane->progress-next.start_s;
                            next.tracked=next.progress>=0 && next.progress<=next.points.back().s;
                            if(!next.tracked) next.progress=0;
                        }
                        lane=std::move(next);lane_written=written;
                    } catch(const std::exception&) {lane.reset();lane_written.reset();}
                }
            }
            std::vector<std::array<double,2>> path;
            double s0=NAN;
            if(lane) {
                s0=lane->ego_projection(p.x,p.y,lane->tracked?lane->progress:NAN,20,yaw).s;
                lane->tracked=true;lane->progress=s0;
                // The centreline alone can put the second trailer through a corner the
                // selected trajectory clears. Sweep the actual plan, returning to the
                // followed lane beyond it over the usual engagement distance. A stale
                // or missing plan always leaves the original lane sweep in force.
                TrajReference ref;
                if(two && forecast.answer && !forecast.invalid) {
                    const auto& a=*forecast.answer;
                    const auto stamp=std::chrono::nanoseconds(a.stamp_ns);
                    const double age=std::chrono::duration<double>(now.time_since_epoch()-stamp).count();
                    if((a.mode=="drive" || (replay_shadow && a.mode=="shadow")) && std::abs(age)<=neural::Settings{}.max_age_s)
                        ref.project(*lane,a.path);
                }
                for(double s=s0;s<=std::min(s0+120,lane->points.back().s);s+=1) {
                    const auto q=lane->at(s);
                    if(ref.end_s()>s0 && s<ref.end_s()+perception::SweepParams{}.converge_m) {
                        const double d=ref.reference(s)->offset*(1-std::max(0.,s-ref.end_s())/perception::SweepParams{}.converge_m);
                        const auto h=lane->heading(s);
                        path.push_back({q.x-d*std::sin(h),q.y+d*std::cos(h)});
                    } else path.push_back({q.x,q.y});
                }
            } else for(double s=0;s<=120;s+=1) path.push_back({p.x+s*std::cos(yaw),p.y+s*std::sin(yaw)});
            const auto body=perception::sweep(path,p.x,p.y,yaw,trailer_yaw,rig,{},second_hitch);
            perception::Params params;
            if(std::isfinite(trailer_yaw)) {
                params.near_behind=rig.trailer_rear_behind_base_m()+kSeenBehindTrailerM;
                params.behind=std::ceil(params.near_behind/params.tile)*params.tile;
            }
            if(publish_near) params.near_cell=perception::LocalMapSettings{}.cell_m;
            std::optional<perception::RoadPlane> road;
            if(at.up[2]>.5) road=perception::RoadPlane{at.x,at.y,at.z,at.up[0],at.up[1],at.up[2]};
            auto r=perception::analyze(points,p.x,p.y,yaw,objects,own,body,rig.front_m,params,road);
            perception::clear_cells(r,raised);
            std::vector<perception::ScanRays> rays;
            for(Cloud* cloud:untraced) {
                rays.push_back({cloud->origin,cloud->points,cloud->stamp});
                cloud->traced_stamp=cloud->stamp;
            }
            near_visibility.update(r.near_grid,r.unexplained,rays,last,std::chrono::duration<double>(now-started).count(),p.x,p.y);
            nav_msgs::msg::OccupancyGrid grid;
            grid.header.stamp=rclcpp::Time(int64_t(cloud_t*1e9));grid.header.frame_id="world";
            grid.info.resolution=float(r.cell);grid.info.width=uint32_t(r.nx);grid.info.height=uint32_t(r.ny);
            grid.info.origin.position.x=r.origin_x;grid.info.origin.position.y=r.origin_y;grid.info.origin.position.z=p.z;
            grid.info.origin.orientation.z=std::sin(r.yaw/2);grid.info.origin.orientation.w=std::cos(r.yaw/2);
            grid.data=r.cells;
            grid_pub->publish(grid);
            if(r.near_grid.nx>0) {
                nav_msgs::msg::OccupancyGrid near_msg;
                near_msg.header=grid.header;
                near_msg.info.resolution=float(r.near_grid.cell);near_msg.info.width=uint32_t(r.near_grid.nx);near_msg.info.height=uint32_t(r.near_grid.ny);
                near_msg.info.origin.position.x=r.near_grid.origin_x;near_msg.info.origin.position.y=r.near_grid.origin_y;near_msg.info.origin.position.z=p.z;
                near_msg.info.origin.orientation.w=1;
                near_msg.data=std::move(r.near_grid.cells);
                near_pub->publish(near_msg);
            }
            // Foxglove and the launcher's recorder while it records.
            if(marker_pub->get_subscription_count()>0) {
                visualization_msgs::msg::MarkerArray markers;
                {visualization_msgs::msg::Marker clear;clear.header.frame_id="world";clear.action=visualization_msgs::msg::Marker::DELETEALL;markers.markers.push_back(clear);}
                int id=0;
                const auto cloud_marker=[&](const std::vector<perception::Point>& pts,float r_,float g,float b,const char* ns) {
                    if(pts.empty()) return;
                    visualization_msgs::msg::Marker m;m.header=grid.header;m.ns=ns;m.id=id++;m.type=visualization_msgs::msg::Marker::POINTS;m.action=visualization_msgs::msg::Marker::ADD;
                    m.pose.orientation.w=1;m.scale.x=m.scale.y=.25;m.color.r=r_;m.color.g=g;m.color.b=b;m.color.a=.9f;
                    for(const auto& q:pts) {geometry_msgs::msg::Point x;x.x=q.x;x.y=q.y;x.z=q.z;m.points.push_back(x);}
                    markers.markers.push_back(std::move(m));
                };
                cloud_marker(r.unexplained,1,.25f,.2f,"perception/unexplained");
                cloud_marker(r.overhead,.95f,.7f,.2f,"perception/overhead");
                cloud_marker(r.explained,.6f,.62f,.66f,"perception/explained");
                // The swept body's outline (the stations' outer footprint corners), every 5th station.
                {
                    visualization_msgs::msg::Marker m;m.header=grid.header;m.ns="perception/sweep";m.id=id++;m.type=visualization_msgs::msg::Marker::LINE_LIST;
                    m.action=visualization_msgs::msg::Marker::ADD;m.pose.orientation.w=1;m.scale.x=.08;m.color.r=.3f;m.color.g=.8f;m.color.b=1;m.color.a=.6f;
                    const auto outline=[&](const perception::Box& b) {
                        const double c=std::cos(b.yaw),s=std::sin(b.yaw);
                        std::array<geometry_msgs::msg::Point,4> k;
                        for(int i=0;i<4;++i) {
                            const double u=(i==0||i==3?1:-1)*b.length/2,v=(i<2?1:-1)*b.width/2;
                            k[i].x=b.x+u*c-v*s;k[i].y=b.y+u*s+v*c;k[i].z=p.z+.2;
                        }
                        for(int i=0;i<4;++i) {m.points.push_back(k[i]);m.points.push_back(k[(i+1)%4]);}
                    };
                    for(size_t i=0;i<body.size();i+=5) body[i].body.each(outline);
                    if(!m.points.empty()) markers.markers.push_back(std::move(m));
                }
                if(std::isfinite(r.blocked_m) && path.size()>=2) {
                    // A bar across the lane where the first blocked stretch begins.
                    double s=0;size_t i=0;
                    for(;i+1<path.size();++i) {const double l=std::hypot(path[i+1][0]-path[i][0],path[i+1][1]-path[i][1]);if(s+l>=r.blocked_m) break;s+=l;}
                    const auto& a=path[std::min(i,path.size()-2)];const auto& b=path[std::min(i+1,path.size()-1)];
                    const double h=std::atan2(b[1]-a[1],b[0]-a[0]),t=std::clamp(r.blocked_m-s,0.0,std::hypot(b[0]-a[0],b[1]-a[1]));
                    const double cx=a[0]+t*std::cos(h),cy=a[1]+t*std::sin(h);
                    visualization_msgs::msg::Marker m;m.header=grid.header;m.ns="perception/blocked";m.id=id++;m.type=visualization_msgs::msg::Marker::LINE_LIST;
                    m.action=visualization_msgs::msg::Marker::ADD;m.pose.orientation.w=1;m.scale.x=.3;m.color.r=1;m.color.g=.25f;m.color.b=.2f;m.color.a=1;
                    for(const double side:{-2.0,2.0}) {geometry_msgs::msg::Point x;x.x=cx-side*std::sin(h);x.y=cy+side*std::cos(h);x.z=p.z+.1;m.points.push_back(x);}
                    markers.markers.push_back(std::move(m));
                }
                marker_pub->publish(markers);
            }
            // From the latest pose: the analysis is from the pose at the clouds' time, which trails it.
            double ahead=r.blocked_m;
            if(std::isfinite(ahead)) {
                const auto& latest=ego_history.back();
                ahead-=lane?lane->ego_projection(latest.x,latest.y,s0,20,latest.yaw).s-s0:(latest.x-p.x)*std::cos(yaw)+(latest.y-p.y)*std::sin(yaw);
            }
            blocked.data=float(ahead);blocked_pub->publish(blocked);
            if(std::isfinite(ahead)!=std::isfinite(last_blocked)) std::cout<<(std::isfinite(ahead)?"Path blocked at "+std::to_string(int(ahead))+" m":"Path clear")<<std::endl;
            last_blocked=ahead;
        });
        spin_until_stopped(node,stop);
    } catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;result=1;}
    rclcpp::shutdown();
    return result;
}
