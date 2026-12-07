#include "drive_speed/ros_io.hpp"
#include "control/drive_session.hpp"
#include <ets2_msgs/msg/actuation_state.hpp>
#include <ets2_msgs/msg/assist_state.hpp>
#include <ets2_msgs/msg/drive_command.hpp>
#include <ets2_msgs/msg/drive_state.hpp>
#include <ets2_msgs/msg/job_info.hpp>
#include <ets2_msgs/msg/job_target.hpp>
#include <ets2_msgs/msg/powertrain_state.hpp>
#include <ets2_msgs/msg/stop_point.hpp>
#include <ets2_msgs/msg/traffic_state.hpp>
#include <ets2_msgs/msg/trailer_state.hpp>
#include <ets2_msgs/msg/trajectory.hpp>
#include <ets2_msgs/msg/vehicle_configuration.hpp>
#include <ets2_msgs/msg/vehicle_state.hpp>
#include <ets2_msgs/msg/wheel_state.hpp>
#include <ets2_msgs/srv/drive_control.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>

namespace drive_io {

template<class M>
Subscription subscribe(rclcpp::Node& node,const std::string& topic,const rclcpp::QoS& qos,std::function<void(std::shared_ptr<M>)> callback) {
    return node.create_subscription<M>(topic,qos,std::move(callback));
}

template<class M>
void Publisher<M>::publish(const M& message) const {
    std::static_pointer_cast<rclcpp::Publisher<M>>(publisher_)->publish(message);
}

template<class M>
std::shared_ptr<const Publisher<M>> advertise(rclcpp::Node& node,const std::string& topic,const rclcpp::QoS& qos) {
    return std::make_shared<const Publisher<M>>(node.create_publisher<M>(topic,qos));
}

Client control_client(rclcpp::Node& node,const std::string& name) {
    return node.create_client<ets2_msgs::srv::DriveControl>(name);
}

uint64_t request_control(const rclcpp::Node::SharedPtr& node,const Client& service,const std::string& owner,bool arm,uint64_t epoch,uint8_t axes) {
    return request_drive_control(node,std::static_pointer_cast<rclcpp::Client<ets2_msgs::srv::DriveControl>>(service),owner,arm,epoch,axes);
}

#define ETS2_DRIVE_IO_SUBSCRIBE(M) \
    template Subscription subscribe<M>(rclcpp::Node&,const std::string&,const rclcpp::QoS&,std::function<void(std::shared_ptr<M>)>);
ETS2_DRIVE_IO_SUBSCRIBE(ets2_msgs::msg::ActuationState)
ETS2_DRIVE_IO_SUBSCRIBE(ets2_msgs::msg::DriveState)
ETS2_DRIVE_IO_SUBSCRIBE(ets2_msgs::msg::JobInfo)
ETS2_DRIVE_IO_SUBSCRIBE(ets2_msgs::msg::JobTarget)
ETS2_DRIVE_IO_SUBSCRIBE(ets2_msgs::msg::PowertrainState)
ETS2_DRIVE_IO_SUBSCRIBE(ets2_msgs::msg::StopPoint)
ETS2_DRIVE_IO_SUBSCRIBE(ets2_msgs::msg::TrafficState)
ETS2_DRIVE_IO_SUBSCRIBE(ets2_msgs::msg::TrailerState)
ETS2_DRIVE_IO_SUBSCRIBE(ets2_msgs::msg::VehicleConfiguration)
ETS2_DRIVE_IO_SUBSCRIBE(ets2_msgs::msg::VehicleState)
ETS2_DRIVE_IO_SUBSCRIBE(ets2_msgs::msg::WheelState)
ETS2_DRIVE_IO_SUBSCRIBE(geometry_msgs::msg::PoseStamped)
ETS2_DRIVE_IO_SUBSCRIBE(nav_msgs::msg::OccupancyGrid)
ETS2_DRIVE_IO_SUBSCRIBE(std_msgs::msg::Float64)
ETS2_DRIVE_IO_SUBSCRIBE(std_msgs::msg::Int8)
ETS2_DRIVE_IO_SUBSCRIBE(std_msgs::msg::String)
ETS2_DRIVE_IO_SUBSCRIBE(std_msgs::msg::UInt32)
#undef ETS2_DRIVE_IO_SUBSCRIBE

#define ETS2_DRIVE_IO_PUBLISH(M) \
    template class Publisher<M>; \
    template std::shared_ptr<const Publisher<M>> advertise<M>(rclcpp::Node&,const std::string&,const rclcpp::QoS&);
ETS2_DRIVE_IO_PUBLISH(ets2_msgs::msg::AssistState)
ETS2_DRIVE_IO_PUBLISH(ets2_msgs::msg::DriveCommand)
ETS2_DRIVE_IO_PUBLISH(ets2_msgs::msg::Trajectory)
ETS2_DRIVE_IO_PUBLISH(nav_msgs::msg::Path)
ETS2_DRIVE_IO_PUBLISH(std_msgs::msg::String)
#undef ETS2_DRIVE_IO_PUBLISH

}  // namespace drive_io
