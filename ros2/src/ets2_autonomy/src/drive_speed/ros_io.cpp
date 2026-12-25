#include "drive_speed/ros_io.hpp"
#include "node_io/node_io_impl.hpp"
#include "control/drive_session.hpp"
#include <ets2_msgs/msg/actuation_state.hpp>
#include <ets2_msgs/msg/assist_state.hpp>
#include <ets2_msgs/msg/drive_command.hpp>
#include <ets2_msgs/msg/drive_state.hpp>
#include <ets2_msgs/msg/job_info.hpp>
#include <ets2_msgs/msg/job_target.hpp>
#include <ets2_msgs/msg/powertrain_state.hpp>
#include <ets2_msgs/msg/semaphore_state.hpp>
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

Client control_client(rclcpp::Node& node,const std::string& name) {
    return node.create_client<ets2_msgs::srv::DriveControl>(name);
}

uint64_t request_control(const rclcpp::Node::SharedPtr& node,const Client& service,const std::string& owner,bool arm,uint64_t epoch,uint8_t axes) {
    return request_drive_control(node,std::static_pointer_cast<rclcpp::Client<ets2_msgs::srv::DriveControl>>(service),owner,arm,epoch,axes);
}

}  // namespace drive_io

NODE_IO_SUBSCRIBE(ets2_msgs::msg::ActuationState)
NODE_IO_SUBSCRIBE(ets2_msgs::msg::DriveState)
NODE_IO_SUBSCRIBE(ets2_msgs::msg::JobInfo)
NODE_IO_SUBSCRIBE(ets2_msgs::msg::JobTarget)
NODE_IO_SUBSCRIBE(ets2_msgs::msg::PowertrainState)
NODE_IO_SUBSCRIBE(ets2_msgs::msg::SemaphoreState)
NODE_IO_SUBSCRIBE(ets2_msgs::msg::StopPoint)
NODE_IO_SUBSCRIBE(ets2_msgs::msg::TrafficState)
NODE_IO_SUBSCRIBE(ets2_msgs::msg::TrailerState)
NODE_IO_SUBSCRIBE(ets2_msgs::msg::VehicleConfiguration)
NODE_IO_SUBSCRIBE(ets2_msgs::msg::VehicleState)
NODE_IO_SUBSCRIBE(ets2_msgs::msg::WheelState)
NODE_IO_SUBSCRIBE(geometry_msgs::msg::PoseStamped)
NODE_IO_SUBSCRIBE(nav_msgs::msg::OccupancyGrid)
NODE_IO_SUBSCRIBE(std_msgs::msg::Float64)
NODE_IO_SUBSCRIBE(std_msgs::msg::Int8)
NODE_IO_SUBSCRIBE(std_msgs::msg::String)
NODE_IO_SUBSCRIBE(std_msgs::msg::UInt32)

NODE_IO_PUBLISH(ets2_msgs::msg::AssistState)
NODE_IO_PUBLISH(ets2_msgs::msg::DriveCommand)
NODE_IO_PUBLISH(ets2_msgs::msg::StopPoint)
NODE_IO_PUBLISH(ets2_msgs::msg::Trajectory)
NODE_IO_PUBLISH(nav_msgs::msg::Path)
NODE_IO_PUBLISH(std_msgs::msg::String)
