#include "node_io/node_io_impl.hpp"
#include <ets2_msgs/msg/assist_state.hpp>
#include <ets2_msgs/msg/behavior_status.hpp>
#include <ets2_msgs/msg/powertrain_state.hpp>
#include <ets2_msgs/msg/semaphore_state.hpp>
#include <ets2_msgs/msg/stop_point.hpp>
#include <ets2_msgs/msg/traffic_state.hpp>
#include <ets2_msgs/msg/trailer_state.hpp>
#include <ets2_msgs/msg/vehicle_configuration.hpp>
#include <ets2_msgs/msg/vehicle_state.hpp>
#include <ets2_msgs/msg/wheel_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>

NODE_IO_SUBSCRIBE(ets2_msgs::msg::AssistState)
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
NODE_IO_SUBSCRIBE(std_msgs::msg::Float32)
NODE_IO_SUBSCRIBE(std_msgs::msg::String)

NODE_IO_PUBLISH(ets2_msgs::msg::BehaviorStatus)
NODE_IO_PUBLISH(ets2_msgs::msg::StopPoint)
NODE_IO_PUBLISH(std_msgs::msg::Float64)
NODE_IO_PUBLISH(std_msgs::msg::Int8)
NODE_IO_PUBLISH(std_msgs::msg::String)
NODE_IO_PUBLISH(std_msgs::msg::UInt32)
