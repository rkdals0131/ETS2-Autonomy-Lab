#pragma once
// drive_speed's subscriptions and publishers (node_io, instantiated in ros_io.cpp for the node's message
// types) and its drive control client.
#include "node_io/node_io.hpp"
#include <cstdint>
#include <memory>
#include <string>

namespace drive_io {

using node_io::Subscription;
using node_io::subscribe;
using node_io::Publisher;
using node_io::advertise;
using Client=std::shared_ptr<rclcpp::ClientBase>;

// The /ets2/drive/control client and one round trip on it (drive_session.hpp's request_drive_control).
Client control_client(rclcpp::Node& node,const std::string& name);
uint64_t request_control(const rclcpp::Node::SharedPtr& node,const Client& service,const std::string& owner,bool arm,uint64_t epoch,uint8_t axes);

}  // namespace drive_io
