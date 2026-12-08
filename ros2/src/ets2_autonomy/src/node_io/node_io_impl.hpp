#pragma once
// node_io.hpp's definitions, for the one translation unit per executable that instantiates them
// (NODE_IO_SUBSCRIBE, NODE_IO_PUBLISH at global scope). A second such unit in one executable
// defines wall_timer twice and does not link.
#include "node_io/node_io.hpp"

namespace node_io {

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

Timer wall_timer(rclcpp::Node& node,std::chrono::nanoseconds period,std::function<void()> callback) {
    return node.create_wall_timer(period,std::move(callback));
}

}  // namespace node_io

#define NODE_IO_SUBSCRIBE(M) \
    template node_io::Subscription node_io::subscribe<M>(rclcpp::Node&,const std::string&,const rclcpp::QoS&,std::function<void(std::shared_ptr<M>)>);
#define NODE_IO_PUBLISH(M) \
    template class node_io::Publisher<M>; \
    template std::shared_ptr<const node_io::Publisher<M>> node_io::advertise<M>(rclcpp::Node&,const std::string&,const rclcpp::QoS&);
