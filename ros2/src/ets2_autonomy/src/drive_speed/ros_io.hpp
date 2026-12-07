#pragma once
// drive_speed's subscriptions, publishers and drive control client. The templates below are only declared
// here and instantiated once in ros_io.cpp for the node's message types, so a translation unit that wires
// the node does not instantiate rclcpp's subscription, publisher and client templates itself.
#include <rclcpp/rclcpp.hpp>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace drive_io {

using Subscription=std::shared_ptr<rclcpp::SubscriptionBase>;
using Client=std::shared_ptr<rclcpp::ClientBase>;

template<class M>
Subscription subscribe(rclcpp::Node& node,const std::string& topic,const rclcpp::QoS& qos,std::function<void(std::shared_ptr<M>)> callback);

template<class M>
class Publisher {
public:
    explicit Publisher(std::shared_ptr<rclcpp::PublisherBase> publisher):publisher_(std::move(publisher)) {}
    void publish(const M& message) const;
    size_t get_subscription_count() const {return publisher_->get_subscription_count();}
private:
    std::shared_ptr<rclcpp::PublisherBase> publisher_;
};

template<class M>
std::shared_ptr<const Publisher<M>> advertise(rclcpp::Node& node,const std::string& topic,const rclcpp::QoS& qos);

// The /ets2/drive/control client and one round trip on it (drive_session.hpp's request_drive_control).
Client control_client(rclcpp::Node& node,const std::string& name);
uint64_t request_control(const rclcpp::Node::SharedPtr& node,const Client& service,const std::string& owner,bool arm,uint64_t epoch,uint8_t axes);

}  // namespace drive_io
