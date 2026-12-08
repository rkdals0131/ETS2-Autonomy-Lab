#pragma once
// A node's subscriptions, publishers and wall timer with rclcpp's templates kept out of the translation unit
// that wires the node: the templates here are only declared, and each executable instantiates them for its
// message types in one translation unit of its own that includes node_io_impl.hpp.
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <functional>
#include <memory>
#include <string>

namespace node_io {

using Subscription=std::shared_ptr<rclcpp::SubscriptionBase>;
using Timer=std::shared_ptr<rclcpp::TimerBase>;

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

// rclcpp::Node::create_wall_timer in the node's default callback group.
Timer wall_timer(rclcpp::Node& node,std::chrono::nanoseconds period,std::function<void()> callback);

}  // namespace node_io
