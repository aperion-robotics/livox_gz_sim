// Copyright 2026 Mathai Mathew
// SPDX-License-Identifier: MIT

// A gz subscription held only while a ROS publisher has subscribers.
//
// Gazebo updates a sensor (renders a gpu_lidar, computes an imu) only while its gz
// topic has connections, so a plugin that stays subscribed to it keeps the sensor
// running when nobody listens to what the plugin publishes. This follows the ROS
// side instead, as ros_gz_bridge's lazy mode does: polled from the system's
// PostUpdate, it subscribes to the gz topic when the ROS publisher gets its first
// subscriber and unsubscribes when the last one leaves.

#ifndef LAZY_SUBSCRIPTION_HPP_
#define LAZY_SUBSCRIPTION_HPP_

#include <chrono>
#include <functional>
#include <string>
#include <utility>

#include <gz/common/Console.hh>
#include <gz/transport/Node.hh>
#include <rclcpp/publisher_base.hpp>

namespace livox_gz_sim
{

class LazySubscription
{
public:
  // subscribe(node, topic) subscribes node to topic and returns its result; it runs
  // on every (re)subscription, so it is also where state spanning messages restarts
  void Init(
    rclcpp::PublisherBase::SharedPtr pub, std::string topic,
    std::function<bool(gz::transport::Node &, const std::string &)> subscribe)
  {
    pub_ = std::move(pub);
    topic_ = std::move(topic);
    subscribe_ = std::move(subscribe);
  }

  // cheap to call every sim iteration: checks the ROS side at most every kPollPeriod
  // of wall time (also while paused; matched subscriptions need no spinning)
  void Poll()
  {
    if (!pub_) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now < next_poll_) {
      return;
    }
    next_poll_ = now + kPollPeriod;
    const bool wanted = pub_->get_subscription_count() > 0;
    if (wanted == subscribed_) {
      return;
    }
    if (!wanted) {
      node_.Unsubscribe(topic_);
      subscribed_ = false;
      gzdbg << "livox_gz_sim: no subscribers on [" << pub_->get_topic_name() <<
        "], unsubscribed from [" << topic_ << "]\n";
      return;
    }
    if (!subscribe_(node_, topic_)) {
      gzerr << "livox_gz_sim: cannot subscribe to [" << topic_ << "]\n";
      pub_.reset();  // give up rather than retry (and report) every poll
      return;
    }
    subscribed_ = true;
    gzdbg << "livox_gz_sim: [" << pub_->get_topic_name() << "] has subscribers, subscribed to [" <<
      topic_ << "]\n";
  }

private:
  static constexpr std::chrono::milliseconds kPollPeriod{100};

  rclcpp::PublisherBase::SharedPtr pub_;
  std::string topic_;
  std::function<bool(gz::transport::Node &, const std::string &)> subscribe_;
  bool subscribed_ = false;
  std::chrono::steady_clock::time_point next_poll_{};
  gz::transport::Node node_;  // last: unsubscribes before the state above goes away
};

}  // namespace livox_gz_sim

#endif  // LAZY_SUBSCRIPTION_HPP_
