#pragma once

#include <deque>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>
#include <numeric>

#include <rclcpp/rclcpp.hpp>

#include "dyknow_node/node.hpp"
#include "dyknow_qoi_interfaces/msg/quality.hpp"
#include "quality_extractor.hpp"

// ── C++17 trait: detect header.stamp ──────────────────────────────────────────
namespace dyknow_detail
{
template<typename T, typename = void>
struct has_header_stamp : std::false_type {};

template<typename T>
struct has_header_stamp<T,
  std::void_t<decltype(std::declval<T>().header.stamp)>>: std::true_type {};
}

namespace dyknow
{

// ── Utility: Rolling Statistics Window ────────────────────────────────────────
struct RollingWindow
{
  static constexpr std::size_t MAX_SIZE = 20;

  std::deque<double> latencies_ms;
  std::deque<double> periods_ms;
  rclcpp::Time last_recv_time{0, 0, RCL_ROS_TIME};
  bool has_last = false;

  void add_latency(double lat_ms)
  {
    latencies_ms.push_back(lat_ms);
    if (latencies_ms.size() > MAX_SIZE) {latencies_ms.pop_front();}
  }

  void add_period(double period_ms)
  {
    periods_ms.push_back(period_ms);
    if (periods_ms.size() > MAX_SIZE) {periods_ms.pop_front();}
  }

  // Modernized C++ math for mean and stddev
  static std::pair<double, double> stats(const std::deque<double> & v)
  {
    if (v.empty()) {return {0.0, 0.0};}

    double sum = std::accumulate(v.begin(), v.end(), 0.0);
    double mean = sum / v.size();

    double sq_sum = std::accumulate(v.begin(), v.end(), 0.0,
        [mean](double acc, double val) {return acc + (val - mean) * (val - mean);});

    double stddev = v.size() > 1 ? std::sqrt(sq_sum / (v.size() - 1)) : 0.0;
    return {mean, stddev};
  }
};


// ── QualityAggregator (ROS 2 Router) ──────────────────────────────────────────
class QualityAggregator
{
public:
  using QualityMsg = dyknow_qoi_interfaces::msg::Quality;

  explicit QualityAggregator(
    std::shared_ptr<dyknow::Node> & nh,
    rclcpp::Publisher<dyknow_qoi_interfaces::msg::Quality>::SharedPtr & quality_pub)
  : nh_(nh), quality_pub_(quality_pub) {}

  template<typename MsgT>
  void add_monitor(
    const std::string & topic,
    const std::string & target_label,
    std::shared_ptr<QualityExtractor<MsgT>> extractor)
  {
    extractor->set_topic(topic);
    auto window = std::make_shared<RollingWindow>();

    auto sub = nh_->rclcpp::Node::create_subscription<MsgT>(
      topic, 10,
      [this, topic, target_label, extractor, window](const typename MsgT::SharedPtr msg) {
        this->process_message<MsgT>(topic, target_label, msg, extractor, window);
      });

    subscriptions_.push_back(sub);
    RCLCPP_INFO(nh_->get_logger(), "QualityAggregator: tracking '%s' → '%s'",
                topic.c_str(), target_label.c_str());
  }

  std::size_t num_monitors() const {return subscriptions_.size();}

private:
  template<typename MsgT>
  void process_message(
    const std::string & topic, const std::string & target_label,
    const typename MsgT::SharedPtr msg,
    std::shared_ptr<QualityExtractor<MsgT>> extractor,
    std::shared_ptr<RollingWindow> window)
  {
    const rclcpp::Time now = nh_->get_clock()->now();

    // 1. Tier 0: Calculate Latency
    if constexpr (dyknow_detail::has_header_stamp<MsgT>::value) {
      const rclcpp::Time stamp(msg->header.stamp);
      if (stamp.nanoseconds() > 0) {
        window->add_latency((now - stamp).nanoseconds() / 1e6);
      }
    }

    // 2. Tier 0: Calculate Throughput
    if (window->has_last) {
      window->add_period((now - window->last_recv_time).nanoseconds() / 1e6);
    }
    window->last_recv_time = now;
    window->has_last = true;

    // 3. Tier 1/2: Extract Domain Accuracy
    double accuracy_mean = std::numeric_limits<double>::quiet_NaN();
    double accuracy_stddev = 0.1;
    try {
      accuracy_mean = extractor->extract_accuracy(*msg);
      accuracy_stddev = extractor->accuracy_stddev(*msg);
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(nh_->get_logger(), *nh_->get_clock(), 5000,
                           "Extractor on '%s' failed: %s", topic.c_str(), e.what());
    }

    // 4. Publish to Planner
    publish_metrics(target_label, now, window, accuracy_mean, accuracy_stddev);
  }

  void publish_metrics(
    const std::string & target_label, const rclcpp::Time & now,
    std::shared_ptr<RollingWindow> window, double acc_mean, double acc_stddev)
  {
    QualityMsg qmsg;
    qmsg.target_label = target_label;
    qmsg.stamp = now;

    auto [lat_mean, lat_std] = RollingWindow::stats(window->latencies_ms);
    qmsg.latency_mean_ms = lat_mean;
    qmsg.latency_stddev_ms = lat_std;

    if (!window->periods_ms.empty()) {
      auto [period_mean, period_std] = RollingWindow::stats(window->periods_ms);
      qmsg.throughput_mean_hz = period_mean > 0.0 ? 1000.0 / period_mean : 0.0;
      qmsg.throughput_stddev_hz = (period_mean > 0.0 && period_std > 0.0) ?
        (1000.0 * period_std) / (period_mean * period_mean) : 0.0;
    }

    qmsg.accuracy_mean = acc_mean;
    qmsg.accuracy_stddev = acc_stddev;

    quality_pub_->publish(qmsg);
  }

  std::shared_ptr<dyknow::Node> nh_;
  rclcpp::Publisher<dyknow_qoi_interfaces::msg::Quality>::SharedPtr quality_pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
};

}  // namespace dyknow
