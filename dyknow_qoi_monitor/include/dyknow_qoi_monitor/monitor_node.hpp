#pragma once

#include <memory>
#include <string>
#include <unordered_map>
#include <pluginlib/class_loader.hpp>

#include <rclcpp/rclcpp.hpp>

#include "dyknow_node/node.hpp"
#include "dyknow_qoi_monitor/quality_aggregator.hpp"
#include "dyknow_qoi_monitor/extractor_plugin_base.hpp"
#include "dyknow_qoi_monitor/quality_extractor.hpp"
#include "dyknow_qoi_interfaces/srv/manage_monitor.hpp"
#include "dyknow_qoi_interfaces/msg/quality.hpp"


namespace dyknow
{

class MonitorNode
{
public:
  explicit MonitorNode(const rclcpp::NodeOptions & options);
  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() const;

private:
  void requestCallback(
    const std::shared_ptr<dyknow_qoi_interfaces::srv::ManageMonitor::Request> req,
    std::shared_ptr<dyknow_qoi_interfaces::srv::ManageMonitor::Response> res);

  std::shared_ptr<dyknow::Node> nh_;
  rclcpp::Publisher<dyknow_qoi_interfaces::msg::Quality>::SharedPtr shared_quality_pub_;
  rclcpp::Service<dyknow_qoi_interfaces::srv::ManageMonitor>::SharedPtr monitor_srv_;
  std::unordered_map<std::string, std::shared_ptr<QualityAggregator>> active_aggregators_;
  pluginlib::ClassLoader<dyknow::ExtractorPluginBase> plugin_loader_;
};

}  // namespace dyknow
