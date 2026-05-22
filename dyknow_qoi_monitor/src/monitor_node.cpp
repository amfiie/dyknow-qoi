#include "dyknow_qoi_monitor/monitor_node.hpp"
#include <rclcpp_components/register_node_macro.hpp>

#include <std_msgs/msg/float64.hpp>


namespace dyknow
{

MonitorNode::MonitorNode(const rclcpp::NodeOptions & options)
: node_(std::make_shared<dyknow::Node>("qoi_monitor_node", options))
{
  shared_quality_pub_ = node_->create_publisher<dyknow_qoi_interfaces::msg::Quality>(
    "/quality_observations", 10, false);

  monitor_srv_ = node_->create_service<dyknow_qoi_interfaces::srv::ManageMonitor>(
    "/qoi/manage_monitor",
    std::bind(&MonitorNode::requestCallback, this, std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(node_->get_logger(), "QoI Monitor Node initialized as a Component.");
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MonitorNode::get_node_base_interface() const
{
  return node_->get_node_base_interface();
}

void MonitorNode::requestCallback(
  const std::shared_ptr<dyknow_qoi_interfaces::srv::ManageMonitor::Request> req,
  std::shared_ptr<dyknow_qoi_interfaces::srv::ManageMonitor::Response> res)
{
  if (req->action == dyknow_qoi_interfaces::srv::ManageMonitor::Request::START) {

    if (active_aggregators_.find(req->target_label) != active_aggregators_.end()) {
      res->success = false;
      res->message = "Monitor already running for this target.";
      return;
    }

    auto new_aggregator = std::make_shared<QualityAggregator>(*node_, shared_quality_pub_);

    // The Extractor Factory
    if (req->extractor_type == "Passthrough_Float64") {
      auto ext = std::make_shared<PassthroughExtractor<std_msgs::msg::Float64>>();
      new_aggregator->add_monitor<std_msgs::msg::Float64>(req->topic, req->target_label, ext);
    }
    // else if (req->extractor_type == "NormalStochastic_Float64") {
    //   auto ext = std::make_shared<NormalStochasticExtractor<std_msgs::msg::Float64>>();
    //   new_aggregator->add_monitor<std_msgs::msg::Float64>(req->topic, req->target_label, ext);
    // }
    else {
      res->success = false;
      res->message = "Unknown extractor type: " + req->extractor_type;
      RCLCPP_ERROR(node_->get_logger(), "%s", res->message.c_str());
      return;
    }

    active_aggregators_[req->target_label] = new_aggregator;
    res->success = true;
    res->message = "Monitor started successfully.";
    RCLCPP_INFO(node_->get_logger(), "Started monitoring %s", req->target_label.c_str());
  } else if (req->action == dyknow_qoi_interfaces::srv::ManageMonitor::Request::STOP) {
    size_t removed = active_aggregators_.erase(req->target_label);
    res->success = true;
    res->message = removed > 0 ? "Monitor stopped." : "No active monitor found to stop.";
  }
}

}  // namespace dyknow

// Register as a ROS 2 component so it can be dynamically loaded into the container
RCLCPP_COMPONENTS_REGISTER_NODE(dyknow::MonitorNode)
