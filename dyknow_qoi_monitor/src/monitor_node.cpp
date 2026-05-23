#include "dyknow_qoi_monitor/monitor_node.hpp"
#include <rclcpp_components/register_node_macro.hpp>

#include <std_msgs/msg/float64.hpp>


namespace dyknow
{

MonitorNode::MonitorNode(const rclcpp::NodeOptions & options)
: nh_(std::make_shared<dyknow::Node>("monitor_node", options))
  , plugin_loader_("dyknow_qoi_monitor", "dyknow::ExtractorPluginBase")
{
  shared_quality_pub_ = nh_->rclcpp::Node::create_publisher<dyknow_qoi_interfaces::msg::Quality>(
    "/quality_observations", 10);

  monitor_srv_ = nh_->rclcpp::Node::create_service<dyknow_qoi_interfaces::srv::ManageMonitor>(
    "/qoi/manage_monitor",
    std::bind(&MonitorNode::requestCallback, this, std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(nh_->get_logger(), "QoI Monitor Node initialized as a Component.");
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MonitorNode::get_node_base_interface() const
{
  return nh_->get_node_base_interface();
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

    auto new_aggregator = std::make_shared<QualityAggregator>(nh_, shared_quality_pub_);

    try {
      // 1. Dynamically load the user's code using the string they provided
      std::shared_ptr<dyknow::ExtractorPluginBase> plugin =
        plugin_loader_.createSharedInstance(req->extractor_type);

      // 2. The Bridge wires the Extractor to the Aggregator automatically
      plugin->setup_monitor(req->topic, req->target_label, new_aggregator);

      // 3. Store the active aggregator to keep subscriptions alive
      active_aggregators_[req->target_label] = new_aggregator;

      res->success = true;
      res->message = "Extractor plugin loaded successfully.";
      RCLCPP_INFO(nh_->get_logger(), "Loaded plugin '%s' for %s",
                  req->extractor_type.c_str(), req->target_label.c_str());

    } catch (pluginlib::PluginlibException & ex) {
      res->success = false;
      res->message = std::string("Failed to load extractor plugin: ") + ex.what();
      RCLCPP_ERROR(nh_->get_logger(), "%s", res->message.c_str());
      return;
    }

  } else if (req->action == dyknow_qoi_interfaces::srv::ManageMonitor::Request::STOP) {
    size_t removed = active_aggregators_.erase(req->target_label);
    res->success = true;
    res->message = removed > 0 ? "Monitor stopped." : "No active monitor found to stop.";
  }

  RCLCPP_INFO_THROTTLE(nh_->get_logger(), *nh_->get_clock(), 1000,
                         "Monitor received message. Aggregator size: %zu",
                         active_aggregators_.size());
}

}  // namespace dyknow

// Register as a ROS 2 component so it can be dynamically loaded into the container
RCLCPP_COMPONENTS_REGISTER_NODE(dyknow::MonitorNode)
