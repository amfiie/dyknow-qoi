#pragma once

#include <map>
#include <rclcpp/rclcpp.hpp>
#include <unordered_map>
#include <algorithm>

#include "configuration_planner_base.hpp"
#include "dyknow_manager/configuration_manager.hpp"
#include "dyknow_node/node.hpp"
#include "dyknow_qoi_interfaces/msg/quality.hpp"
#include "dyknow_qoi_interfaces/srv/add_qo_i_target.hpp"
#include "dyknow_qoi_interfaces/msg/monitor_request.hpp"
#include "dyknow_qoi_manager/episode_state.hpp"
#include "dyknow_qoi_monitor/quality_spec.hpp"

namespace dyknow
{

class ConfigurationManagerExtended : public ConfigurationManager
{
public:
  explicit ConfigurationManagerExtended(std::shared_ptr<dyknow::Node> & nh);

  void addTargetExtendedCallback(
    const std::shared_ptr<dyknow_qoi_interfaces::srv::AddQoITarget::Request> req,
    std::shared_ptr<dyknow_qoi_interfaces::srv::AddQoITarget::Response> res);
  void removeTargetExtendedCallback(
    const std::shared_ptr<dyknow_interfaces::srv::RemoveTarget::Request> req,
    std::shared_ptr<dyknow_interfaces::srv::RemoveTarget::Response> res);

  void set_quality_spec(unsigned int env_id, QualitySpec spec);
  void clear_quality_specs(unsigned int env_id);
  const EpisodeState * get_episode_state(unsigned int env_id) const;
  void processRepairs() override;
  void update_quality_observation(unsigned int env_id, const QualityObservation & obs);

private:
  void trigger_repair_all();
  void on_quality_observation(const dyknow_qoi_interfaces::msg::Quality::SharedPtr & msg);

  rclcpp::Service<dyknow_qoi_interfaces::srv::AddQoITarget>::SharedPtr add_target_extended_service_;
  rclcpp::Service<dyknow_interfaces::srv::RemoveTarget>::SharedPtr remove_target_extended_service_;

  rclcpp::Publisher<dyknow_qoi_interfaces::msg::MonitorRequest>::SharedPtr monitor_req_pub_;

  rclcpp::Subscription<dyknow_qoi_interfaces::msg::Quality>::SharedPtr quality_obs_sub_;
  rclcpp::TimerBase::SharedPtr repair_timer_;

  std::unique_ptr<ConfigurationPlannerBase> quality_planner_;
  std::map<unsigned int, EpisodeState> episode_states_;
  std::map<unsigned int, std::vector<QualitySpec>> quality_specs_;
  std::unordered_map<std::string, std::vector<unsigned int>> target_to_envs_;
};

}  // namespace dyknow
