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
#include "dyknow_qoi_interfaces/srv/manage_monitor.hpp"
#include "dyknow_qoi_interfaces/msg/episode_meta.hpp"
#include "dyknow_qoi_manager/episode_state.hpp"
#include "dyknow_qoi_monitor/quality_spec.hpp"
#include "dyknow_interfaces/srv/repair.hpp"


namespace dyknow
{

class ConfigurationManagerExtended : public ConfigurationManager
{
public:
  explicit ConfigurationManagerExtended(std::shared_ptr<dyknow::Node> & nh);
  ~ConfigurationManagerExtended();

  void addTargetExtendedCallback(
    const std::shared_ptr<dyknow_qoi_interfaces::srv::AddQoITarget::Request> req,
    std::shared_ptr<dyknow_qoi_interfaces::srv::AddQoITarget::Response> res);
  void removeTargetExtendedCallback(
    const std::shared_ptr<dyknow_interfaces::srv::RemoveTarget::Request> req,
    std::shared_ptr<dyknow_interfaces::srv::RemoveTarget::Response> res);

  void set_quality_spec(unsigned int env_id, QualitySpec spec);
  // void clear_quality_specs(unsigned int env_id);
  const EpisodeState * get_episode_state(unsigned int env_id) const;
  void processRepairs() override;
  void update_quality_observation(unsigned int env_id, const QualityObservation & obs);

private:
  void trigger_repair_all();
  void on_quality_observation(const dyknow_qoi_interfaces::msg::Quality::SharedPtr msg);

  void startPlanningCallback(const std::shared_ptr<dyknow_interfaces::srv::Repair::Request> req, std::shared_ptr<dyknow_interfaces::srv::Repair::Response> res);

  void publish_metas(unsigned int env_id, const EpisodeState & state, bool new_topology, double cost, rclcpp::Duration duration);
  
  void start_timer();
  void stop_timer();

  void log_quality_gap(
  unsigned int env_id, const EpisodeState & state,
  const QualitySpec & qs) const;

  rclcpp::Service<dyknow_qoi_interfaces::srv::AddQoITarget>::SharedPtr add_target_extended_service_;
  rclcpp::Service<dyknow_interfaces::srv::RemoveTarget>::SharedPtr remove_target_extended_service_;

  rclcpp::Client<dyknow_qoi_interfaces::srv::ManageMonitor>::SharedPtr monitor_client_;

  rclcpp::Subscription<dyknow_qoi_interfaces::msg::Quality>::SharedPtr quality_obs_sub_;
  rclcpp::TimerBase::SharedPtr repair_timer_;

  rclcpp::Publisher<dyknow_qoi_interfaces::msg::EpisodeMeta>::SharedPtr episode_meta_pub_;

  rclcpp::Service<dyknow_interfaces::srv::Repair>::SharedPtr startPlanningService;

  std::unique_ptr<ConfigurationPlannerBase> quality_planner_;
  std::map<unsigned int, EpisodeState> episode_states_;
  std::map<unsigned int, std::vector<QualitySpec>> quality_specs_;
  std::unordered_map<std::string, std::vector<unsigned int>> target_to_envs_;
};

}  // namespace dyknow
