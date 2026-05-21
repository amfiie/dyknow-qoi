#pragma once

#include <map>
#include <rclcpp/rclcpp.hpp>

#include "configuration_planner_base.hpp"
#include "dyknow_manager/configuration_manager.hpp"
#include "dyknow_node/node.hpp"
#include "dyknow_quality_interfaces/msg/quality.hpp"
#include "dyknow_quality_monitor/episode_state.hpp"
#include "dyknow_quality_monitor/quality_spec.hpp"

namespace dyknow
{

class ConfigurationManagerExtended : public ConfigurationManager
{
public:
  explicit ConfigurationManagerExtended(std::shared_ptr<dyknow::Node> & nh);
  void set_quality_spec(unsigned int env_id, QualitySpec spec);
  void clear_quality_specs(unsigned int env_id);
  const EpisodeState * get_episode_state(unsigned int env_id) const;
  void processRepairs() override;
  void update_quality_observation(unsigned int env_id, const QualityObservation & obs);

private:
  void trigger_repair_all();
  void on_quality_observation(const dyknow_quality_interfaces::msg::Quality::SharedPtr & msg);

  rclcpp::Subscription<dyknow_quality_interfaces::msg::Quality>::SharedPtr quality_obs_sub_;
  rclcpp::TimerBase::SharedPtr repair_timer_;

  std::unique_ptr<ConfigurationPlannerBase> quality_planner_;
  std::map<unsigned int, EpisodeState> episode_states_;
  std::map<unsigned int, std::vector<QualitySpec>> quality_specs_;

}  // namespace dyknow
