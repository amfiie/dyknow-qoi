#pragma once

#include <algorithm>
#include <vector>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <dyknow_manager/feasibility_matrix.hpp>

#include "configuration_planner_base.hpp"

namespace dyknow
{

class ConfigurationPlannerCooldown : public ConfigurationPlannerBase
{
public:
  explicit ConfigurationPlannerCooldown(
    std::shared_ptr<dyknow::Node> & nh, 
    int horizon = 10,
    int episode_budget = 3,
    int cooldown_period = 5);

  Change optimise(
    std::vector<TargetSpec> targets, std::vector<QualitySpec> quality_specs,
    ComputationGraph graph, FeasibilityMatrix matrix,
    std::vector<std::string> protections, EpisodeState & state,
    unsigned int verbosity = 0) override;

private:
  int episode_budget_; 
  int cooldown_period_;

  // Returns true if ANY component was pardoned from quarantine.
  bool apply_cooldowns(EpisodeState & state, unsigned int verbosity) const;

  // Evaluates Kalman filters. Returns true if the current plan is stable and we can skip.
  bool attempt_skip_replanning(
    EpisodeState & state, 
    const std::vector<QualitySpec> & quality_specs, 
    bool new_options_available,
    unsigned int verbosity) const;

  // Checks for persistent failures and updates the state's degradation overlay.
  void update_quarantines(
    EpisodeState & state, 
    const std::vector<QualitySpec> & quality_specs, 
    const ComputationGraph & graph, 
    unsigned int verbosity) const;

  // Strategy A: Runs the cost-optimal search excluding degraded components.
  Change plan_with_quarantines(
    const std::vector<TargetSpec> & targets, 
    const ComputationGraph & graph, 
    const FeasibilityMatrix & matrix, 
    const std::vector<std::string> & protections, 
    const EpisodeState & state, 
    unsigned int verbosity);

  // Strategy B: Clears the quarantine and runs a best-effort unfiltered search.
  Change plan_fallback(
    const std::vector<TargetSpec> & targets, 
    const ComputationGraph & graph, 
    const FeasibilityMatrix & matrix, 
    const std::vector<std::string> & protections, 
    EpisodeState & state, 
    unsigned int verbosity);

  // Utility checks
  bool is_persistently_failing(const EpisodeState & state, const QualitySpec & spec) const;
  void log_quality_gap(unsigned int env_id, const EpisodeState & state, const QualitySpec & qs) const;
};

}  // namespace dyknow
