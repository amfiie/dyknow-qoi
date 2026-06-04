#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>

// Legacy includes
#include "dyknow_manager/change.hpp"
#include "dyknow_manager/environment.hpp"
#include "dyknow_manager/feasibility_matrix.hpp"
#include "dyknow_manager/target_spec.hpp"
#include "dyknow_node/node.hpp"

// QoI includes
#include "dyknow_qoi_manager/plan_search.hpp"
#include "dyknow_qoi_manager/episode_state.hpp"
#include "dyknow_qoi_monitor/quality_spec.hpp"


namespace dyknow
{

class ConfigurationPlannerBase
{
public:
  explicit ConfigurationPlannerBase(
    std::shared_ptr<dyknow::Node> & nh,
    int horizon = 10,
    std::unique_ptr<PlanSearch> search = nullptr);  // nullptr → BFSSearch

  virtual ~ConfigurationPlannerBase() = default;

  // ── Layer 1: quality-aware (override in subclasses) ─────────────────────────

  virtual Change optimise(
    std::vector<TargetSpec> targets, std::vector<QualitySpec> quality_specs,
    ComputationGraph graph, FeasibilityMatrix matrix,
    std::vector<std::string> protections, EpisodeState & state,
    unsigned int verbosity = 0);

  virtual Change optimise(
    Environment * env, std::vector<QualitySpec> quality_specs,
    EpisodeState & state, unsigned int verbosity = 0);

  // ── Layer 2: cost-optimal search ────────────────────────────────────────────

  Change optimise(
    std::vector<TargetSpec> targets, ComputationGraph graph,
    FeasibilityMatrix matrix, std::vector<std::string> protections,
    EpisodeState & state,
    unsigned int verbosity = 0);

  Change optimise(Environment * env, EpisodeState & state, unsigned int verbosity = 0);

  // virtual void handle_violation(TFId id, int current_episode);
  // virtual void evaluate_restoration(int current_episode);

protected:
  double labourCost(const TransformationSpec & spec) const {return spec.cost;}
  double upkeepCost(const TransformationSpec & spec) const {return spec.upkeep;}

  std::shared_ptr<dyknow::Node> nh_;
  int horizon_;  ///< H in de Leng cost formula (episodes to amortise over)

  EpisodeState episode_state_;

private:
  std::unique_ptr<PlanSearch> search_;
};

} // namespace dyknow
