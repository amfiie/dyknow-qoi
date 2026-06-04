#include "dyknow_qoi_manager/configuration_planner_base.hpp"

#include <memory>

#include "dyknow_qoi_manager/bfs_search.hpp"

namespace dyknow
{

ConfigurationPlannerBase::ConfigurationPlannerBase(
  std::shared_ptr<dyknow::Node> & nh,
  int horizon,
  std::unique_ptr<PlanSearch> search)
: nh_(nh),
  horizon_(horizon),
  search_(search ? std::move(search) : std::make_unique<BFSSearch>())
{
}

// ── Layer 1: quality-aware defaults ────────────────────────────────────────────
//
// This base-class implementation intentionally ignores quality_specs and state,
// falling back to the Tier 1 cost-optimal search.
//
// Why: any planner that only cares about cost (no quality awareness) can inherit
// ConfigurationPlannerBase and implement Tier 1 only.  ConfigurationManagerExtended
// always calls Tier 2, so this default makes cost-only planners work without changes.
//
// Subclasses (e.g. ConfigurationPlannerRHO) override this to add quality logic.

Change ConfigurationPlannerBase::optimise(
  std::vector<TargetSpec> targets,
  std::vector<QualitySpec>/*quality_specs — not used in base class*/,
  ComputationGraph graph,
  FeasibilityMatrix matrix,
  std::vector<std::string> protections,
  EpisodeState &/*state — not used in base class*/,
  unsigned int verbosity)
{

  return optimise(targets, graph, matrix, protections, verbosity);
}

Change ConfigurationPlannerBase::optimise(
  Environment * env,
  std::vector<QualitySpec> quality_specs,
  EpisodeState & state,
  unsigned int verbosity)
{
  return optimise(
    env->getTargets(), quality_specs, env->getComputationGraph(),
    env->getMatrix(), env->getProtections(), state, verbosity);
}

// ── Layer 2: cost-optimal search ───────────────────────────────────────────────

Change ConfigurationPlannerBase::optimise(
  std::vector<TargetSpec> targets,
  ComputationGraph graph,
  FeasibilityMatrix matrix,
  std::vector<std::string> protections,
  unsigned int verbosity)
{
  // Build the de Leng cost model (§7.3 Def 7.18):
  //   spawn cost = labour(spec) + H × upkeep(spec)   — new CU over H episodes
  //   reuse cost =               H × upkeep(spec)    — running CU, no labour
  CostModel costs{
    [this](const TransformationSpec & spec) {
      // RCLCPP_INFO(nh_->get_logger(),
      //   "[Planner | Base] Spawn Cost - TF: %s, Horizon: %d, Cost: %f, Labour: %f, Upkeep: %f.",
      //   spec.label.c_str(), horizon_, labourCost(spec) + horizon_ * upkeepCost(spec), labourCost(spec), upkeepCost(spec));

      return labourCost(spec) + horizon_ * upkeepCost(spec);
    },
    [this](const TransformationSpec & spec) {
      // RCLCPP_INFO(nh_->get_logger(),
      //   "[Planner | Base] Reuse Cost - TF: %s, Horizon: %d, Cost: %f, Labour: %f, Upkeep: %f..",
      //   spec.label.c_str(), horizon_, horizon_ * upkeepCost(spec), labourCost(spec), upkeepCost(spec));

      return horizon_ * upkeepCost(spec);
    }
  };
  std::pair<dyknow::Change, dyknow::PlanNode*> result = search_->find(targets, graph, matrix, protections, costs, nh_, verbosity);

  return result.first;
}

Change ConfigurationPlannerBase::optimise(Environment * env, unsigned int verbosity)
{
  return optimise(
    env->getTargets(), env->getComputationGraph(),
    env->getMatrix(), env->getProtections(), verbosity);
}

}  // namespace dyknow
