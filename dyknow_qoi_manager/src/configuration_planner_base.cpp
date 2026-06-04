#include "dyknow_qoi_manager/configuration_planner_base.hpp"

#include <memory>

#include "dyknow_qoi_manager/bfs_search.hpp"
#include "dyknow_qoi_manager/plan_search.hpp"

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
  EpisodeState & state,
  unsigned int verbosity)
{

  return optimise(targets, graph, matrix, protections, state, verbosity);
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
  EpisodeState & state,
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

  PipelineCost pipeline_cost;
  Change delta = search_->find(targets, graph, matrix, protections, costs, pipeline_cost, nh_, verbosity);

  // Cache the steady-state pipeline cost for this and future episodes!
  state.current_pipeline_cost = pipeline_cost;

  return delta;
}

Change ConfigurationPlannerBase::optimise(Environment * env, EpisodeState & state, unsigned int verbosity)
{
  return optimise(
    env->getTargets(), env->getComputationGraph(),
    env->getMatrix(), env->getProtections(), state, verbosity);
}

}  // namespace dyknow
