#pragma once

#include "dyknow_qoi_manager/plan_search.hpp"

namespace dyknow
{

/// Cost-optimal BFS search over transformation candidates.
///
/// Ports the legacy dyknow::ConfigurationPlanner algorithm with:
///   - RAII memory management (unique_ptr child ownership, no raw new/delete)
///   - All state local to find() — no class member variables
///   - Explicit de Leng cost model via CostModel (spawn vs reuse)
///
/// To swap this for A* or another algorithm, implement PlanSearch and pass it
/// to ConfigurationPlannerBase constructor.
class BFSSearch : public PlanSearch
{
public:
  BFSSearch() = default;

  dyknow::Change find(
    const std::vector<TargetSpec> & targets,
    const ComputationGraph & graph,
    FeasibilityMatrix & matrix,
    const std::vector<std::string> & protections,
    const CostModel & costs,
    PipelineCost & pipeline_cost,
    std::shared_ptr<dyknow::Node> nh,
    unsigned int verbosity = 0) override;

  static constexpr int    MAX_EXPANSIONS = 100000;
  static constexpr double MAX_TIME_SEC = 10.0;
};

}  // namespace dyknow
