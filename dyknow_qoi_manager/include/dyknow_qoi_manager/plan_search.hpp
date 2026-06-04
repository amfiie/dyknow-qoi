#pragma once

#include <functional>
#include <memory>
#include <vector>

#include "dyknow_manager/change.hpp"
#include "dyknow_manager/environment.hpp"
#include "dyknow_manager/feasibility_matrix.hpp"
#include "dyknow_manager/target_spec.hpp"
#include "dyknow_manager/transformation_spec.hpp"
#include "dyknow_node/node.hpp"

namespace dyknow
{

struct PipelineCost {
  double one_time_labour = 0.0; // The "Spawn" penalty
  double ongoing_upkeep = 0.0;  // The "Reuse" / Execution cost
};

/// Encapsulates the de Leng cost formula (§7.3 Def 7.18) for a single planning call.
///
/// spawn(spec) = labour(spec) + H × upkeep(spec)   — total cost for a NEW CU over H episodes
/// reuse(spec) = H × upkeep(spec)                  — ongoing cost for a RUNNING CU over H episodes
struct CostModel
{
  std::function<double(const TransformationSpec &)> spawn;
  std::function<double(const TransformationSpec &)> reuse;
};

/// Abstract interface for cost-optimal configuration search.
///
/// Implement this to swap BFS for A*, MCTS, or any other algorithm.
/// Pass to ConfigurationPlannerBase constructor; default is BFSSearch.
class PlanSearch
{
public:
  virtual ~PlanSearch() = default;

  /// Find the minimum-cost Change satisfying all targets.
  /// Returns an empty Change if no feasible plan exists.
  ///
  /// @param matrix  Non-const: FeasibilityMatrix::getValid() / decode() are non-const methods.
  virtual dyknow::Change find(
    const std::vector<TargetSpec> & targets,
    const ComputationGraph & graph,
    FeasibilityMatrix & matrix,
    const std::vector<std::string> & protections,
    const CostModel & costs,
    PipelineCost & pipeline_cost,
    std::shared_ptr<dyknow::Node> nh,
    unsigned int verbosity = 0) = 0;
};

}  // namespace dyknow
