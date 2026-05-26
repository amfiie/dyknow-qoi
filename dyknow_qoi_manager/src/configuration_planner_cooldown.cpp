#include "dyknow_qoi_manager/configuration_planner_cooldown.hpp"

namespace dyknow
{

ConfigurationPlannerCooldown::ConfigurationPlannerCooldown(
  std::shared_ptr<dyknow::Node> & nh, int horizon, int episode_budget, int cooldown_period)
: ConfigurationPlannerBase(nh, horizon),
  episode_budget_(episode_budget),
  cooldown_period_(cooldown_period)
{
}

Change ConfigurationPlannerCooldown::optimise(
  std::vector<TargetSpec> targets, std::vector<QualitySpec> quality_specs,
  ComputationGraph graph, FeasibilityMatrix matrix,
  std::vector<std::string> protections, EpisodeState & state,
  unsigned int verbosity)
{
  const unsigned int env_id = state.env_id;
  bool force_replan = false;

  RCLCPP_INFO(nh_->get_logger(),
      "[Planner | Cooldown | Env:%u | Ep:%d] Start Planning (Number of observations: %d).",
                  env_id, state.episode_count, static_cast<int>(state.observation_history.size()));

  // TRIGGER 1: First boot
  if (state.episode_count <= 2) {
    force_replan = true;
  }

  // TRIGGER 2: Cooldown Expiration (Exploration)
  if (apply_cooldowns(state, verbosity)) {
    force_replan = true;
  }

  // TRIGGER 3: Quality Violation (Exploitation)
  // We use the observation_history size as a "Grace Period".
  // Because it clears on topology changes, this ensures we let the Kalman filter settle.
  bool in_grace_period = state.observation_history.size() < static_cast<size_t>(episode_budget_);

  if (!in_grace_period) {
    for (const auto & spec : quality_specs) {
      if (!state.will_satisfy(spec, 2.0)) { // The Kalman Filter explicitly predicts failure!

        if (verbosity > 0) {log_quality_gap(env_id, state, spec);}

        // Quarantine whatever is currently running
        update_quarantines(state, graph, verbosity);

        force_replan = true;
        break; // One violation is enough to trigger a teardown
      }
    }
  }

  // If no triggers were hit, the system is mathematically stable. Do nothing.
  if (!force_replan) {
    if (verbosity > 0) {
      RCLCPP_INFO(nh_->get_logger(),
          "[Planner | Cooldown | Env:%u | Ep:%d] Pipeline stable (Grace: %s). Skipping.",
                  env_id, state.episode_count, in_grace_period ? "Active" : "Cleared");
    }
    return Change{};
  }

  // --- Proceed with RHO Planning ---
  Change best_change = plan_with_quarantines(
      targets, graph, matrix, protections, state, verbosity);

  if (best_change.size() == 0) {
    best_change = plan_fallback(
        targets, graph, matrix, protections, state, verbosity);
  }

  if (verbosity > 0) {
    RCLCPP_INFO(nh_->get_logger(),
        "[Planner | Cooldown | Env:%u | Ep:%d] Replanning phase complete.",
                env_id, state.episode_count);
  }

  return best_change;
}

bool ConfigurationPlannerCooldown::apply_cooldowns(
  EpisodeState & state,
  unsigned int verbosity) const
{
  std::vector<std::string> components_to_restore;

  for (const auto & [label, record] : state.degradation_overlay_.get_records()) {
    if (state.episode_count - record.episode_degraded >= cooldown_period_) {
      components_to_restore.push_back(label);
    }
  }

  for (const auto & label : components_to_restore) {
    state.degradation_overlay_.restore(label);
  }

  if (!components_to_restore.empty() && verbosity > 0) {
    RCLCPP_INFO(nh_->get_logger(),
                "[Planner | Cooldown | Env:%u | Ep:%d] Cooldown expired. Restored %zu component(s).",
                state.env_id, state.episode_count, components_to_restore.size());
  }

  return !components_to_restore.empty();
}

bool ConfigurationPlannerCooldown::update_quarantines(
  EpisodeState & state, const ComputationGraph & graph, unsigned int verbosity) const
{
  bool quarantined_new = false;

  for (const auto & cu : graph.computationUnits) {
    // Only quarantine nodes that actually process data (i.e. sink nodes, skip source nodes)
    bool is_protected = std::any_of(graph.transformations.begin(), graph.transformations.end(),
        [&](const TransformationSpec & tf) {return tf.label == cu.type && tf.is_protected;});

    if (!is_protected && !state.degradation_overlay_.is_degraded(cu.type)) {
      state.degradation_overlay_.degrade(cu.type, state.episode_count);
      quarantined_new = true;

      if (verbosity > 0) {
        RCLCPP_WARN(nh_->get_logger(),
                    "[Planner | Cooldown | Env:%u | Ep:%d] Quarantined degraded component: '%s'.",
                    state.env_id, state.episode_count, cu.type.c_str());
      }
    }
  }
  return quarantined_new;
}

Change ConfigurationPlannerCooldown::plan_with_quarantines(
  const std::vector<TargetSpec> & targets, const ComputationGraph & graph,
  const FeasibilityMatrix & /*matrix*/, const std::vector<std::string> & protections,
  const EpisodeState & state, unsigned int verbosity)
{
  if (state.degradation_overlay_.empty()) {return Change{};}

  ComputationGraph filtered_graph = state.filter_graph(graph);
  if (filtered_graph.transformations.empty()) {return Change{};}

  FeasibilityMatrix filtered_matrix(filtered_graph.transformations);
  Change best_change = ConfigurationPlannerBase::optimise(
    targets, filtered_graph, filtered_matrix, protections, verbosity);

  if (best_change.size() > 0 && verbosity > 0) {
    RCLCPP_INFO(nh_->get_logger(),
                "[Planner | Cooldown | Env:%u | Ep:%d] Found optimal plan (Excluded %zu quarantined components).",
                state.env_id, state.episode_count, state.degradation_overlay_.size());
  }

  return best_change;
}

Change ConfigurationPlannerCooldown::plan_fallback(
  const std::vector<TargetSpec> & targets, const ComputationGraph & graph,
  const FeasibilityMatrix & matrix, const std::vector<std::string> & protections,
  EpisodeState & state, unsigned int verbosity)
{
  if (!state.degradation_overlay_.empty()) {
    if (verbosity > 0) {
      RCLCPP_WARN(nh_->get_logger(),
                  "[Planner | Cooldown | Env:%u | Ep:%d] CRITICAL: No feasible alternatives. Lifting quarantine and running best-effort fallback.",
                  state.env_id, state.episode_count);
    }
    state.degradation_overlay_.clear();
  }

  return ConfigurationPlannerBase::optimise(targets, graph, matrix, protections, verbosity);
}

void ConfigurationPlannerCooldown::log_quality_gap(
  unsigned int env_id, const EpisodeState & state,
  const QualitySpec & qs) const
{
  const FilteredQuality * fq = state.get_filtered_estimate(qs.target_label);
  if (!fq) {return;}

  RCLCPP_WARN(nh_->get_logger(),
              "[Planner | Cooldown | Env:%u | Ep:%d] Persistent failure on '%s'. Accuracy: %.2f (%.2f <= Need <= %.2f). Latency: %.1fms (Need <= %.1fms). Throughput: %.1fHz (Need >= %.1fHz).",
              env_id, state.episode_count, qs.target_label.c_str(),
              fq->accuracy_mean, qs.min_accuracy, qs.max_accuracy,
              fq->latency_mean_ms, qs.max_latency_ms, fq->throughput_mean_hz, qs.min_throughput_hz);
}

}  // namespace dyknow
