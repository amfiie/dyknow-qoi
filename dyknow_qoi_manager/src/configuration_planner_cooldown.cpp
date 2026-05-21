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
  std::vector<TargetSpec> targets,
  std::vector<QualitySpec> quality_specs,
  ComputationGraph graph, FeasibilityMatrix matrix,
  std::vector<std::string> protections, EpisodeState & state,
  unsigned int verbosity)
{
  const unsigned int env_id = state.env_id;

  // Step 1: Process cooldowns FIRST so they don't get frozen by stable fallbacks.
  bool new_options_available = apply_cooldowns(state, verbosity);

  // Step 2: Can we confidently skip replanning?
  if (attempt_skip_replanning(state, quality_specs, new_options_available, verbosity)) {
    return Change{};
  }

  // Step 3: Check for NEW failures and quarantine bad components.
  update_quarantines(state, quality_specs, graph, verbosity);

  // Step 4: Try to find a plan using only the "healthy" components
  Change best_change = plan_with_quarantines(
      targets, graph, matrix, protections, state, verbosity);

  // Step 5: Fallback if no healthy plan exists
  if (best_change.size() == 0) {
    best_change = plan_fallback(
        targets, graph, matrix, protections, state, verbosity);
  }

  if (verbosity > 0) {
    RCLCPP_INFO(nh_->get_logger(), "[RHO env=%u ep=%d] Replanning complete.", 
                env_id, state.episode_count);
  }

  return best_change;
}

bool ConfigurationPlannerCooldown::apply_cooldowns(EpisodeState & state, unsigned int verbosity) const
{
  std::vector<std::string> components_to_restore;

  for (const auto& [label, record] : state.degradation_overlay_.get_records()) {
    if (state.episode_count - record.episode_degraded >= cooldown_period_) {
      components_to_restore.push_back(label);
    }
  }

  for (const auto& label : components_to_restore) {
    state.degradation_overlay_.restore(label);
  }

  if (!components_to_restore.empty() && verbosity > 0) {
    RCLCPP_INFO(nh_->get_logger(),
                "[RHO env=%u ep=%d] %zu component(s) restored from cooldown.",
                state.env_id, state.episode_count, components_to_restore.size());
  }

  return !components_to_restore.empty();
}

bool ConfigurationPlannerCooldown::attempt_skip_replanning(
  EpisodeState & state, 
  const std::vector<QualitySpec> & quality_specs, 
  bool new_options_available,
  unsigned int verbosity) const
{
  if (state.episode_count == 0) return false;

  // Cost optimisation over stability: If a cheaper component cooled down, force a search.
  if (new_options_available) {
    if (verbosity > 0) {
      RCLCPP_INFO(nh_->get_logger(),
                  "[RHO env=%u ep=%d] New components available. Forcing replan for cost optimisation.",
                  state.env_id, state.episode_count);
    }
    return false; 
  }

  if (quality_specs.empty()) {
    if (state.last_episode_satisfied && verbosity > 0) {
      RCLCPP_INFO(nh_->get_logger(),
                  "[RHO env=%u ep=%d] No quality specs; last episode satisfied — skipping.",
                  state.env_id, state.episode_count);
    }
    return state.last_episode_satisfied;
  }

  for (const auto & spec : quality_specs) {
    if (!state.will_satisfy(spec, 2.0)) {
      return false; // Quality dropping, MUST replan
    }
  }

  const bool was_degraded = !state.degradation_overlay_.empty();
  state.degradation_overlay_.clear();  

  if (!was_degraded) {
    if (verbosity > 0) {
      RCLCPP_INFO(nh_->get_logger(),
                  "[RHO env=%u ep=%d] Filtered quality within 2σ bounds — skipping replanning.",
                  state.env_id, state.episode_count);
    }
    return true; 
  }

  if (verbosity > 0) {
    RCLCPP_INFO(nh_->get_logger(),
                "[RHO env=%u ep=%d] Quality recovered — replanning for cost optimisation.",
                state.env_id, state.episode_count);
  }
  return false; 
}

void ConfigurationPlannerCooldown::update_quarantines(
  EpisodeState & state, 
  const std::vector<QualitySpec> & quality_specs, 
  const ComputationGraph & graph, 
  unsigned int verbosity) const
{
  bool any_persistent_failure = false;
  for (const auto & spec : quality_specs) {
    if (is_persistently_failing(state, spec)) {
      any_persistent_failure = true;
      if (verbosity > 0) log_quality_gap(state.env_id, state, spec);
      break;
    }
  }

  if (!any_persistent_failure) return;

  for (const auto & cu : graph.computationUnits) {
    bool has_inputs = std::any_of(graph.transformations.begin(), graph.transformations.end(),
        [&](const TransformationSpec & tf) { return tf.label == cu.type && !tf.inPorts.empty(); });

    if (has_inputs && !state.degradation_overlay_.is_degraded(cu.type)) {
      state.degradation_overlay_.degrade(cu.type, state.episode_count);
      if (verbosity > 0) {
        RCLCPP_WARN(nh_->get_logger(),
                    "[RHO env=%u] CU type '%s' marked quality-degraded.",
                    state.env_id, cu.type.c_str());
      }
    }
  }
}

Change ConfigurationPlannerCooldown::plan_with_quarantines(
  const std::vector<TargetSpec> & targets, 
  const ComputationGraph & graph, 
  const FeasibilityMatrix & /* matrix */, 
  const std::vector<std::string> & protections, 
  const EpisodeState & state, 
  unsigned int verbosity)
{
  if (state.degradation_overlay_.empty()) {
    return Change{};
  }

  ComputationGraph filtered_graph = state.filter_graph(graph);

  if (filtered_graph.transformations.empty()) {
    return Change{}; 
  }

  FeasibilityMatrix filtered_matrix(filtered_graph.transformations);
  Change best_change = ConfigurationPlannerBase::optimise(
    targets, filtered_graph, filtered_matrix, protections, verbosity);

  if (best_change.size() > 0 && verbosity > 0) {
    RCLCPP_INFO(nh_->get_logger(),
                "[RHO env=%u ep=%d] Quality-filtered plan found (excluded %zu degraded type(s)).",
                state.env_id, state.episode_count, state.degradation_overlay_.size());
  }

  return best_change;
}

Change ConfigurationPlannerCooldown::plan_fallback(
  const std::vector<TargetSpec> & targets, 
  const ComputationGraph & graph, 
  const FeasibilityMatrix & matrix, 
  const std::vector<std::string> & protections, 
  EpisodeState & state, 
  unsigned int verbosity)
{
  if (!state.degradation_overlay_.empty()) {
    if (verbosity > 0) {
      RCLCPP_WARN(nh_->get_logger(),
                  "[RHO env=%u ep=%d] No quality-feasible alternative found."
                  " Resetting degraded set; using best-effort plan.",
                  state.env_id, state.episode_count);
    }
    state.degradation_overlay_.clear();
  }

  return ConfigurationPlannerBase::optimise(
    targets, graph, matrix, protections, verbosity);
}

bool ConfigurationPlannerCooldown::is_persistently_failing(
  const EpisodeState & state,
  const QualitySpec & spec) const
{
  int checked = 0;
  int failing = 0;
  for (int i = static_cast<int>(state.observation_history.size()) - 1;
    i >= 0 && checked < episode_budget_; --i)
  {
    const auto & obs = state.observation_history[static_cast<std::size_t>(i)];
    if (obs.target_label != spec.target_label) continue; 
    
    const bool lat_ok = obs.measured_latency_ms <= spec.max_latency_ms;
    const bool acc_ok = !obs.has_accuracy() || obs.measured_accuracy >= spec.min_accuracy;
    const bool tput_ok = obs.measured_throughput_hz >= spec.min_throughput_hz;
    
    if (!(lat_ok && acc_ok && tput_ok)) {
      ++failing;
    }

    ++checked;
  }
  return checked >= episode_budget_ && failing == checked;
}

void ConfigurationPlannerCooldown::log_quality_gap(
  unsigned int env_id, const EpisodeState & state,
  const QualitySpec & qs) const
{
  const FilteredQuality * fq = state.get_filtered_estimate(qs.target_label);
  if (!fq) return;

  const double acc_gap = qs.min_accuracy - fq->accuracy_mean;
  const double lat_excess = fq->latency_mean_ms - qs.max_latency_ms;
  const double tput_gap = qs.min_throughput_hz - fq->throughput_mean_hz;

  RCLCPP_WARN(nh_->get_logger(),
              "[Cooldown env=%u] Persistent quality failure on '%s' after %d obs:"
              " acc_gap=%.3f (mean=%.3f need≥%.3f),"
              " lat_excess=%.1fms (mean=%.1fms need≤%.1fms),"
              " tput_gap=%.2fHz (mean=%.2fHz need≥%.2fHz).",
              env_id, qs.target_label.c_str(), episode_budget_, acc_gap, fq->accuracy_mean,
              qs.min_accuracy, lat_excess, fq->latency_mean_ms, qs.max_latency_ms, tput_gap,
              fq->throughput_mean_hz, qs.min_throughput_hz);
}

}  // namespace dyknow
