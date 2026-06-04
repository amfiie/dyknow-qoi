#pragma once

#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>
#include <algorithm>

#include "dyknow_manager/change.hpp"
#include "dyknow_qoi_manager/plan_search.hpp"
#include "dyknow_qoi_monitor/quality_filter.hpp"
#include "dyknow_qoi_monitor/quality_spec.hpp"

namespace dyknow
{

using TFId = int;

struct DegradationRecord
{
  int episode_degraded;
};

class DegradationOverlay
{
public:
  void degrade(const std::string & label, int current_episode)
  {
    degraded_labels_[label] = {current_episode};
  }

  void restore(const std::string & label)
  {
    degraded_labels_.erase(label);
  }

  void clear()
  {
    degraded_labels_.clear();
  }

  bool is_degraded(const std::string & label) const
  {
    return degraded_labels_.find(label) != degraded_labels_.end();
  }

  bool empty() const
  {
    return degraded_labels_.empty();
  }

  std::size_t size() const
  {
    return degraded_labels_.size();
  }

  const std::unordered_map<std::string, DegradationRecord> & get_records() const
  {
    return degraded_labels_;
  }

private:
  std::unordered_map<std::string, DegradationRecord> degraded_labels_;
};

struct EpisodeState
{
  // ── Episode bookkeeping ────────────────────────────────────────────────────
  unsigned int env_id = 0;
  int          episode_count = -1;  // total episodes run for this environment
  int          horizon = 10;        // rolling horizon length (timesteps)

  // ── Last episode result ────────────────────────────────────────────────────
  Change last_deployed_change;
  bool quality_satisfied = false;
  PipelineCost current_pipeline_cost;
  int last_change_episode_count = -1;
  double cumulative_reward = 0.0;
  bool last_episode_satisfied = true; // Legacy fallback flag

  // ── Observation history ────────────────────────────────────────────────────
  static constexpr std::size_t   MAX_HISTORY = 100;
  std::deque<QualityObservation> observation_history;

  // ── Kalman filters ─────────────────────────────────────────────────────────
  std::map<std::string, std::unique_ptr<KalmanQualityFilter>> filters;

  // ── Timing ─────────────────────────────────────────────────────────────────
  std::chrono::steady_clock::time_point last_episode_time;

  // ── Update from raw observation ───────────────────────────────────────────
  void update_observation(const QualityObservation & obs, const QualitySpec & spec)
  {
    observation_history.push_back(obs);
    if (observation_history.size() > MAX_HISTORY) {observation_history.pop_front();}

    auto [it, inserted] = filters.emplace(obs.target_label, nullptr);
    if (inserted) {
      it->second = std::make_unique<KalmanQualityFilter>(/* kalman_params */); // Assume params exist
    }

    it->second->update(
      obs.measured_latency_ms, obs.latency_stddev_ms,
      obs.measured_throughput_hz, obs.throughput_stddev_hz,
      obs.measured_accuracy, obs.accuracy_stddev);

    last_episode_satisfied = it->second->estimate().will_satisfy(spec);
    cumulative_reward += last_episode_satisfied ? 1.0 : -1.0;
  }

  // ── Filtered estimate access ───────────────────────────────────────────────
  const FilteredQuality * get_filtered_estimate(const std::string & target_label) const
  {
    auto it = filters.find(target_label);
    if (it == filters.end()) {return nullptr;}
    return &it->second->estimate();
  }

  bool will_satisfy(const QualitySpec & spec, double sigma = 2.0) const
  {
    const FilteredQuality * fq = get_filtered_estimate(spec.target_label);
    if (!fq) {return false;}
    return fq->will_satisfy(spec, sigma);
  }

  void reset_filter(const std::string & target_label)
  {
    auto it = filters.find(target_label);
    if (it != filters.end()) {it->second->reset();}
  }

  void begin_episode()
  {
    ++episode_count;
    last_episode_time = std::chrono::steady_clock::now();
  }

  // ── Degradation Memory ─────────────────────────────────────────────────────
  DegradationOverlay degradation_overlay_;

  ComputationGraph filter_graph(const ComputationGraph & graph) const
  {
    ComputationGraph filtered = graph;

    filtered.transformations.erase(
      std::remove_if(filtered.transformations.begin(), filtered.transformations.end(),
      [&](const TransformationSpec & tf) {
        return degradation_overlay_.is_degraded(tf.label);
      }),
      filtered.transformations.end()
    );

    return filtered;
  }
};

} // namespace dyknow
