#include "dyknow_qoi_monitor/quality_filter.hpp"

#include <cmath>

namespace dyknow
{

// ── KalmanQualityFilter ───────────────────────────────────────────────────────

void KalmanQualityFilter::update(
  double latency_mean_ms,
  double latency_stddev_ms,
  double throughput_mean_hz,
  double throughput_stddev_hz,
  double accuracy_mean,
  double accuracy_stddev)
{
  // Predict step — advance uncertainty before incorporating observation
  kf_lat_.predict();
  kf_tput_.predict();
  if (!std::isnan(accuracy_mean)) {kf_acc_.predict();}

  // Update step — R = stddev²
  kf_lat_.update(latency_mean_ms,
                 latency_stddev_ms * latency_stddev_ms + 1e-9);
  kf_tput_.update(throughput_mean_hz,
                  throughput_stddev_hz * throughput_stddev_hz + 1e-9);
  if (!std::isnan(accuracy_mean)) {
    kf_acc_.update(accuracy_mean,
                   accuracy_stddev * accuracy_stddev + 1e-9);
  }

  estimate_.latency_mean_ms = kf_lat_.mean();
  estimate_.latency_variance = kf_lat_.variance();
  estimate_.throughput_mean_hz = kf_tput_.mean();
  estimate_.throughput_variance = kf_tput_.variance();

  if (kf_acc_.initialised()) {
    estimate_.accuracy_mean = kf_acc_.mean();
    estimate_.accuracy_variance = kf_acc_.variance();
  }

  estimate_.initialised = kf_lat_.initialised() && kf_tput_.initialised();
}

void KalmanQualityFilter::reset()
{
  kf_lat_.reset();
  kf_acc_.reset();
  kf_tput_.reset();
  estimate_ = FilteredQuality{};
}

}  // namespace dyknow
