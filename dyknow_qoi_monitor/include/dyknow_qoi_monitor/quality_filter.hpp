#pragma once

#include <cmath>
#include <limits>

#include "dyknow_qoi_monitor/quality_spec.hpp"

namespace dyknow
{

// ── Filtered quality estimate ─────────────────────────────────────────────────
//
// Represents a single quality dimension after filtering.
// mean = current best estimate, variance = uncertainty (P in Kalman notation).

struct FilteredQuality
{
  double latency_mean_ms = 0.0;
  double latency_variance = 1e6;   // uninitialised = high uncertainty

  double accuracy_mean = 0.5;
  double accuracy_variance = 1e6;

  double throughput_mean_hz = 0.0;
  double throughput_variance = 1e6;

  bool initialised = false;

  // Conservative skip-replanning check (de Leng Gaussian constraint).
  // Returns true only if we are confident at `sigma` standard deviations
  // that all quality constraints will be satisfied.
  //
  // sigma=2.0  → 97.7 % one-sided confidence (Ahrendt 2005)
  // sigma=1.65 → 95.0 % one-sided confidence
  bool will_satisfy(const QualitySpec & spec, double sigma = 2.0) const
  {
    if (!initialised) {return false;}

    const double lat_upper = latency_mean_ms + sigma * std::sqrt(latency_variance);
    const double acc_upper = std::clamp(accuracy_mean + sigma * std::sqrt(accuracy_variance), 0.0, 1.0);
    const double acc_lower = std::clamp(accuracy_mean - sigma * std::sqrt(accuracy_variance), 0.0, 1.0);
    const double tput_lower = throughput_mean_hz - sigma * std::sqrt(throughput_variance);

    return lat_upper <= spec.max_latency_ms &&
           acc_upper <= spec.max_accuracy &&
           acc_lower >= spec.min_accuracy &&
           tput_lower >= spec.min_throughput_hz;
  }
};

// ── Abstract filter interface ─────────────────────────────────────────────────

class QualityFilterBase
{
public:
  virtual ~QualityFilterBase() = default;

  // Feed a new raw observation into the filter.
  // NaN accuracy is accepted — only Tier 0 metrics are updated.
  virtual void update(
    double latency_mean_ms,
    double latency_stddev_ms,
    double throughput_mean_hz,
    double throughput_stddev_hz,
    double accuracy_mean,
    double accuracy_stddev) = 0;

  virtual const FilteredQuality & estimate() const = 0;

  // Reset filter state (called when environment restarts or CU changes).
  virtual void reset() = 0;
};

// ── 1-D scalar Kalman filter (reused for each quality dimension) ──────────────
//
// State:     x  — scalar estimate of one quality metric
// Covariance: P — scalar uncertainty
//
// Process model:    x_k = x_{k-1} + w,  w ~ N(0, Q)
// Measurement model: z_k = x_k + v,     v ~ N(0, R)
//
// Q controls how fast we expect the quality to drift (larger = adapts faster).
// R is provided per-observation from the extractor's accuracy_stddev().

class ScalarKalman
{
public:
  explicit ScalarKalman(double process_noise_Q = 1e-3)
  : x_(0.0), P_(1e6), Q_(process_noise_Q), initialised_(false)
  {
  }

  void predict()
  {
    P_ += Q_;  // propagate uncertainty (quality may have drifted)
  }

  // z = measurement mean, r = measurement variance (R = stddev²)
  //
  // On the first call the filter is initialised from the measurement directly
  // (x = z, P = r).  This avoids bias from an arbitrary prior: the filter's
  // initial uncertainty matches the actual sensor noise rather than a fixed guess.
  void update(double z, double r)
  {
    if (!initialised_) {
      x_ = z;
      P_ = r;
      initialised_ = true;
      return;
    }
    const double K = P_ / (P_ + r);  // Kalman gain
    x_ = x_ + K * (z - x_);
    P_ = (1.0 - K) * P_;
  }

  double mean()     const {return x_;}
  double variance() const {return P_;}
  bool initialised() const {return initialised_;}

  void reset(double Q = -1.0)
  {
    x_ = 0.0;
    P_ = 1e6;
    if (Q > 0.0) {Q_ = Q;}
    initialised_ = false;
  }

private:
  double x_;
  double P_;
  double Q_;
  bool   initialised_;
};

// ── Kalman quality filter — one filter per metric ─────────────────────────────
//
// Uses three independent ScalarKalman instances (latency, accuracy, throughput).
// Measurement noise R is provided observation-by-observation from the extractor
// (accuracy_stddev), making the filter self-tuning.
//
// Process noise Q defaults:
//   latency:    1e-3 ms²/step  — latency is usually stable; small Q
//   accuracy:   1e-2 /step     — quality can degrade faster; larger Q
//   throughput: 1e-3 Hz²/step  — throughput is usually stable

struct KalmanQualityFilterParams
{
  double latency_Q = 1e-3;
  double accuracy_Q = 1e-2;
  double throughput_Q = 1e-3;
};

class KalmanQualityFilter : public QualityFilterBase
{
public:
  using Params = KalmanQualityFilterParams;

  explicit KalmanQualityFilter(const Params & p = Params{})
  : kf_lat_(p.latency_Q), kf_acc_(p.accuracy_Q), kf_tput_(p.throughput_Q)
  {
  }

  void update(
    double latency_mean_ms,
    double latency_stddev_ms,
    double throughput_mean_hz,
    double throughput_stddev_hz,
    double accuracy_mean,
    double accuracy_stddev) override;

  const FilteredQuality & estimate() const override {return estimate_;}

  void reset() override;

private:
  ScalarKalman  kf_lat_;
  ScalarKalman  kf_acc_;
  ScalarKalman  kf_tput_;
  FilteredQuality estimate_;
};

}  // namespace dyknow
