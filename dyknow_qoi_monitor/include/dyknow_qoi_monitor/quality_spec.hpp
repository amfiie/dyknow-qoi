#pragma once

#include <cmath>
#include <limits>
#include <string>

#include <rclcpp/rclcpp.hpp>

namespace dyknow
{

// ── What quality we demand from a target ──────────────────────────────────────
struct QualitySpec
{
  std::string target_label;

  double max_latency_ms = std::numeric_limits<double>::infinity();
  double min_accuracy = 0.0;
  double max_accuracy = 1.0;
  double min_throughput_hz = 0.0;  
  double max_cost = std::numeric_limits<double>::infinity();
};

// ── What quality we actually observed (The Single Source of Truth) ────────────
// All fields are Gaussian distributions: (mean, stddev).
// Stddev fields directly feed the Kalman R (measurement noise) matrix.
struct QualityObservation
{
  std::string target_label;

  // Tier 0 — auto-computed by aggregator
  double measured_latency_ms = 0.0;
  double latency_stddev_ms = 0.0;     

  double measured_throughput_hz = 0.0;
  double throughput_stddev_hz = 0.0;

  // Tier 1 / 2 — filled by QualityExtractor
  double measured_accuracy = std::numeric_limits<double>::quiet_NaN();
  double accuracy_stddev = 0.1;    

  rclcpp::Time timestamp;

  bool has_accuracy() const { return !std::isnan(measured_accuracy); }
};

}  // namespace dyknow
