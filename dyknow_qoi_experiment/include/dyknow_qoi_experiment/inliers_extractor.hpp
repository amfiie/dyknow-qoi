#pragma once

#include "dyknow_qoi_monitor/quality_extractor.hpp"
#include "dyknow_qoi_interfaces/msg/target_detection.hpp" 

namespace dyknow_qoi_experiment
{
class InliersExtractor : public dyknow::QualityExtractor<dyknow_qoi_interfaces::msg::TargetDetection>
{
public:
  double extract_accuracy(const dyknow_qoi_interfaces::msg::TargetDetection & msg) override
  {
    if (msg.good_match_count == 0 || msg.inlier_count < 10) {
      return 0.0; // Not enough data to be confident
    }

    double inlier_ratio = (double)msg.inlier_count / (double)msg.good_match_count;
    double confidence_score = inlier_ratio * std::min(1.0, (double)msg.inlier_count / 10.0);

    return std::clamp(confidence_score, 0.0, 1.0);
  }

  double accuracy_stddev(const dyknow_qoi_interfaces::msg::TargetDetection & msg) override
  {
    if (msg.good_match_count == 0 || msg.inlier_count < 10) {
      return 0.5; // Maximum uncertainty (50%)
    }

    double p = (double)msg.inlier_count / (double)msg.good_match_count;
    p = std::clamp(p, 0.01, 0.99);

    double dynamic_stddev = std::sqrt((p * (1.0 - p)) / (double) msg.good_match_count);

    return std::max(dynamic_stddev, 0.02);
  }
};
}  // namespace user_experiment
