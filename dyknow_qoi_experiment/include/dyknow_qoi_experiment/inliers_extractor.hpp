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
    double inlier_ratio = (double)msg.inlier_count / (double)msg.good_match_count;
    double confidence_score = inlier_ratio * std::min(1.0, (double)msg.inlier_count / 10.0);

    return std::clamp(confidence_score, 0.0, 1.0);
  }

  double accuracy_stddev(const dyknow_qoi_interfaces::msg::TargetDetection & /*msg*/) override
  {
    return 0.05; // 5% uncertainty, or extract from the msg
  }
};
}  // namespace user_experiment
