#include "dyknow_qoi_experiment/inliers_extractor.hpp"
#include "dyknow_qoi_monitor/extractor_plugin_base.hpp"
#include "dyknow_qoi_interfaces/msg/target_detection.hpp"


DYKNOW_REGISTER_EXTRACTOR(
  InliersExtractorBridge, 
  dyknow_qoi_experiment::InliersExtractor, 
  dyknow_qoi_interfaces::msg::TargetDetection
)
