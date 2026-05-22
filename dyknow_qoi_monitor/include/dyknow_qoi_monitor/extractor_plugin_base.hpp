#pragma once

#include <string>
#include <memory>
#include <pluginlib/class_list_macros.hpp>

#include "dyknow_qoi_monitor/quality_aggregator.hpp"

namespace dyknow
{

// 1. The Base Interface: pluginlib uses this to load the class at runtime
class ExtractorPluginBase
{
public:
  virtual ~ExtractorPluginBase() = default;

  // The bridge will implement this to wire the specific extractor to the aggregator
  virtual void setup_monitor(
    const std::string & topic,
    const std::string & target_label,
    std::shared_ptr<QualityAggregator> aggregator) = 0;
};

// 2. The Templated Bridge: Automatically matches the User's Extractor to their Message Type
template<typename ExtractorT, typename MsgT>
class ExtractorPluginBridge : public ExtractorPluginBase
{
public:
  void setup_monitor(
    const std::string & topic,
    const std::string & target_label,
    std::shared_ptr<QualityAggregator> aggregator) override
  {
    // Instantiates the user's extractor and wires it to the aggregator safely!
    auto ext = std::make_shared<ExtractorT>();
    aggregator->add_monitor<MsgT>(topic, target_label, ext);
  }
};

}  // namespace dyknow

#define DYKNOW_REGISTER_EXTRACTOR(PluginName, ExtractorClass, MsgType) \
  using PluginName = dyknow::ExtractorPluginBridge<ExtractorClass, MsgType>; \
  PLUGINLIB_EXPORT_CLASS(PluginName, dyknow::ExtractorPluginBase)
