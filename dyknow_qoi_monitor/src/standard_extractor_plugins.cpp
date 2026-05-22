#include "dyknow_qoi_monitor/quality_extractor.hpp"
#include "dyknow_qoi_monitor/extractor_plugin_base.hpp"

#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/header.hpp>
#include "dyknow_qoi_interfaces/msg/stochastic_quality.hpp"

using PassthroughFloat64 = dyknow::PassthroughExtractor<std_msgs::msg::Float64>;
using PassthroughHeader = dyknow::Tier0Extractor<std_msgs::msg::Header>;
using StochasticProxy = dyknow::NormalStochasticExtractor<dyknow_qoi_interfaces::msg::StochasticQuality>;

DYKNOW_REGISTER_EXTRACTOR(PassthroughFloat64Bridge, PassthroughFloat64, std_msgs::msg::Float64)
DYKNOW_REGISTER_EXTRACTOR(PassthroughHeaderBridge, PassthroughHeader, std_msgs::msg::Header)
DYKNOW_REGISTER_EXTRACTOR(StochasticProxyBridge, StochasticProxy,
  dyknow_qoi_interfaces::msg::StochasticQuality)
