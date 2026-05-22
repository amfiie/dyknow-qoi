#include <gtest/gtest.h>
#include <deque>
#include <std_msgs/msg/float64.hpp>

#include "dyknow_qoi_monitor/quality_aggregator.hpp"
#include "dyknow_qoi_monitor/quality_extractor.hpp"

// ── 1. Test the Rolling Window Math ─────────────────────────────────────────
TEST(MonitorLogicTest, RollingWindowStats) {
  // A known dataset
  std::deque<double> values = {2.0, 4.0, 4.0, 4.5, 5.0, 5.0, 7.0, 9.0};

  auto [mean, stddev] = dyknow::RollingWindow::stats(values);

  // Mean of dataset is 5.0625
  EXPECT_NEAR(mean, 5.0625, 0.0001);
  // Population standard deviation is ~2.1118
  EXPECT_NEAR(stddev, 2.1118, 0.001);
}

// ── 2. Test the Passthrough Extractor ───────────────────────────────────────
TEST(MonitorLogicTest, PassthroughExtractor) {
  dyknow::PassthroughExtractor<std_msgs::msg::Float64> extractor;

  std_msgs::msg::Float64 msg;
  msg.data = 0.85; // 85% accuracy

  EXPECT_DOUBLE_EQ(extractor.extract_accuracy(msg), 0.85);

  // Passthrough should default to a tiny non-zero stddev to prevent divide-by-zero
  EXPECT_DOUBLE_EQ(extractor.accuracy_stddev(msg), 0.001);
}

// ── 3. Test Clamp Logic (If user sends > 1.0 accuracy) ──────────────────────
TEST(MonitorLogicTest, PassthroughExtractorClamping) {
  dyknow::PassthroughExtractor<std_msgs::msg::Float64> extractor;

  std_msgs::msg::Float64 msg;
  msg.data = 1.5; // Invalid accuracy > 100%

  // Assuming your extractor clamps between 0.0 and 1.0
  EXPECT_DOUBLE_EQ(extractor.extract_accuracy(msg), 1.0);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
