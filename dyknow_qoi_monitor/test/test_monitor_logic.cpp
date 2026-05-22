#include <gtest/gtest.h>
#include <deque>
#include <cmath>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/header.hpp>
#include "dyknow_qoi_interfaces/msg/stochastic_quality.hpp"

#include "dyknow_qoi_monitor/quality_aggregator.hpp"
#include "dyknow_qoi_monitor/quality_extractor.hpp"
#include "dyknow_qoi_monitor/quality_filter.hpp"

// ── 1. Test the Rolling Window Math ─────────────────────────────────────────
TEST(MonitorLogicTest, RollingWindowStats) {
  std::deque<double> values = {2.0, 4.0, 4.0, 4.5, 5.0, 5.0, 7.0, 9.0};
  auto [mean, stddev] = dyknow::RollingWindow::stats(values);

  EXPECT_NEAR(mean, 5.0625, 0.0001);
  EXPECT_NEAR(stddev, 2.1118, 0.001);
}

// ── 2. Test the Passthrough Extractor ───────────────────────────────────────
TEST(MonitorLogicTest, PassthroughExtractor) {
  dyknow::PassthroughExtractor<std_msgs::msg::Float64> extractor;
  std_msgs::msg::Float64 msg;
  msg.data = 0.85;

  EXPECT_DOUBLE_EQ(extractor.extract_accuracy(msg), 0.85);
  EXPECT_DOUBLE_EQ(extractor.accuracy_stddev(msg), 0.001);
}

TEST(MonitorLogicTest, PassthroughExtractorClamping) {
  dyknow::PassthroughExtractor<std_msgs::msg::Float64> extractor;
  std_msgs::msg::Float64 msg;
  msg.data = 1.5; // Invalid accuracy > 100%

  EXPECT_DOUBLE_EQ(extractor.extract_accuracy(msg), 1.0);
}

// ── 3. Test the Tier 0 Extractor (Latency/Throughput Only) ──────────────────
TEST(MonitorLogicTest, Tier0Extractor) {
  dyknow::Tier0Extractor<std_msgs::msg::Header> extractor;
  std_msgs::msg::Header msg;

  // Accuracy should be NaN so the filter ignores it
  EXPECT_TRUE(std::isnan(extractor.extract_accuracy(msg)));
  EXPECT_DOUBLE_EQ(extractor.accuracy_stddev(msg), 0.001);
}

// ── 4. Test the Tier 1 Extractor (Stochastic Quality) ───────────────────────
TEST(MonitorLogicTest, StochasticExtractor) {
  dyknow::NormalStochasticExtractor<dyknow_qoi_interfaces::msg::StochasticQuality> extractor;
  dyknow_qoi_interfaces::msg::StochasticQuality msg;
  msg.mean = 0.75;
  msg.stddev = 0.05;

  EXPECT_DOUBLE_EQ(extractor.extract_accuracy(msg), 0.75);
  EXPECT_DOUBLE_EQ(extractor.accuracy_stddev(msg), 0.05);
}

// ── 5. Test a Custom User Extractor (Tier 2 Simulation) ─────────────────────
// 5a. A mock message a user might create
struct MockBoundingBox
{
  double confidence;
  int inliers;
};

// 5b. A mock extractor a user might write
class MockBBoxExtractor : public dyknow::QualityExtractor<MockBoundingBox> {
public:
  double extract_accuracy(const MockBoundingBox & msg) override
  {
    // Custom domain math: confidence penalized by lack of inliers
    return std::clamp(msg.confidence * (msg.inliers / 100.0), 0.0, 1.0);
  }
  double accuracy_stddev(const MockBoundingBox & /*msg*/) override
  {
    return 0.15; // Custom static uncertainty
  }
};

// 5c. The actual test
TEST(MonitorLogicTest, CustomExtractor) {
  MockBBoxExtractor extractor;
  MockBoundingBox msg;
  msg.confidence = 0.9;
  msg.inliers = 80;

  // 0.9 * (80 / 100) = 0.72
  EXPECT_DOUBLE_EQ(extractor.extract_accuracy(msg), 0.72);
  EXPECT_DOUBLE_EQ(extractor.accuracy_stddev(msg), 0.15);
}

// ── 6. Test the Kalman Filter Tracking ──────────────────────────────────────
TEST(MonitorLogicTest, KalmanFilterInitialisation) {
  dyknow::KalmanQualityFilter filter;
  EXPECT_FALSE(filter.estimate().initialised);

  // Feed a raw observation from an aggregator/extractor
  // (lat_mean, lat_sd, tput_mean, tput_sd, acc_mean, acc_sd)
  filter.update(12.5, 2.0, 30.0, 1.0, 0.85, 0.1);

  const auto & est = filter.estimate();
  EXPECT_TRUE(est.initialised);

  // On the very first update, the filter should perfectly adopt the observation
  EXPECT_DOUBLE_EQ(est.latency_mean_ms, 12.5);
  EXPECT_DOUBLE_EQ(est.throughput_mean_hz, 30.0);
  EXPECT_DOUBLE_EQ(est.accuracy_mean, 0.85);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
