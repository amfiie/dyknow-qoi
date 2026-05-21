// Unit tests for the quality-aware RHO planner and EpisodeState Kalman filters.
//
// Organised in two groups:
//   Group A — EpisodeState and Kalman filter behaviour
//   Group B — ConfigurationPlannerRHO: skip-replanning, degraded-type tracking,
//             Strategy A/B, and regression for the filter-reset bug (Phase 0).
//
// Build target: test_quality_planner (ament_add_gtest)
// Compile definition: UNIT_TESTING=1 (exposes get_degraded() accessor)

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "dyknow_qoi_manager/configuration_planner_cooldown.hpp"
#include "dyknow_qoi_manager/episode_state.hpp"
#include "dyknow_manager/environment.hpp"
#include "dyknow_manager/feasibility_matrix.hpp"
#include "dyknow_manager/target_spec.hpp"
#include "dyknow_manager/transformation_spec.hpp"
#include "dyknow_node/node.hpp"

using namespace dyknow;

// ── Test helpers ──────────────────────────────────────────────────────────────

static std::shared_ptr<dyknow::Node> make_node()
{
  static int counter = 0;
  return std::make_shared<dyknow::Node>(
    "test_qoi_planner_" + std::to_string(counter++),
    rclcpp::NodeOptions{});
}

static QualitySpec make_spec(const std::string & target_label, double min_acc = 0.5)
{
  QualitySpec spec;
  spec.target_label = target_label;
  spec.min_accuracy = min_acc;
  return spec;
}

// Inject n observations for a target with the given accuracy/stddev.
// Also fills in latency and throughput with benign defaults.
static void inject_obs(
  EpisodeState & state, const QualitySpec & spec,
  double accuracy, double stddev, int n)
{
  for (int i = 0; i < n; ++i) {
    QualityObservation obs;
    obs.target_label = spec.target_label;
    obs.measured_accuracy = accuracy;
    obs.accuracy_stddev = stddev;
    obs.measured_latency_ms = 10.0;
    obs.latency_stddev_ms = 0.5;
    obs.measured_throughput_hz = 10.0;
    obs.throughput_stddev_hz = 0.2;
    state.update_observation(obs, spec);
  }
}

// ── Graph helpers ─────────────────────────────────────────────────────────────
//
// Full graph (3 transformation specs):
//
//   source    id=0  inPorts=[]     outPorts=["/1"]  tag("/1","raw")                cost=1
//   cheap_proc id=1  inPorts=["_1"] outPorts=["/1"]  tag("_1","raw"),("/1","out")  cost=1
//   exp_proc   id=2  inPorts=["_1"] outPorts=["/1"]  tag("_1","raw"),("/1","out")  cost=2
//
// Currently-deployed ComputationUnits: source + cheap_proc.
// Target: label="output", tag="out".
//
// The legacy planner picks cheapest: source + cheap_proc (total cost=2).
// After marking cheap_proc degraded, Strategy A finds source + exp_proc.

struct TestGraph
{
  ComputationGraph        graph;
  FeasibilityMatrix       matrix;
  std::vector<TargetSpec> targets;
};

// exp_running=false  → source + cheap_proc running  (default, most tests)
// exp_running=true   → source + exp_proc running    (B8: recovery after upgrade)
static TestGraph make_graph(bool exp_running = false)
{
  TransformationSpec source(0, "source", NODE, 1.0);
  source.outPorts = {"/1"};
  source.tags = {{"/1", "raw"}};

  TransformationSpec cheap_proc(1, "cheap_proc", NODE, 1.0);
  cheap_proc.inPorts = {"_1"};
  cheap_proc.outPorts = {"/1"};
  cheap_proc.tags = {{"_1", "raw"}, {"/1", "out"}};
  cheap_proc.upkeep_cost = 0.1;  // spawn=1.0: total = 1.0 + 10×0.1 = 2.0 (B8)

  TransformationSpec exp_proc(2, "exp_proc", NODE, 2.0);
  exp_proc.inPorts = {"_1"};
  exp_proc.outPorts = {"/1"};
  exp_proc.tags = {{"_1", "raw"}, {"/1", "out"}};
  exp_proc.upkeep_cost = 0.5;   // reuse:       total = 10×0.5 = 5.0   (B8)

  std::vector<TransformationSpec> library = {source, cheap_proc, exp_proc};

  ComputationUnit cu_src{"source_1", "source", 1};
  ComputationUnit cu_proc = exp_running ?
    ComputationUnit{"exp_proc_1", "exp_proc", 3} :
  ComputationUnit{"cheap_proc_1", "cheap_proc", 2};

  return {
    ComputationGraph({cu_src, cu_proc}, {}, {}, library),
    FeasibilityMatrix(library),
    {TargetSpec(0, "out", "output")}
  };
}

// Simple graph (2 transformation specs, no exp_proc alternative).
// Used for the Strategy B fallback test (B6): Strategy A finds nothing,
// Strategy B clears the degraded set and uses the best-effort plan.
//
// NOTE: no running ComputationUnits — this is intentional.
// With running CUs present, garbageCollect() would add DestroyCommands for
// each one even when the plan is infeasible, making Change::size() > 0 and
// preventing the Strategy B condition (size() == 0) from firing.
// An empty computationUnits vector ensures Change::size() == 0 when Strategy A
// cannot satisfy the target, correctly triggering Strategy B.
static TestGraph make_graph_simple()
{
  TransformationSpec source(0, "source", NODE, 1.0);
  source.outPorts = {"/1"};
  source.tags = {{"/1", "raw"}};

  TransformationSpec cheap_proc(1, "cheap_proc", NODE, 1.0);
  cheap_proc.inPorts = {"_1"};
  cheap_proc.outPorts = {"/1"};
  cheap_proc.tags = {{"_1", "raw"}, {"/1", "out"}};

  std::vector<TransformationSpec> library = {source, cheap_proc};

  return {
    ComputationGraph({}, {}, {}, library),   // no running CUs — see note above
    FeasibilityMatrix(library),
    {TargetSpec(0, "out", "output")}
  };
}


// ── Group A — EpisodeState and Kalman ─────────────────────────────────────────

// A1: will_satisfy returns false before any observation is received.
TEST(EpisodeStateKalman, A1_NoEstimateBeforeFirstObservation)
{
  EpisodeState state;
  state.env_id = 0;
  QualitySpec spec = make_spec("t1", 0.5);
  EXPECT_FALSE(state.will_satisfy(spec, 2.0));
}

// A2: After 20 observations at accuracy=0.8 the Kalman mean converges to ~0.8.
TEST(EpisodeStateKalman, A2_KalmanConvergesToInjectedMean)
{
  EpisodeState state;
  state.env_id = 0;
  QualitySpec spec = make_spec("t1", 0.5);
  inject_obs(state, spec, 0.8, 0.05, 20);

  const FilteredQuality * fq = state.get_filtered_estimate("t1");
  ASSERT_NE(fq, nullptr);
  EXPECT_NEAR(fq->accuracy_mean, 0.8, 0.05);
}

// A3: will_satisfy returns true once the estimate converges above spec.
TEST(EpisodeStateKalman, A3_WillSatisfyTrueAfterConvergenceAboveSpec)
{
  EpisodeState state;
  state.env_id = 0;
  QualitySpec spec = make_spec("t1", 0.5);
  inject_obs(state, spec, 0.8, 0.05, 20);
  EXPECT_TRUE(state.will_satisfy(spec, 2.0));
}

// A4: will_satisfy returns false once the estimate converges below spec.
TEST(EpisodeStateKalman, A4_WillSatisfyFalseAfterConvergenceBelowSpec)
{
  EpisodeState state;
  state.env_id = 0;
  QualitySpec spec = make_spec("t1", 0.5);
  inject_obs(state, spec, 0.2, 0.05, 20);
  EXPECT_FALSE(state.will_satisfy(spec, 2.0));
}

// A5: 2σ conservatism blocks skip-replanning when uncertainty is high.
//
// After only 1 observation with high stddev (0.5), the 2σ lower bound on
// accuracy dips well below the spec (0.5).  After 15 obs with low stddev
// the filter converges and will_satisfy becomes true.
//
// This verifies the "don't skip until statistically confident" property.
TEST(EpisodeStateKalman, A5_TwoSigmaConservatismBlocksSkipWithHighUncertainty)
{
  EpisodeState state;
  state.env_id = 0;
  QualitySpec spec = make_spec("t1", 0.5);

  // 1 obs, high measurement noise → P still large → 2σ lower bound < spec
  inject_obs(state, spec, 0.8, 0.5, 1);
  EXPECT_FALSE(state.will_satisfy(spec, 2.0));

  // 15 more obs with tight stddev → P converges → confident estimate
  inject_obs(state, spec, 0.8, 0.05, 15);
  EXPECT_TRUE(state.will_satisfy(spec, 2.0));
}

// A6: observation_history is capped at MAX_HISTORY (100).
TEST(EpisodeStateKalman, A6_ObservationHistoryCappedAt100)
{
  EpisodeState state;
  state.env_id = 0;
  QualitySpec spec = make_spec("t1", 0.5);
  inject_obs(state, spec, 0.5, 0.05, 150);
  EXPECT_EQ(state.observation_history.size(), 100u);
}

// A7: begin_episode increments episode_count.
TEST(EpisodeStateKalman, A7_BeginEpisodeIncrementsEpisodeCount)
{
  EpisodeState state;
  EXPECT_EQ(state.episode_count, 0);
  state.begin_episode();
  EXPECT_EQ(state.episode_count, 1);
}


// ── Group B — ConfigurationPlannerRHO ─────────────────────────────────────────

// B1: First episode (episode_count=0) always runs the planner — no skip check.
TEST(ConfigurationPlannerCooldown, B1_FirstEpisodeAlwaysRunsPlanner)
{
  auto nh = make_node();
  ConfigurationPlannerCooldown planner(nh);

  auto tg = make_graph();
  EpisodeState state;
  state.env_id = 0;
  // episode_count == 0 → skip guard does not fire

  QualitySpec spec = make_spec("output", 0.5);
  Change c = planner.optimise(tg.targets, {spec}, tg.graph, tg.matrix, {}, state, 1);
  EXPECT_GT(c.size(), 0);   // legacy planner found a plan
}

// B2: Skip-replanning fires after quality converges well above spec.
TEST(ConfigurationPlannerCooldown, B2_SkipReplanningAfterGoodQualityConverges)
{
  auto nh = make_node();
  ConfigurationPlannerCooldown planner(nh);

  auto tg = make_graph();
  EpisodeState state;
  state.env_id = 0;
  state.episode_count = 1;   // past first episode so skip guard can fire

  QualitySpec spec = make_spec("output", 0.5);
  inject_obs(state, spec, 0.9, 0.05, 8);   // well above spec, tight uncertainty

  Change c = planner.optimise(tg.targets, {spec}, tg.graph, tg.matrix, {}, state, 1);
  EXPECT_EQ(c.size(), 0);   // skip fired → empty Change
}

// B3: No skip when quality is persistently bad.
TEST(ConfigurationPlannerCooldown, B3_NoSkipWhenQualityIsBad)
{
  auto nh = make_node();
  ConfigurationPlannerCooldown planner(nh);

  auto tg = make_graph();
  EpisodeState state;
  state.env_id = 0;
  state.episode_count = 1;

  QualitySpec spec = make_spec("output", 0.5);
  inject_obs(state, spec, 0.2, 0.05, 8);   // well below spec

  Change c = planner.optimise(tg.targets, {spec}, tg.graph, tg.matrix, {}, state, 1);
  EXPECT_GT(c.size(), 0);   // no skip → planner ran
}

// B4: Source CU (no inPorts) is NOT added to the degraded set after persistent
//     failure — this validates the Bug 2 fix (source CU guard).
TEST(ConfigurationPlannerCooldown, B4_SourceCUNotInDegradedAfterPersistentFailure)
{
  auto nh = make_node();
  ConfigurationPlannerCooldown planner(nh);

  auto tg = make_graph();
  EpisodeState state;
  state.env_id = 0;
  state.episode_count = 1;

  QualitySpec spec = make_spec("output", 0.5);
  // Inject exactly episode_budget (default=3) bad observations
  inject_obs(state, spec, 0.2, 0.05, 3);

  planner.optimise(tg.targets, {spec}, tg.graph, tg.matrix, {}, state, 1);

  const auto & degraded = state.degradation_overlay_.get_records();
  EXPECT_EQ(degraded.count("source"), 0u);   // source must NOT be degraded
}

// B5: After persistent failure, Strategy A excludes cheap_proc and selects
//     exp_proc (the only remaining alternative).
TEST(ConfigurationPlannerCooldown, B5_StrategyAExcludesCheapAndSelectsExp)
{
  auto nh = make_node();
  ConfigurationPlannerCooldown planner(nh);

  auto tg = make_graph();
  EpisodeState state;
  state.env_id = 0;
  state.episode_count = 1;

  QualitySpec spec = make_spec("output", 0.5);
  inject_obs(state, spec, 0.2, 0.05, 3);

  Change c = planner.optimise(tg.targets, {spec}, tg.graph, tg.matrix, {}, state, 1);

  const auto & degraded = state.degradation_overlay_.get_records();
  EXPECT_GT(degraded.count("cheap_proc"), 0u);  // cheap_proc was running → degraded
  EXPECT_EQ(degraded.count("source"), 0u);      // source (no inputs) is exempt
  EXPECT_GT(c.size(), 0);                        // exp_proc alternative was found
}

// B6: Strategy B returns a best-effort plan when no degraded-type pre-filtering
//     is possible (no currently-running CUs to mark degraded).
//
// Setup: simple graph with source + cheap_proc in the library but NO running
// ComputationUnits.  With an empty computationUnits vector, Step 2b finds
// nothing to mark degraded, so best_change starts as empty.  Strategy B then
// fires (best_change.size()==0) and executes the full legacy plan, which
// finds source + cheap_proc from the unfiltered library.
//
// This verifies that the planner never returns an empty Change when a valid
// library plan exists, regardless of whether any CUs are currently running.
TEST(ConfigurationPlannerCooldown, B6_StrategyBClearsDegradedAndReturnsBestEffort)
{
  auto nh = make_node();
  ConfigurationPlannerCooldown planner(nh);

  auto tg = make_graph_simple();
  EpisodeState state;
  state.env_id = 0;
  state.episode_count = 1;

  QualitySpec spec = make_spec("output", 0.5);
  inject_obs(state, spec, 0.2, 0.05, 3);

  Change c = planner.optimise(tg.targets, {spec}, tg.graph, tg.matrix, {}, state, 1);

  // No stale degraded state (nothing was running to mark degraded)
  EXPECT_TRUE(state.degradation_overlay_.empty());
  // Best-effort plan was returned (source + cheap_proc from library)
  EXPECT_GT(c.size(), 0);
}

// B7: Kalman state accumulates across episodes (regression for filter-reset bug).
//
// Without the Phase 0 fix, each replan call reset the Kalman filter to
// P=1e6.  This test verifies the three-episode accumulation path:
//   Episode 1 (count=0): 1 bad obs → always plans (no skip guard at count=0)
//   Episode 2 (count=1): 1 bad obs → skip guard fires, will_satisfy=false → plans
//   Episode 3 (count=2): 3 obs accumulated → is_persistently_failing=true
//                        → degraded set non-empty, source NOT in degraded
TEST(ConfigurationPlannerCooldown, B7_KalmanAccumulatesAcrossEpisodes)
{
  auto nh = make_node();
  ConfigurationPlannerCooldown planner(nh);

  auto tg = make_graph();
  QualitySpec spec = make_spec("output", 0.5);

  EpisodeState state;
  state.env_id = 0;

  // Episode 1: episode_count=0, skip guard inactive
  inject_obs(state, spec, 0.2, 0.05, 1);
  Change c1 = planner.optimise(tg.targets, {spec}, tg.graph, tg.matrix, {}, state, 1);
  EXPECT_GT(c1.size(), 0);
  state.episode_count = 1;

  // Episode 2: episode_count=1, skip guard fires but will_satisfy=false
  inject_obs(state, spec, 0.2, 0.05, 1);
  Change c2 = planner.optimise(tg.targets, {spec}, tg.graph, tg.matrix, {}, state, 1);
  EXPECT_GT(c2.size(), 0);
  state.episode_count = 2;

  // Episode 3: 3 observations accumulated → is_persistently_failing=true
  inject_obs(state, spec, 0.2, 0.05, 1);
  planner.optimise(tg.targets, {spec}, tg.graph, tg.matrix, {}, state, 1);

  const auto & degraded = state.degradation_overlay_.get_records();
  EXPECT_FALSE(degraded.empty());                 // persistent failure detected
  EXPECT_EQ(degraded.count("source"), 0u);        // source CU guard still valid
}


// B8: Cost-optimal recovery after quality-driven upgrade.
//
// After persistent failure installs exp_proc (upkeep cost=2 via reuseCost()),
// quality recovers → was_degraded=true → RHO falls through to the inherited
// cost-optimal search.  The upkeep model charges exp_proc (running, cost=2)
// vs cheap_proc (idle, spawn cost=1) → planner selects cheap_proc → Change > 0.
//
// Regression: without the reuseCost() hook, exp_proc (reuse=0) beats
// cheap_proc (spawn=1) → system stays locked on the expensive CU forever.
TEST(ConfigurationPlannerCooldown, B8_CostOptimalRecoveryAfterQualityDrivenUpgrade)
{
  auto nh = make_node();
  ConfigurationPlannerCooldown planner(nh);

  QualitySpec spec = make_spec("output", 0.5);
  EpisodeState state;
  state.env_id = 0;

  // Episode 1: cheap_proc running, 3 bad obs → persistent failure
  {
    auto tg = make_graph();
    state.episode_count = 1;
    inject_obs(state, spec, 0.2, 0.05, 3);
    planner.optimise(tg.targets, {spec}, tg.graph, tg.matrix, {}, state, 1);
    EXPECT_FALSE(state.degradation_overlay_.empty());  // cheap_proc degraded
  }

  // Episode 2: system has switched to exp_proc, 8 good obs → quality recovered
  {
    auto tg = make_graph(/*exp_running=*/true);
    state.episode_count = 2;
    inject_obs(state, spec, 0.9, 0.05, 8);

    Change c = planner.optimise(tg.targets, {spec}, tg.graph, tg.matrix, {}, state, 1);

    // was_degraded=true → fell through → upkeep model picks cheap_proc over exp_proc
    EXPECT_GT(c.size(), 0);                         // switch-back change issued
    EXPECT_TRUE(state.degradation_overlay_.empty());   // degraded cleared on recovery
  }
}


// ── main ──────────────────────────────────────────────────────────────────────

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
