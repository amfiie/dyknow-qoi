#include "dyknow_qoi_manager/configuration_manager_extended.hpp"
#include "dyknow_qoi_manager/configuration_planner_cooldown.hpp"

#include <limits>
#include <stdexcept>

namespace dyknow
{

ConfigurationManagerExtended::ConfigurationManagerExtended(std::shared_ptr<dyknow::Node> & nh) 
: dyknow::ConfigurationManager(nh)
{
  quality_obs_sub_ = nh->rclcpp::Node::create_subscription<dyknow_qoi_interfaces::msg::Quality>(
      "/quality_observations", 10,
    [this](const dyknow_qoi_interfaces::msg::Quality::SharedPtr msg)
    {this->on_quality_observation(msg);});

  nh->declare_parameter("horizon", 10);
  const int horizon = nh->get_parameter("horizon").as_int();
  nh->declare_parameter("planner_type", "base");
  const std::string planner_type = nh->get_parameter("planner_type").as_string();
  if (planner_type == "base") {
    quality_planner_ = std::make_unique<ConfigurationPlannerBase>(nh, horizon);
    RCLCPP_INFO(nh->get_logger(), "Using cost-only planner");
  } else if (planner_type == "cooldown") {
    quality_planner_ = std::make_unique<ConfigurationPlannerCooldown>(nh, horizon);
    RCLCPP_INFO(nh->get_logger(), "Using cooldown planner");
  } else if (planner_type == "learned") {
    continue;
    // quality_planner_ = std::make_unique<ConfigurationPlannerLearned>(nh);
    // RCLCPP_INFO(nh->get_logger(), "Using learned planner");
  } else {
    throw std::invalid_argument("Invalid planner_type: " + planner_type);
  }
  RCLCPP_INFO(nh->get_logger(), "Active planner: %s", planner_type.c_str());

  nh->declare_parameter("repair_period_s", 0.0);
  const double repair_period = nh->get_parameter("repair_period_s").as_double();
  if (repair_period > 0.0) {
    repair_timer_ = nh->create_wall_timer(std::chrono::duration<double>(repair_period),
        [this]() {this->trigger_repair_all();});
    RCLCPP_INFO(nh->get_logger(), "Repair timer: %.1f s", repair_period);
  }
}

void ConfigurationManagerExtended::set_quality_spec(unsigned int env_id, QualitySpec spec)
{
  quality_specs_[env_id].push_back(std::move(spec));
}

void ConfigurationManagerExtended::clear_quality_specs(unsigned int env_id)
{
  quality_specs_.erase(env_id);
}

const EpisodeState * ConfigurationManagerExtended::get_episode_state(unsigned int env_id) const
{
  auto it = episode_states_.find(env_id);
  return it != episode_states_.end() ? &it->second : nullptr;
}

void ConfigurationManagerExtended::processRepairs()
{
  for (auto & env : environments) {
    if (!env.repair || !empty()) {
      continue;
    }

    const unsigned int id = env.getId();

    // Lazily create episode state on first encounter.
    // Use operator[] to default-construct in-place; EpisodeState contains
    // unique_ptr so it must not be copy-constructed or copy-assigned.
    if (episode_states_.find(id) == episode_states_.end()) {
      episode_states_[id].env_id = id;
    }

    EpisodeState & state = episode_states_[id];
    state.begin_episode();

    // Retrieve quality specs for this environment (empty = no constraints).
    const auto & qspecs =
      quality_specs_.count(id) ? quality_specs_.at(id) : std::vector<QualitySpec>{};

    // Plan using the quality-aware planner.
    Change delta = quality_planner_->optimise(&env, qspecs, state, VERBOSITY);

    state.last_deployed_change = delta;

    enqueue(std::pair<int, Change>(static_cast<int>(id), delta));
    env.repair = false;
  }
}

void ConfigurationManagerExtended::update_quality_observation(
  unsigned int              env_id,
  const QualityObservation & obs)
{
  if (episode_states_.find(env_id) == episode_states_.end()) {
    return;
  }

  // Find the matching QualitySpec for this observation, if any.
  static const QualitySpec default_spec;
  const QualitySpec *       spec = &default_spec;
  if (quality_specs_.count(env_id)) {
    for (const auto & qs : quality_specs_.at(env_id)) {
      if (qs.target_label == obs.target_label) {
        spec = &qs;
        break;
      }
    }
  }

  episode_states_[env_id].update_observation(obs, *spec);
}

void ConfigurationManagerExtended::trigger_repair_all()
{
  for (auto & env : environments) {
    if (!empty()) {
      return;
    }  // don't stack repairs if queue is busy
    env.repair = true;
  }
}

void ConfigurationManagerExtended::on_quality_observation(
  const dyknow_qoi_interfaces::msg::Quality::SharedPtr & msg)
{
  QualityObservation obs;
  obs.target_label = msg->target_label;
  obs.measured_latency_ms = msg->latency_mean_ms;
  obs.latency_stddev_ms = msg->latency_stddev_ms;
  obs.measured_throughput_hz = msg->throughput_mean_hz;
  obs.throughput_stddev_hz = msg->throughput_stddev_hz;
  obs.measured_accuracy = msg->accuracy_mean;
  obs.accuracy_stddev = msg->accuracy_stddev;
  obs.timestamp = rclcpp::Time(msg->stamp);

  // Route to every environment that has a matching QualitySpec.
  for (auto & [env_id, specs] : quality_specs_) {
    for (const auto & qs : specs) {
      if (qs.target_label == obs.target_label) {
        update_quality_observation(env_id, obs);
        break;
      }
    }
  }
}

} // namespace dyknow
