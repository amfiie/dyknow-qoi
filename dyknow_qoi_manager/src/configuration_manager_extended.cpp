#include "dyknow_qoi_manager/configuration_manager_extended.hpp"
#include "dyknow_qoi_manager/configuration_planner_cooldown.hpp"

#include <limits>
#include <stdexcept>

namespace dyknow
{

ConfigurationManagerExtended::ConfigurationManagerExtended(std::shared_ptr<dyknow::Node> & nh)
: dyknow::ConfigurationManager(nh)
, startPlanningService(nh->create_service<dyknow_interfaces::srv::Repair>("start_planning", std::bind(&ConfigurationManagerExtended::startPlanningCallback, this, std::placeholders::_1, std::placeholders::_2)))
{
  // Override the base class's add/remove target services with our extended versions
  // that also manage quality specs and qualiy monitoring.
  add_target_extended_service_ = nh->create_service<dyknow_qoi_interfaces::srv::AddQoITarget>(
    "add_qoi_target",
    std::bind(&ConfigurationManagerExtended::addTargetExtendedCallback, this,
              std::placeholders::_1, std::placeholders::_2));

  remove_target_extended_service_ = nh->create_service<dyknow_interfaces::srv::RemoveTarget>(
    "remove_qoi_target",
    std::bind(&ConfigurationManagerExtended::removeTargetExtendedCallback, this,
              std::placeholders::_1, std::placeholders::_2));

  // Create the client to talk to the Monitor Node
  monitor_client_ = nh->rclcpp::Node::create_client<dyknow_qoi_interfaces::srv::ManageMonitor>(
    "/qoi/manage_monitor");

  quality_obs_sub_ = nh->rclcpp::Node::create_subscription<dyknow_qoi_interfaces::msg::Quality>(
      "/quality_observations", 10,
      std::bind(&ConfigurationManagerExtended::on_quality_observation, this,
      std::placeholders::_1));

  episode_meta_pub_ = nh->rclcpp::Node::create_publisher<dyknow_qoi_interfaces::msg::EpisodeMeta>(
    "/episode_meta", 10);

  nh->declare_parameter("horizon", 10);
  const int horizon = nh->get_parameter("horizon").as_int();
  nh->declare_parameter("planner_type", "base");
  const std::string planner_type = nh->get_parameter("planner_type").as_string();
  if (planner_type == "base") {
    quality_planner_ = std::make_unique<ConfigurationPlannerBase>(nh, horizon);
    RCLCPP_INFO(nh->get_logger(), "Using cost-only planner");
  } else if (planner_type == "cooldown") {
    quality_planner_ = std::make_unique<ConfigurationPlannerCooldown>(
      nh,
      horizon,
      /*episode_budget=*/nh->declare_parameter("episode_budget", 3),
      /*cooldown_period=*/nh->declare_parameter("cooldown_period", 5));
    RCLCPP_INFO(nh->get_logger(), "Using cooldown planner");
  } else if (planner_type == "learned") {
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
    stop_timer();
    RCLCPP_INFO(nh->get_logger(), "Repair timer: %.1f s", repair_period);
  }
}

ConfigurationManagerExtended::~ConfigurationManagerExtended()
{
  if (repair_timer_) {
    repair_timer_->cancel();
  }
}

void ConfigurationManagerExtended::addTargetExtendedCallback(
  const std::shared_ptr<dyknow_qoi_interfaces::srv::AddQoITarget::Request> req,
  std::shared_ptr<dyknow_qoi_interfaces::srv::AddQoITarget::Response> res)
{
  auto legacy_req = std::make_shared<dyknow_interfaces::srv::AddTarget::Request>();
  legacy_req->envid = req->envid;

  auto legacy_res = std::make_shared<dyknow_interfaces::srv::AddTarget::Response>();

  for (const auto & qoi_target : req->qoi_targets) {
    QualitySpec spec;
    spec.target_label = qoi_target.target.label;

    spec.min_throughput_hz = qoi_target.min_throughput_hz;
    spec.min_accuracy = qoi_target.min_accuracy;

    // JSON defaults to 0.0!!
    spec.max_latency_ms = qoi_target.max_latency_ms > 0.0 ?
      qoi_target.max_latency_ms : std::numeric_limits<double>::infinity();

    spec.max_accuracy = qoi_target.max_accuracy > 0.0 ?
      qoi_target.max_accuracy : std::numeric_limits<double>::infinity();

    spec.max_cost = qoi_target.max_cost > 0.0 ?
      qoi_target.max_cost : std::numeric_limits<double>::infinity();

    set_quality_spec(req->envid, spec);

    legacy_req->targets.push_back(qoi_target.target);

    auto m_req = std::make_shared<dyknow_qoi_interfaces::srv::ManageMonitor::Request>();
    m_req->action = dyknow_qoi_interfaces::srv::ManageMonitor::Request::START;
    m_req->target_label = qoi_target.target.label;
    m_req->topic = qoi_target.target.topic;
    m_req->extractor_type = qoi_target.extractor_type;

    // We fire the request into the background so we don't deadlock!
    monitor_client_->async_send_request(m_req,
      [this,
      label =
      qoi_target.target.label](rclcpp::Client<dyknow_qoi_interfaces::srv::ManageMonitor>::
      SharedFuture future) {
        auto response = future.get();
        if (response->success) {
          RCLCPP_INFO(this->nh->get_logger(), "Monitor Node successfully attached to: %s",
            label.c_str());
        } else {
          RCLCPP_ERROR(this->nh->get_logger(), "Monitor Node REJECTED target %s: %s",
                       label.c_str(), response->message.c_str());
        }
      }
    );
    RCLCPP_INFO(this->nh->get_logger(), "Requested Monitor Start for: %s",
        qoi_target.target.label.c_str());
  }

  ConfigurationManager::addTargetCallback(legacy_req, legacy_res);

  res->success = legacy_res->success;

  return;
}

void ConfigurationManagerExtended::removeTargetExtendedCallback(
  const std::shared_ptr<dyknow_interfaces::srv::RemoveTarget::Request> req,
  std::shared_ptr<dyknow_interfaces::srv::RemoveTarget::Response> res)
{
  // Let the legacy manager process the removal from the graph
  ConfigurationManager::removeTargetCallback(req, res);

  // Process our QoI cleanup for each target label in the request
  for (const std::string & label : req->targets) {

    // A. Clean up the local Quality Specs
    if (quality_specs_.find(req->envid) != quality_specs_.end()) {
      auto & specs = quality_specs_[req->envid];
      specs.erase(
        std::remove_if(specs.begin(), specs.end(),
        [&label](const QualitySpec & qs) {return qs.target_label == label;}),
        specs.end()
      );
    }

    // Clean up the Fast-Routing Index (target_to_envs_)
    auto & env_list = target_to_envs_[label];
    env_list.erase(
      std::remove(env_list.begin(), env_list.end(), req->envid),
      env_list.end()
    );

    // TELL THE MONITOR NODE TO STOP (Only if the list is now empty)
    if (env_list.empty()) {
      auto m_req = std::make_shared<dyknow_qoi_interfaces::srv::ManageMonitor::Request>();
      m_req->action = dyknow_qoi_interfaces::srv::ManageMonitor::Request::STOP;
      m_req->target_label = label;

      monitor_client_->async_send_request(m_req,
        [this,
        label =
        label](rclcpp::Client<dyknow_qoi_interfaces::srv::ManageMonitor>::SharedFuture future) {
          auto response = future.get();
          if (response->success) {
            RCLCPP_INFO(this->nh->get_logger(), "Monitor Node successfully stopped for: %s",
              label.c_str());
          } else {
            RCLCPP_ERROR(this->nh->get_logger(), "Monitor Node REJECTED stop request for %s: %s",
            label.c_str(), response->message.c_str());
          }
        }
      );
      RCLCPP_INFO(nh->get_logger(), "Requested Monitor Stop for: %s", label.c_str());

      // Clean up the empty vector from the map to save memory
      target_to_envs_.erase(label);
    } else {
      RCLCPP_INFO(nh->get_logger(),
                  "Target %s removed from env %d, but Monitor kept alive for other envs.",
                  label.c_str(), req->envid);
    }
  }

  if (target_to_envs_.empty()) {
    stop_timer();
  }
}

void ConfigurationManagerExtended::set_quality_spec(unsigned int env_id, QualitySpec spec)
{
  auto & env_list = target_to_envs_[spec.target_label];
  // Prevent duplicate env_ids if the same target is added twice to the same env
  if (std::find(env_list.begin(), env_list.end(), env_id) == env_list.end()) {
    env_list.push_back(env_id);
  }

  quality_specs_[env_id].push_back(std::move(spec));
}

// void ConfigurationManagerExtended::clear_quality_specs(unsigned int env_id)
// {
//   if (quality_specs_.find(env_id) != quality_specs_.end()) {
//     for (const auto & spec : quality_specs_[env_id]) {
//       auto & env_list = target_to_envs_[spec.target_label];

//       // Remove this env_id from the routing list
//       env_list.erase(
//         std::remove(env_list.begin(), env_list.end(), env_id),
//         env_list.end()
//       );
//     }
//   }

//   quality_specs_.erase(env_id);
// }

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

    for (const auto & qs : quality_specs_[id]) {
      if (!state.will_satisfy(qs, 1.65)) { // The Kalman Filter explicitly predicts failure!
        if (VERBOSITY > 0) {log_quality_gap(id, state, qs);}
        state.quality_satisfied = false;
        break; // One violation is enough to trigger a teardown
      } else {
        state.quality_satisfied = true;
      }
    }

    // Plan using the quality-aware planner.
    rclcpp::Time planning_start_time = nh->get_clock()->now();
    Change delta = quality_planner_->optimise(&env, qspecs, state, VERBOSITY);
    rclcpp::Duration planning_duration = nh->get_clock()->now() - planning_start_time;

    bool new_topology = delta.hasTopologyChange();
    if (delta.size() > 0) {
      if (new_topology) {
        if (VERBOSITY > 0) {
          RCLCPP_INFO(nh->get_logger(), "Topology changed! Resetting Kalman filters for env %u", state.env_id);
        }
        for (const auto & qs : quality_specs_[id]) {
          state.reset_filter(qs.target_label);
        }
        state.observation_history.clear();
      } else {
        if (VERBOSITY > 0) {
          RCLCPP_INFO(nh->get_logger(),
              "Legacy plan re-affirmed. No structural changes, keeping filters intact.");
        }
      }

      RCLCPP_INFO(nh->get_logger(), "Applied Change: %s", delta.log().c_str());

      state.last_deployed_change = delta;
      state.last_change_episode_count = state.episode_count;

      enqueue(std::pair<int, Change>(static_cast<int>(id), delta));
    }

    publish_metas(id, state, new_topology, planning_duration);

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

  // RCLCPP_INFO(nh->get_logger(), "Updating quality observation for target '%s'", obs.target_label.c_str());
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

/**
 * @brief Central callback for all Quality of Information (QoI) observations.
 * * @details
 * **Architectural Design: Single-Topic Multiplexing**
 * All quality metrics are routed through a single ROS 2 topic (`/quality_observations`)
 * rather than demultiplexing via dedicated topics per target. This design choice:
 * 1. Eliminates severe DDS middleware overhead (discovery, endpoint creation,
 * and memory pool allocation) associated with "topic explosion."
 * 2. Trades expensive network-level middleware routing for lightning-fast CPU routing.
 * 3. Maximizes system observability (a single `ros2 bag record` captures the
 * entire QoI state of the system for post-mission analysis).
 * * **Implementation: O(1) Fast Routing**
 * To prevent CPU bottlenecks at massive scale (e.g., orchestrating hundreds of
 * environments and targets), incoming messages bypass standard nested-loop evaluation.
 * Instead, the `target_label` is queried against an O(1) `std::unordered_map` index
 * (`target_to_envs_`). If no environment is actively tracking the target, the message
 * is instantly dropped before the internal C++ observation struct is even allocated.
 * * @param msg The shared pointer to the incoming Quality message.
 */
void ConfigurationManagerExtended::on_quality_observation(
  const dyknow_qoi_interfaces::msg::Quality::SharedPtr msg)
{
  // RCLCPP_INFO(nh->get_logger(), "Received quality observation for target '%s'", msg->target_label.c_str());
  auto it = target_to_envs_.find(msg->target_label);

  if (it == target_to_envs_.end() || it->second.empty()) {
    RCLCPP_INFO(nh->get_logger(), "Dropping quality observation for target '%s'",
        msg->target_label.c_str());
    return; // Fast-fail: nobody is listening to this target. Drop the message.
  }

  QualityObservation obs;
  obs.target_label = msg->target_label;
  obs.measured_latency_ms = msg->latency_mean_ms;
  obs.latency_stddev_ms = msg->latency_stddev_ms;
  obs.measured_throughput_hz = msg->throughput_mean_hz;
  obs.throughput_stddev_hz = msg->throughput_stddev_hz;
  obs.measured_accuracy = msg->accuracy_mean;
  obs.accuracy_stddev = msg->accuracy_stddev;
  obs.timestamp = rclcpp::Time(msg->stamp);

  for (unsigned int env_id : it->second) {
    update_quality_observation(env_id, obs);
  }
}

void ConfigurationManagerExtended::startPlanningCallback(const std::shared_ptr<dyknow_interfaces::srv::Repair::Request> req, std::shared_ptr<dyknow_interfaces::srv::Repair::Response> res)
{
  RCLCPP_INFO(nh->get_logger(), "Starting Planning ...");
  start_timer();
  res->success = true;
  return;
}

void ConfigurationManagerExtended::publish_metas(unsigned int env_id, const EpisodeState & state, bool new_topology, rclcpp::Duration duration)
{
  dyknow_qoi_interfaces::msg::EpisodeMeta meta_msg;
  meta_msg.env_id = env_id;
  meta_msg.episode_count = state.episode_count;
  meta_msg.quality_satisfied = state.quality_satisfied;
  meta_msg.new_topology = new_topology;
  meta_msg.labour_cost = state.current_pipeline_cost.one_time_labour;
  meta_msg.upkeep_cost = state.current_pipeline_cost.ongoing_upkeep;
  meta_msg.planning_duration_ms = duration.nanoseconds() / 1000000; // Convert nanoseconds to milliseconds
  episode_meta_pub_->publish(meta_msg);
}

void ConfigurationManagerExtended::start_timer()
{
  if (repair_timer_ && repair_timer_->is_canceled()) {
    repair_timer_->reset();
    RCLCPP_INFO(nh->get_logger(), "Active targets detected. Repair timer STARTED.");
  }
}

void ConfigurationManagerExtended::stop_timer()
{
  if (repair_timer_ && !repair_timer_->is_canceled()) {
    repair_timer_->cancel();
    RCLCPP_INFO(nh->get_logger(), "No active targets. Repair timer STOPPED to save CPU.");
  }
}

void ConfigurationManagerExtended::log_quality_gap(
  unsigned int env_id, const EpisodeState & state,
  const QualitySpec & qs) const
{
  const FilteredQuality * fq = state.get_filtered_estimate(qs.target_label);
  if (!fq) {return;}

  RCLCPP_WARN(nh->get_logger(),
              "[Manager | Env:%u | Ep:%d] Persistent failure on '%s'. Accuracy: %.2f (%.2f <= Need <= %.2f). Latency: %.1fms (Need <= %.1fms). Throughput: %.1fHz (Need >= %.1fHz).",
              env_id, state.episode_count, qs.target_label.c_str(),
              fq->accuracy_mean, qs.min_accuracy, qs.max_accuracy,
              fq->latency_mean_ms, qs.max_latency_ms, fq->throughput_mean_hz, qs.min_throughput_hz);
  double acc_upper = fq->accuracy_mean + 2.0 * std::sqrt(fq->accuracy_variance);         
  double acc_lower = fq->accuracy_mean - 2.0 * std::sqrt(fq->accuracy_variance);
  RCLCPP_INFO(nh->get_logger(),
              "[Manager | Env:%u | Ep:%d] Will satidfy bounds: upper accuracy: %.2f, lower accuracy: %.2f",
              env_id, state.episode_count, acc_upper, acc_lower);
}

} // namespace dyknow
