#include "dyknow_qoi_manager/bfs_search.hpp"

#include <algorithm>
#include <map>
#include <memory>
#include <queue>
#include <string>
#include <unordered_set>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "dyknow_manager/change.hpp"

namespace dyknow
{
namespace
{

// ── PlanNode ──────────────────────────────────────────────────────────────────
//
// RAII tree node for the BFS planning tree.
//
// Ownership: each PlanNode owns its children via option_map (unique_ptr).
//            best_map holds raw non-owning pointers into option_map.
//            Future/dedup nodes created during deduplicate_subtrees are owned
//            by the `future_nodes` vector in find().
struct PlanNode
{
  PlanNode * parent;      // raw, non-owning
  TransformationSpec type;
  int arg;                // input port index in parent
  int out_port;           // output port of this transformation
  bool future;            // deduplication placeholder

  double type_cost;       // own cost (spawn or reuse); used by propagate_cost
  double fwd_cost;        // accumulated cost root→this node (BFS pruning)
  double cost;            // total cost including best subtrees

  // option_map[port] owns the candidate children for that port.
  std::map<int, std::vector<std::unique_ptr<PlanNode>>> option_map;
  // best_map[port] is a raw ptr into option_map (cheapest known option per port).
  std::map<int, PlanNode *> best_map;

  static constexpr double MAX_COST = 100000.0;

  /// Root / default constructor.
  PlanNode()
  : parent(nullptr), arg(-1), out_port(0), future(false),
    type_cost(0.0), fwd_cost(0.0), cost(MAX_COST + 1) {}

  /// Child constructor.
  PlanNode(
    PlanNode * p, const TransformationSpec & t, int a, int op, double tc,
    bool fut = false)
  : parent(p), type(t), arg(a), out_port(op), future(fut),
    type_cost(tc), fwd_cost(p ? p->fwd_cost + tc : tc),
    cost(MAX_COST + 1) {}

  bool has_best(int port) const
  {
    auto it = best_map.find(port);
    return it != best_map.end() && it->second->cost <= MAX_COST;
  }
  bool has_options(int port) const {return option_map.count(port) > 0;}
  bool is_root() const {return parent == nullptr;}
  bool is_future() const {return future;}

  /// Returns the minimum cost in the ancestor chain (root → this), for pruning.
  double get_best_cost_chain() const
  {
    if (!parent) {return cost;}
    double up = parent->get_best_cost_chain();
    return up < cost ? up : cost;
  }

  /// Transfers ownership of child into option_map; returns raw ptr for queue/best_map.
  PlanNode * add_child(std::unique_ptr<PlanNode> child, int port)
  {
    PlanNode * raw = child.get();
    option_map[port].push_back(std::move(child));
    return raw;
  }
};

// ── propagate_cost ────────────────────────────────────────────────────────────
//
// Called after a leaf cost becomes known.
// Updates best_map for each port, computes cost = type_cost + sum(best children),
// then recurses to the parent.  Stops at root (parent == nullptr) or if not all
// ports have a valid best yet.
void propagate_cost(PlanNode * node)
{
  if (!node) {return;}

  const int arity = static_cast<int>(node->type.inPorts.size());

  // Update best_map: prefer lower cost options.
  for (int i = 0; i < arity; i++) {
    if (!node->has_options(i)) {continue;}
    for (const auto & opt : node->option_map[i]) {
      const double new_cost = opt->cost;
      const double prev_best =
        node->has_best(i) ? node->best_map[i]->cost : PlanNode::MAX_COST + 1;
      if (new_cost < prev_best) {
        node->best_map[i] = opt.get();
      }
    }
  }

  // Compute total cost only when every port has a valid best.
  bool complete = true;
  double total = node->type_cost;
  for (int i = 0; i < arity; i++) {
    if (!node->has_best(i)) {
      complete = false;
      break;
    }
    total += node->best_map[i]->cost;
  }

  if (complete) {
    node->cost = total;
    propagate_cost(node->parent);
  }
}

// ── get_ancestors ─────────────────────────────────────────────────────────────
//
// Returns the TransformationSpecs on the path from node to root.
// Used as a cycle guard: a transformation may not appear twice on the same path.
std::vector<TransformationSpec> get_ancestors(const PlanNode * node)
{
  std::vector<TransformationSpec> result;
  while (node && node->parent) {
    if (!node->type.canRecurse && node->type.type == NODE) {
      result.push_back(node->type);
    }
    node = node->parent;
  }
  return result;
}

// ── expand_reuse_candidates ───────────────────────────────────────────────────
//
// For each candidate Port, checks running ComputationUnits for a matching type.
// Matching CUs are added as COMPUNIT children with reuse cost (H × upkeep).
//
// Leaf (arity=0): cost set directly to costs.reuse(spec).
// Non-leaf (arity>0): type_cost = costs.reuse(spec); pushed to queue for further expansion.
void expand_reuse_candidates(
  PlanNode * node, int port_idx,
  const std::vector<Port> & candidates,
  FeasibilityMatrix & matrix,
  const ComputationGraph & graph,
  const std::vector<TransformationSpec> & ancestors,
  const CostModel & costs,
  std::queue<PlanNode *> & queue,
  bool & updated)
{
  const double best_cost =
    node->has_best(port_idx) ? node->best_map[port_idx]->cost : PlanNode::MAX_COST + 1;

  for (const auto & candidate : candidates) {
    TransformationSpec candidate_spec = matrix.decode(candidate);
    if (candidate_spec.id < 0) {continue;}

    for (const auto & cu : graph.computationUnits) {
      if (candidate_spec.label != cu.type) {continue;}

      // Cycle guard: do not reuse a transformation already on this path.
      if (std::any_of(ancestors.begin(), ancestors.end(),
        [&](const TransformationSpec & a){return a.id == candidate_spec.id;}))
      {
        continue;
      }

      // Build the COMPUNIT spec (represents "reuse this running CU").
      TransformationSpec spec;
      spec.label = cu.name;
      spec.type = COMPUNIT;
      spec.source_package = candidate_spec.label;
      spec.inPorts = candidate_spec.inPorts;
      spec.tags = candidate_spec.tags;
      spec.cost = candidate_spec.cost;
      spec.upkeep_cost = candidate_spec.upkeep_cost;
      spec.id = candidate_spec.id;
      spec.outPorts = candidate_spec.outPorts;

      const double reuse_c = costs.reuse(candidate_spec);
      const int arity = static_cast<int>(spec.inPorts.size());

      // Pruning: only expand if this option could improve on the best known solution.
      if (best_cost > PlanNode::MAX_COST ||
        reuse_c + node->fwd_cost < node->get_best_cost_chain())
      {
        auto child = std::make_unique<PlanNode>(node, spec, port_idx, candidate.second, reuse_c);
        PlanNode * raw = node->add_child(std::move(child), port_idx);
        if (arity > 0) {
          queue.push(raw);
        } else {
          // Arity-0 COMPUNIT leaf: total cost = reuse cost.
          raw->cost = reuse_c;
          updated = true;
        }
      }
    }
  }
}

// ── expand_spawn_candidates ───────────────────────────────────────────────────
//
// For each candidate Port, creates new transformation instances (NODE children).
// Spawn cost = labour + H × upkeep.
//
// Leaf (arity=0): cost set directly to costs.spawn(spec).
// Non-leaf (arity>0): type_cost = costs.spawn(spec); pushed to queue.
void expand_spawn_candidates(
  PlanNode * node, int port_idx,
  const std::vector<Port> & candidates,
  FeasibilityMatrix & matrix,
  const std::vector<TransformationSpec> & ancestors,
  const CostModel & costs,
  std::queue<PlanNode *> & queue,
  bool & updated)
{
  const double best_cost =
    node->has_best(port_idx) ? node->best_map[port_idx]->cost : PlanNode::MAX_COST + 1;

  for (const auto & candidate : candidates) {
    TransformationSpec candidate_spec = matrix.decode(candidate);
    if (candidate_spec.id < 0) {continue;}

    // Cycle guard.
    if (std::any_of(ancestors.begin(), ancestors.end(),
      [&](const TransformationSpec & a){return a.id == candidate_spec.id;}))
    {
      continue;
    }

    const double spawn_c = costs.spawn(candidate_spec);
    const int arity = static_cast<int>(candidate_spec.inPorts.size());

    if (best_cost > PlanNode::MAX_COST || spawn_c + node->fwd_cost < node->get_best_cost_chain()) {
      auto child =
        std::make_unique<PlanNode>(node, candidate_spec, port_idx, candidate.second, spawn_c);
      PlanNode * raw = node->add_child(std::move(child), port_idx);
      if (arity > 0) {
        queue.push(raw);
      } else {
        // Arity-0 NODE leaf: total cost = spawn cost.
        raw->cost = spawn_c;
        updated = true;
      }
    }
  }
}

// ── deduplicate_subtrees ──────────────────────────────────────────────────────
//
// Replaces duplicate subtrees with future references to avoid redundant spawning.
// When the same output port (label/port) is needed by multiple targets, the second
// occurrence becomes a COMPUNIT "FUTURE" placeholder pointing to the first.
// New future nodes are owned by the caller-supplied future_nodes vector.
void deduplicate_subtrees(
  PlanNode * node,
  std::map<std::string, PlanNode *> & port_index,
  std::vector<std::unique_ptr<PlanNode>> & future_nodes,
  std::shared_ptr<dyknow::Node> nh,
  unsigned int verbosity)
{
  for (auto & [port, best] : node->best_map) {
    if (node->is_root() && best->cost > PlanNode::MAX_COST) {
      RCLCPP_WARN(nh->get_logger(),
                  "No solution for target %s at root port %i; skipping",
                  best->type.label.c_str(), port);
      continue;
    }

    const int out_port = best->out_port;
    const std::string port_label = best->type.label + "/" + std::to_string(out_port + 1);

    if (port_index.count(port_label) == 0) {
      port_index[port_label] = best;
      deduplicate_subtrees(best, port_index, future_nodes, nh, verbosity);
    } else {
      // Duplicate: replace with a lightweight future reference.
      if (verbosity >= 3) {
        RCLCPP_INFO(nh->get_logger(),
                    "Swapping duplicate tree with root %s for future",
                    port_label.c_str());
      }
      TransformationSpec spec = best->type;
      spec.type = COMPUNIT;
      if (best->type.type == NODE) {
        spec.source_package = best->type.label;
        spec.label = "FUTURE";
      }
      auto future = std::make_unique<PlanNode>(node, spec, port, out_port, 0.0, true);
      node->best_map[port] = future.get();
      future_nodes.push_back(std::move(future));
    }
  }
}

// ── prune_redundant_targets ───────────────────────────────────────────────────
//
// Greedy set-cover: keeps only the cheapest transformation per target tag.
// Removes entries from root->best_map and option_map for pruned targets.
void prune_redundant_targets(PlanNode * root, const std::vector<TargetSpec> & targets)
{
  // Build a map: tag → cheapest node covering that tag.
  std::map<std::string, PlanNode *> chosen;
  for (const auto & target : targets) {
    chosen[target.tag] = nullptr;
  }
  for (auto & [port, node] : root->best_map) {
    if (!node) {continue;}
    const auto out_tags = node->type.getOutportTags();
    for (int i = 0; i < static_cast<int>(out_tags.size()); i++) {
      auto it = chosen.find(out_tags[i]);
      if (it == chosen.end()) {continue;}
      if ((it->second == nullptr || it->second->cost > node->cost) && node->out_port == i) {
        it->second = node;
      }
    }
  }

  std::unordered_set<PlanNode *> chosen_set;
  for (const auto & [tag, n] : chosen) {
    chosen_set.insert(n);
  }

  // Collect keys to prune.
  std::vector<int> to_remove;
  for (const auto & [port, node] : root->best_map) {
    if (chosen_set.find(node) == chosen_set.end()) {
      to_remove.push_back(port);
    }
  }
  for (int key : to_remove) {
    root->best_map.erase(key);
    root->option_map.erase(key);
  }
}

// ── generate_change ───────────────────────────────────────────────────────────
//
// Recursively converts the optimal plan tree into Change commands (Spawn/Configure).
// Mirrors legacy ConfigurationPlanner::generateChange.
void generate_change(
  Change & change,
  PlanNode * node,
  const std::string & out_stream,
  const ComputationGraph & graph,
  std::map<std::string, std::string> & future_publisher_map,
  std::map<std::string, std::string> & future_node_map,
  std::map<std::string, unsigned int> & unique_name_map,
  std::vector<std::string> & active_protections,
  std::shared_ptr<dyknow::Node> nh,
  unsigned int verbosity)
{
  if (node->is_future()) {
    if (verbosity >= 9) {
      RCLCPP_INFO(nh->get_logger(), "Skipping future %s", node->type.source_package.c_str());
    }
    return;
  }

  // Helper: create a unique name from a base string.
  auto create_name = [&](const std::string & base) -> std::string {
      const std::string safe = base.empty() ? "reserved" : base;
      return "dyknow_" + safe + "_" + std::to_string(unique_name_map[safe]++);
    };

  std::string name = node->type.label;
  bool future_node = false;

  if (node->type.type == NODE) {
    if (future_node_map.count(node->type.label) > 0) {
      RCLCPP_INFO(nh->get_logger(),
                  "FOUND DUPLICATE CONFIG NODE %s port: %i",
                  node->type.label.c_str(), node->out_port);
      name = future_node_map[node->type.label];
      future_node = true;
    } else {
      name = create_name(node->type.label);
      change.add(new SpawnCommand(name, node->type.label, false));
      future_node_map[node->type.label] = name;
    }
  }

  // Set outgoing stream.
  std::map<std::string, std::string> out;
  const std::string out_port_str = "/" + std::to_string(node->out_port + 1);

  if (node->type.type == NODE &&
    future_publisher_map.count(node->type.label + out_port_str) > 0)
  {
    out[out_port_str] = future_publisher_map[node->type.label + out_port_str];
  } else if (node->type.type == COMPUNIT &&
    future_publisher_map.count(node->type.source_package + out_port_str) > 0)
  {
    out[out_port_str] = future_publisher_map[node->type.source_package + out_port_str];
  } else {
    const std::string key =
      (node->type.type == NODE) ? node->type.label : node->type.source_package;
    future_publisher_map[key + out_port_str] = out_stream;
    if (verbosity >= 9) {
      RCLCPP_INFO(nh->get_logger(),
                  "Setting future: %s => %s",
        (key + out_port_str).c_str(), out_stream.c_str());
    }
    out[out_port_str] = out_stream;
  }

  // Set incoming streams and recurse into best children.
  std::map<std::string, std::string> in;
  if (!future_node) {
    for (auto & [bp, best] : node->best_map) {
      const std::string in_port_str = "_" + std::to_string(bp + 1);
      const std::string cu_out_port_str = "/" + std::to_string(best->out_port + 1);

      if (best->type.type == NODE) {
        const std::string key = best->type.label + cu_out_port_str;
        in[in_port_str] = future_publisher_map.count(key) > 0 ?
          future_publisher_map[key] : create_name("stream");
      } else if (best->type.type == COMPUNIT) {
        std::string stream_name = create_name("stream");
        if (best->is_future()) {
          stream_name = future_publisher_map[best->type.source_package + cu_out_port_str];
          if (verbosity >= 3) {
            RCLCPP_INFO(nh->get_logger(),
                        "Using future stream %s for port %s of CU %s",
                        stream_name.c_str(), in_port_str.c_str(), name.c_str());
          }
        } else {
          // Acquire the existing stream name from the computation graph.
          const auto gen_it = graph.generatorMap.find(best->type.label);
          if (gen_it != graph.generatorMap.end()) {
            for (const auto & [port_k, stream_v] : gen_it->second) {
              if (port_k == cu_out_port_str) {
                stream_name = stream_v;
                break;
              }
            }
          }
        }
        in[in_port_str] = stream_name;
      }

      // Recurse into best child.
      generate_change(change, best, in[in_port_str], graph,
                      future_publisher_map, future_node_map, unique_name_map,
                      active_protections, nh, verbosity);
    }
  }

  change.add(new ConfigureCommand(name, in, out));

  if (verbosity >= 3) {
    for (const auto & [k, v] : in) {
      RCLCPP_INFO(nh->get_logger(), "Setting %s incoming:\t%s (%s)", name.c_str(), v.c_str(),
            k.c_str());
    }
    for (const auto & [k, v] : out) {
      RCLCPP_INFO(nh->get_logger(), "Setting %s outgoing:\t%s (%s)", name.c_str(), v.c_str(),
            k.c_str());
    }
  }

  if (node->type.type == COMPUNIT) {
    if (verbosity >= 3) {
      RCLCPP_INFO(nh->get_logger(), "Protecting CU %s", name.c_str());
    }
    active_protections.push_back(name);
  }
}

// ── log_plan_tree ─────────────────────────────────────────────────────────────
//
// Recursively prints the selected plan subtree for a node at `depth` indentation.
// Shows each CU with SPAWN or REUSE, its individual cost, and its label.
// Called after prune_redundant_targets so only the final selection is printed.
void log_plan_tree(
  const PlanNode * node,
  int depth,
  std::shared_ptr<dyknow::Node> nh)
{
  if (!node) {return;}

  const std::string indent(static_cast<std::size_t>(depth) * 2, ' ');
  const std::string kind = (node->type.type == COMPUNIT) ? "REUSE" : "SPAWN";

  RCLCPP_INFO(nh->get_logger(), "%s%s  [%s  cost=%.1f  total=%.1f]",
              indent.c_str(), node->type.label.c_str(),
              kind.c_str(), node->type_cost, node->cost);

  // Recurse into best children (sorted by port index for deterministic output).
  for (const auto & [port, child] : node->best_map) {
    log_plan_tree(child, depth + 1, nh);
  }
}

// ── garbage_collect ───────────────────────────────────────────────────────────
//
// Adds DestroyCommands for CUs in the graph that are not in the selected plan.
void garbage_collect(
  Change & change,
  const ComputationGraph & graph,
  const std::vector<std::string> & active_protections)
{
  for (const auto & cu : graph.computationUnits) {
    if (std::find(active_protections.begin(), active_protections.end(), cu.name) ==
      active_protections.end())
    {
      change.add(new DestroyCommand(cu.name));
    }
  }
}

}  // namespace (anonymous)

// ── BFSSearch::find ───────────────────────────────────────────────────────────

Change BFSSearch::find(
  const std::vector<TargetSpec> & targets,
  const ComputationGraph & graph,
  FeasibilityMatrix & matrix,
  const std::vector<std::string> & protections,
  const CostModel & costs,
  std::shared_ptr<dyknow::Node> nh,
  unsigned int verbosity)
{
  // ── Local state (all state is local to this call) ──────────────────────────
  int expansion_count = 0;
  std::queue<PlanNode *> bfs_queue;
  std::map<std::string, std::string> future_publisher_map;
  std::map<std::string, std::string> future_node_map;
  std::map<std::string, unsigned int> unique_name_map;
  std::map<std::string, PlanNode *> port_index;
  std::vector<std::string> active_protections = protections;
  // Owns future/dedup placeholder nodes created by deduplicate_subtrees.
  std::vector<std::unique_ptr<PlanNode>> future_nodes;

  auto create_unique_name = [&](const std::string & base) -> std::string {
      const std::string safe = base.empty() ? "reserved" : base;
      return "dyknow_" + safe + "_" + std::to_string(unique_name_map[safe]++);
    };

  const rclcpp::Time start_time = nh->now();

  // ── Root node ──────────────────────────────────────────────────────────────
  auto root_owned = std::make_unique<PlanNode>();
  PlanNode * root = root_owned.get();
  root->type.label = "root";
  root->cost = targets.empty() ? 0.0 : PlanNode::MAX_COST + 1;
  expansion_count++;

  // ── Map targets to transformation specs / output ports ─────────────────────
  // For each target, find the transformation that produces the required tag
  // and record which output port carries it.
  std::vector<TransformationSpec> target_transforms;
  std::vector<int> target_ports;

  for (const auto & target : targets) {
    for (auto & spec : const_cast<ComputationGraph &>(graph).transformations) {
      const auto out_tags = spec.getOutportTags();
      const auto it = std::find(out_tags.begin(), out_tags.end(), target.tag);
      if (it != out_tags.end()) {
        target_transforms.push_back(spec);
        const int port_idx = static_cast<int>(std::distance(out_tags.begin(), it));
        target_ports.push_back(port_idx);
        future_publisher_map[spec.label + "/" + std::to_string(port_idx + 1)] = target.topic;
        RCLCPP_INFO(nh->get_logger(), "Setting target: %s",
          (spec.label + "/" + std::to_string(port_idx + 1)).c_str());
      }
    }
  }

  // ── Initial expansion: one inPort on root per target ──────────────────────
  for (int i = 0; i < static_cast<int>(target_transforms.size()); i++) {
    root->type.inPorts.push_back("_" + std::to_string(i));

    // For the root, candidates are the single specific (transform_id, port) pair.
    const std::vector<Port> target_candidates =
    {Port(target_transforms[i].id, target_ports[i])};

    bool updated = false;
    expand_reuse_candidates(root, i, target_candidates, matrix, graph, {}, costs,
                            bfs_queue, updated);
    expand_spawn_candidates(root, i, target_candidates, matrix, {}, costs,
                            bfs_queue, updated);

    if (verbosity >= 9) {
      RCLCPP_INFO(nh->get_logger(), "Added target %s/%i (arity: %zu)",
                  target_transforms[i].label.c_str(), target_ports[i] + 1,
                  target_transforms[i].inPorts.size());
    }
    if (verbosity >= 3) {
      RCLCPP_INFO(nh->get_logger(), "queue size %zu", bfs_queue.size());
    }
    if (updated) {propagate_cost(root);}
  }

  // ── BFS main loop ──────────────────────────────────────────────────────────
  while (expansion_count < MAX_EXPANSIONS &&
    (nh->now() - start_time).seconds() < MAX_TIME_SEC &&
    !bfs_queue.empty())
  {
    PlanNode * current = bfs_queue.front();
    bfs_queue.pop();
    expansion_count++;

    auto ancestors = get_ancestors(current);
    bool updated = false;

    for (int i = 0; i < static_cast<int>(current->type.inPorts.size()); i++) {
      const auto candidates = matrix.getValid(Port(current->type.id, i));
      expand_reuse_candidates(current, i, candidates, matrix, graph, ancestors, costs,
                              bfs_queue, updated);
      expand_spawn_candidates(current, i, candidates, matrix, ancestors, costs,
                              bfs_queue, updated);
    }

    if (updated) {propagate_cost(current);}
  }

  if (verbosity >= 2) {
    if (root->cost <= PlanNode::MAX_COST) {
      RCLCPP_INFO(nh->get_logger(), "Found total solution: %f", root->cost);
    } else {
      RCLCPP_INFO(nh->get_logger(), "No total solution found");
    }
    RCLCPP_INFO(nh->get_logger(), "Done (%i expansions at %f sec)",
                expansion_count, (nh->now() - start_time).seconds());
  }

  // ── Post-processing ────────────────────────────────────────────────────────
  deduplicate_subtrees(root, port_index, future_nodes, nh, verbosity);
  prune_redundant_targets(root, targets);

  // ── Plan tree summary (verbosity >= 1) ────────────────────────────────────
  if (verbosity >= 1 && !root->best_map.empty()) {
    RCLCPP_INFO(nh->get_logger(), "Selected plan (total cost %.1f):", root->cost);
    for (const auto & [port, best] : root->best_map) {
      log_plan_tree(best, 1, nh);
    }
  }

  // ── Generate Change ────────────────────────────────────────────────────────
  Change delta;
  for (auto & [port, best] : root->best_map) {
    generate_change(delta, best, create_unique_name("stream"), graph,
                    future_publisher_map, future_node_map, unique_name_map,
                    active_protections, nh, verbosity);
  }

  garbage_collect(delta, graph, active_protections);

  if (verbosity >= 2) {
    RCLCPP_INFO(nh->get_logger(), "Constructed delta of size %i", delta.size());
  }

  return delta;
}

}  // namespace dyknow
