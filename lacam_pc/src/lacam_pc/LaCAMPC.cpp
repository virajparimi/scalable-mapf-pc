#include "lacam_pc/LaCAMPC.h"

#include "lacam_pc/Successors.h"
#include "lacam_pc/Transition.h"
#include "common/SolutionChecker.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <random>
#include <unordered_map>
#include <vector>

namespace lacam_pc
{
namespace
{

using Clock = std::chrono::steady_clock;

// Following LaCAM, a rediscovered state occasionally sends the search back to the root.
constexpr double RESTART_PROBABILITY = 0.001;

// As in LaCAM0, an agent's initial priority is its distance to its target / 10000.
constexpr double PRIORITY_SCALE = 10000.0;

struct HighLevelNode
{
    State state;
    int parent = -1;
    std::vector<double> priorities;
    std::vector<int> order;
    std::vector<int> completed_events;
    std::deque<LowLevelNode> constraint_tree;
};

double seconds_since(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

} // namespace

const char* to_string(FailureKind kind)
{
    switch (kind)
    {
    case FailureKind::None: return "None";
    case FailureKind::PreprocessFailed: return "PreprocessFailed";
    case FailureKind::ResourceLimit: return "ResourceLimit";
    case FailureKind::ExhaustedUnsolvable: return "ExhaustedUnsolvable";
    case FailureKind::CheckerRejectedSolution: return "CheckerRejectedSolution";
    }
    return "Unknown";
}

Solver::Solver(const Instance& instance, const Options& options)
    : instance_(instance), options_(options)
{
}

common::PreprocessResult Solver::preprocess() const
{
    return common::preprocess_instance(instance_);
}

Result Solver::solve() const
{
    return solve(preprocess());
}

Result Solver::solve(const common::PreprocessResult& preprocess) const
{
    const auto start = Clock::now();
    Result result;
    if (!preprocess.ok)
    {
        result.failure_kind = FailureKind::PreprocessFailed;
        result.message = preprocess.error;
        return result;
    }
    const auto time_is_up = [&]() {
        return options_.time_limit_seconds >= 0.0 &&
            seconds_since(start) >= options_.time_limit_seconds;
    };
    const auto fail = [&](FailureKind kind, const std::string& message) {
        result.failure_kind = kind;
        result.message = message;
        result.search_runtime_seconds = seconds_since(start);
        return result;
    };

    const common::EventGraph& graph = preprocess.event_graph;
    State initial;
    initial.pos = instance_.getStartLocations();
    initial.k.assign(graph.num_agents(), 0);
    const TransitionResult root_transition = advance_state(initial, initial.pos, graph);

    HighLevelNode root;
    root.state = root_transition.state;
    root.priorities = initial_priorities(preprocess, root.state, PRIORITY_SCALE);
    root.order = agent_order(preprocess, root.state, root.priorities);
    root.completed_events = root_transition.advanced_events;
    root.constraint_tree.emplace_back();

    std::vector<HighLevelNode> nodes(1, root);
    std::unordered_map<State, int, StateHash> explored;
    explored.emplace(root.state, 0);
    std::deque<int> open(1, 0);
    std::mt19937 search_rng(static_cast<uint32_t>(options_.search_seed));
    std::mt19937 pibt_rng(static_cast<uint32_t>(options_.search_seed));
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    while (!open.empty())
    {
        if (time_is_up())
            return fail(FailureKind::ResourceLimit, "time limit reached");
        const int node_id = open.front();
        if (is_goal(nodes[node_id].state, graph))
            break;
        if (nodes[node_id].constraint_tree.empty())
        {
            open.pop_front();
            continue;
        }

        const LowLevelNode low = std::move(nodes[node_id].constraint_tree.front());
        nodes[node_id].constraint_tree.pop_front();
        expand_constraint_tree(instance_, nodes[node_id].state, nodes[node_id].order, low,
            search_rng, nodes[node_id].constraint_tree);
        TransitionResult successor;
        const StepResult step = generate_successor(instance_, preprocess, nodes[node_id].state,
            nodes[node_id].order, low, options_.search_seed, true, pibt_rng, time_is_up, successor);
        if (step == StepResult::OutOfTime)
            return fail(FailureKind::ResourceLimit, "time limit reached");
        if (step == StepResult::NoValidMove)
            continue;
        const auto known = explored.find(successor.state);
        if (known != explored.end())
        {
            open.push_front(unit(search_rng) >= RESTART_PROBABILITY ? known->second : 0);
            continue;
        }

        HighLevelNode child;
        child.state = successor.state;
        child.parent = node_id;
        child.priorities = update_priorities(preprocess, nodes[node_id].state, child.state,
            nodes[node_id].priorities, PRIORITY_SCALE);
        child.order = agent_order(preprocess, child.state, child.priorities);
        child.completed_events = successor.advanced_events;
        child.constraint_tree.emplace_back();
        const int child_id = static_cast<int>(nodes.size());
        explored.emplace(child.state, child_id);
        nodes.push_back(std::move(child));
        open.push_front(child_id);
    }
    if (open.empty())
        return fail(FailureKind::ExhaustedUnsolvable, "LaCAM-PC exhausted the state space");
    result.search_runtime_seconds = seconds_since(start);

    std::vector<int> path_ids;
    for (int node_id = open.front(); node_id >= 0; node_id = nodes[node_id].parent)
        path_ids.push_back(node_id);
    std::reverse(path_ids.begin(), path_ids.end());
    result.paths.resize(graph.num_agents());
    result.completion_time.assign(graph.num_events(), -1);
    for (int time = 0; time < static_cast<int>(path_ids.size()); ++time)
    {
        const HighLevelNode& node = nodes[path_ids[time]];
        for (int agent = 0; agent < graph.num_agents(); ++agent)
            result.paths[agent].push_back(node.state.pos[agent]);
        for (int event : node.completed_events)
            result.completion_time[event] = time;
    }

    const common::CheckResult check =
        common::check_solution(instance_, result.paths, result.completion_time);
    if (!check.ok)
    {
        result.failure_kind = FailureKind::CheckerRejectedSolution;
        result.message = "checker rejected solution: " + check.message;
        return result;
    }
    result.sum_of_costs = common::compute_sum_of_costs(result.paths, graph);
    result.sum_of_loss = common::compute_sum_of_loss(result.paths, result.completion_time, graph);
    result.success = true;
    result.message = "ok";
    return result;
}

} // namespace lacam_pc
