#include "lacam_pc/LaCAMStarPC.h"

#include "lacam_pc/LossBounds.h"
#include "lacam_pc/Successors.h"
#include "lacam_pc/Transition.h"
#include "common/SolutionChecker.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <queue>
#include <random>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace lacam_pc
{
namespace
{

using Clock = std::chrono::steady_clock;

// Following LaCAM, a rediscovered state occasionally sends the search back to the root.
constexpr double RESTART_PROBABILITY = 0.001;

struct HighLevelNode
{
    State state;
    int parent = -1;
    int64_t g = 0;
    int64_t h = 0;
    bool stn_evaluated = false;
    std::set<int> neighbors;
    std::vector<double> priorities;
    std::vector<int> order;
    std::deque<LowLevelNode> constraint_tree;
};

double seconds_since(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

// Rewiring can change parents, so completion times are replayed along the final parent chain.
void extract_solution(
    const Instance& instance,
    const common::EventGraph& graph,
    const std::deque<HighLevelNode>& nodes,
    int goal_node,
    Result& solution)
{
    std::vector<int> path_ids;
    for (int node_id = goal_node; node_id >= 0; node_id = nodes[node_id].parent)
        path_ids.push_back(node_id);
    std::reverse(path_ids.begin(), path_ids.end());

    solution.paths.assign(graph.num_agents(), {});
    solution.completion_time.assign(graph.num_events(), -1);
    State replay;
    replay.pos = instance.getStartLocations();
    replay.k.assign(graph.num_agents(), 0);
    for (int time = 0; time < static_cast<int>(path_ids.size()); ++time)
    {
        const State& state = nodes[path_ids[time]].state;
        for (int agent = 0; agent < graph.num_agents(); ++agent)
            solution.paths[agent].push_back(state.pos[agent]);
        const TransitionResult transition = advance_state(replay, state.pos, graph);
        for (int event : transition.advanced_events)
            solution.completion_time[event] = time;
        replay = transition.state;
    }
}

} // namespace

StarSolver::StarSolver(const Instance& instance, const StarOptions& options)
    : instance_(instance), options_(options)
{
}

common::PreprocessResult StarSolver::preprocess() const
{
    return common::preprocess_instance(instance_);
}

StarResult StarSolver::solve() const
{
    return solve(preprocess());
}

StarResult StarSolver::solve(const common::PreprocessResult& preprocess) const
{
    const auto start = Clock::now();
    StarResult result;
    if (!preprocess.ok)
    {
        result.solution.failure_kind = FailureKind::PreprocessFailed;
        result.solution.message = preprocess.error;
        return result;
    }

    const common::EventGraph& graph = preprocess.event_graph;
    // As in LaCAM2, an agent's initial priority is its distance to its target / number of agents.
    const double priority_scale = graph.num_agents();
    const bool use_stn = options_.remaining_heuristic == RemainingHeuristic::ResidualSTN;
    const ChainBound chain_bound(preprocess);
    ResidualSTNBound stn_bound(preprocess);
    StarStats& stats = result.stats;

    State initial;
    initial.pos = instance_.getStartLocations();
    initial.k.assign(graph.num_agents(), 0);
    HighLevelNode root;
    root.state = advance_state(initial, initial.pos, graph).state;
    root.h = chain_bound.evaluate(root.state);
    root.priorities = initial_priorities(preprocess, root.state, priority_scale);
    root.order = agent_order(preprocess, root.state, root.priorities);
    root.constraint_tree.emplace_back();

    std::deque<HighLevelNode> nodes(1, std::move(root));
    std::unordered_map<State, int, StateHash> explored;
    explored.emplace(nodes.front().state, 0);
    std::vector<int> open(1, 0);
    std::mt19937 rng(static_cast<uint32_t>(options_.search_seed));
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    int goal_node = -1;
    bool out_of_time = false;

    const auto time_is_up = [&]() {
        return options_.time_limit_seconds >= 0.0 &&
            seconds_since(start) >= options_.time_limit_seconds;
    };
    // Once a solution exists, a node is pruned when g + h cannot beat it. With the residual-STN
    // bound, h is tightened lazily here, so the search before the first solution is unchanged.
    const auto pruned = [&](int node_id) {
        HighLevelNode& node = nodes[node_id];
        if (use_stn && !node.stn_evaluated)
        {
            const auto stn_start = Clock::now();
            node.h = stn_bound.evaluate(node.state);
            stats.stn_total_seconds += seconds_since(stn_start);
            node.stn_evaluated = true;
        }
        return node.g + node.h >= nodes[goal_node].g;
    };
    // LaCAM* rewiring: record the edge and push any cost decrease through the explored graph.
    // Returns false if time runs out midway.
    const auto relax = [&](int source, int target) {
        if (time_is_up())
            return false;
        nodes[source].neighbors.insert(target);
        std::queue<int> queue;
        queue.push(source);
        while (!queue.empty())
        {
            if (time_is_up())
                return false;
            const int from = queue.front();
            queue.pop();
            for (int to : nodes[from].neighbors)
            {
                if (time_is_up())
                    return false;
                const int64_t g = nodes[from].g + transition_loss(graph, nodes[from].state, nodes[to].state);
                if (g >= nodes[to].g)
                    continue;
                nodes[to].g = g;
                nodes[to].parent = from;
                if (to == goal_node)
                    stats.incumbent_history.push_back({seconds_since(start), g});
                queue.push(to);
                if (goal_node >= 0 && !pruned(to))
                    open.push_back(to);
            }
        }
        return true;
    };

    while (!open.empty())
    {
        if (time_is_up())
        {
            out_of_time = true;
            break;
        }
        const int node_id = open.back();
        if (nodes[node_id].constraint_tree.empty())
        {
            open.pop_back();
            continue;
        }
        if (goal_node >= 0 && pruned(node_id))
        {
            open.pop_back();
            continue;
        }
        if (goal_node < 0 && is_goal(nodes[node_id].state, graph))
        {
            goal_node = node_id;
            stats.first_incumbent = nodes[node_id].g;
            stats.time_to_first_incumbent_seconds = seconds_since(start);
            stats.incumbent_history.push_back({stats.time_to_first_incumbent_seconds, stats.first_incumbent});
            continue;
        }

        const LowLevelNode low = std::move(nodes[node_id].constraint_tree.front());
        nodes[node_id].constraint_tree.pop_front();
        ++stats.low_level_nodes_expanded;
        expand_constraint_tree(instance_, nodes[node_id].state, nodes[node_id].order, low, rng,
            nodes[node_id].constraint_tree);
        TransitionResult successor;
        const StepResult step = generate_successor(instance_, preprocess, nodes[node_id].state,
            nodes[node_id].order, low, options_.search_seed, false, rng, time_is_up, successor);
        if (step == StepResult::OutOfTime)
        {
            out_of_time = true;
            break;
        }
        if (step == StepResult::NoValidMove)
            continue;
        ++stats.successors_generated;

        const auto known = explored.find(successor.state);
        if (known != explored.end())
        {
            if (!relax(node_id, known->second))
            {
                out_of_time = true;
                break;
            }
            const int reinsert = unit(rng) >= RESTART_PROBABILITY ? known->second : 0;
            if (goal_node < 0 || !pruned(reinsert))
                open.push_back(reinsert);
            continue;
        }

        HighLevelNode child;
        child.state = successor.state;
        child.parent = node_id;
        child.g = nodes[node_id].g + transition_loss(graph, nodes[node_id].state, child.state);
        child.h = chain_bound.evaluate(child.state);
        child.priorities = update_priorities(preprocess, nodes[node_id].state, child.state,
            nodes[node_id].priorities, priority_scale);
        child.order = agent_order(preprocess, child.state, child.priorities);
        child.constraint_tree.emplace_back();
        const int child_id = static_cast<int>(nodes.size());
        nodes.push_back(std::move(child));
        explored.emplace(nodes.back().state, child_id);
        nodes[node_id].neighbors.insert(child_id);
        if (goal_node < 0 || !pruned(child_id))
            open.push_back(child_id);
    }

    Result& solution = result.solution;
    solution.search_runtime_seconds = seconds_since(start);
    if (goal_node < 0)
    {
        solution.failure_kind = out_of_time ? FailureKind::ResourceLimit : FailureKind::ExhaustedUnsolvable;
        solution.message = out_of_time ? "time limit reached" : "LaCAM*-PC exhausted the state space";
        return result;
    }

    extract_solution(instance_, graph, nodes, goal_node, solution);
    solution.sum_of_loss = common::compute_sum_of_loss(solution.paths, solution.completion_time, graph);
    // A rewiring cut short by the time limit can leave the goal's g above the cost of its path.
    if (solution.sum_of_loss < stats.incumbent_history.back().loss)
        stats.incumbent_history.push_back({solution.search_runtime_seconds, solution.sum_of_loss});
    const common::CheckResult check =
        common::check_solution(instance_, solution.paths, solution.completion_time);
    if (!check.ok)
    {
        solution.failure_kind = FailureKind::CheckerRejectedSolution;
        solution.message = "checker rejected solution: " + check.message;
        return result;
    }
    solution.sum_of_costs = common::compute_sum_of_costs(solution.paths, graph);
    solution.success = true;
    solution.message = "ok";
    result.optimal = !out_of_time;
    return result;
}

} // namespace lacam_pc
