#include "lacam_pc/Successors.h"

#include "common/Donation.h"
#include "common/RuntimeState.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <utility>

namespace lacam_pc
{
namespace
{

double initial_priority(
    const common::PreprocessResult& preprocess,
    const State& state,
    int agent,
    double scale)
{
    const int target = preprocess.event_graph.target_vertex(agent, state.k[agent]);
    return static_cast<double>(common::distance_to_goal_vertex(preprocess, state.pos[agent], target)) /
        scale;
}

common::RuntimeState runtime_state(const State& state, const common::EventGraph& graph)
{
    common::RuntimeState runtime;
    runtime.pos = state.pos;
    runtime.k = state.k;
    runtime.completion_time.assign(graph.num_events(), -1);
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        for (int goal = 0; goal < state.k[agent]; ++goal)
            runtime.completion_time[graph.event_id(agent, goal)] = 0;
    }
    return runtime;
}

int status_rank(common::AgentStatus status)
{
    switch (status)
    {
    case common::AgentStatus::Ready: return 3;
    case common::AgentStatus::Blocked: return 2;
    case common::AgentStatus::Returning: return 1;
    case common::AgentStatus::Done: return 0;
    }
    return 0;
}

uint64_t next_context(std::mt19937& rng)
{
    const uint64_t high = static_cast<uint64_t>(rng());
    const uint64_t low = static_cast<uint64_t>(rng());
    return (high << 32) | low;
}

} // namespace

std::vector<double> initial_priorities(
    const common::PreprocessResult& preprocess,
    const State& state,
    double scale)
{
    std::vector<double> priorities(state.pos.size());
    for (int agent = 0; agent < static_cast<int>(priorities.size()); ++agent)
        priorities[agent] = initial_priority(preprocess, state, agent, scale);
    return priorities;
}

std::vector<double> update_priorities(
    const common::PreprocessResult& preprocess,
    const State& parent,
    const State& child,
    const std::vector<double>& parent_priorities,
    double scale)
{
    const common::EventGraph& graph = preprocess.event_graph;
    std::vector<double> priorities(child.pos.size());
    for (int agent = 0; agent < static_cast<int>(priorities.size()); ++agent)
    {
        const double priority = parent_priorities[agent];
        if (child.k[agent] > parent.k[agent])
            priorities[agent] = initial_priority(preprocess, child, agent, scale);
        else if (child.pos[agent] != graph.target_vertex(agent, child.k[agent]))
            priorities[agent] = priority + 1.0;
        else
            priorities[agent] = priority - std::floor(priority);
    }
    return priorities;
}

std::vector<int> agent_order(
    const common::PreprocessResult& preprocess,
    const State& state,
    const std::vector<double>& priorities)
{
    const common::EventGraph& graph = preprocess.event_graph;
    const common::RuntimeState runtime = runtime_state(state, graph);
    const std::vector<common::AgentStatus> status = common::compute_agent_statuses(runtime, graph);
    std::vector<double> effective = priorities;
    common::propagate_donations(effective, common::build_donation_edges(runtime, graph, status));

    const auto unfinished = [&](int agent) {
        return status[agent] == common::AgentStatus::Ready ||
            status[agent] == common::AgentStatus::Blocked;
    };
    std::vector<int> order(graph.num_agents());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](int lhs, int rhs) {
        if (unfinished(lhs) != unfinished(rhs))
            return unfinished(lhs);
        if (unfinished(lhs) && effective[lhs] != effective[rhs])
            return effective[lhs] > effective[rhs];
        if (status_rank(status[lhs]) != status_rank(status[rhs]))
            return status_rank(status[lhs]) > status_rank(status[rhs]);
        if (priorities[lhs] != priorities[rhs])
            return priorities[lhs] > priorities[rhs];
        return lhs < rhs;
    });
    return order;
}

void expand_constraint_tree(
    const Instance& instance,
    const State& state,
    const std::vector<int>& order,
    const LowLevelNode& low,
    std::mt19937& rng,
    std::deque<LowLevelNode>& constraint_tree)
{
    if (low.constraints.size() == order.size())
        return;
    const int agent = order[low.constraints.size()];
    std::vector<int> moves = instance.getNeighbors(state.pos[agent]);
    moves.push_back(state.pos[agent]);
    std::sort(moves.begin(), moves.end());
    if (moves.size() > 1)
        std::shuffle(moves.begin(), moves.end(), rng);
    for (int vertex : moves)
    {
        LowLevelNode child = low;
        child.constraints.push_back({agent, vertex});
        constraint_tree.push_back(std::move(child));
    }
}

StepResult generate_successor(
    const Instance& instance,
    const common::PreprocessResult& preprocess,
    const State& state,
    const std::vector<int>& order,
    const LowLevelNode& low,
    uint64_t search_seed,
    bool use_hindrance,
    std::mt19937& rng,
    const std::function<bool()>& time_is_up,
    TransitionResult& successor)
{
    std::vector<int> constrained(state.pos.size(), -1);
    for (const Constraint& constraint : low.constraints)
        constrained[constraint.agent] = constraint.vertex;
    std::vector<int> next = constrained;
    if (low.constraints.size() < order.size())
    {
        const StepResult step = plan_next_positions(instance, preprocess, state, constrained,
            order, search_seed, next_context(rng), use_hindrance, time_is_up, next);
        if (step != StepResult::Planned)
            return step;
    }
    else if (!valid_joint_move(instance, state.pos, next))
    {
        return StepResult::NoValidMove;
    }
    successor = advance_state(state, next, preprocess.event_graph);
    return StepResult::Planned;
}

} // namespace lacam_pc
