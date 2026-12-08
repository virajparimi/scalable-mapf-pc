#include "lacam_pc/LossBounds.h"

#include <algorithm>
#include <cstdint>
#include <vector>

namespace lacam_pc
{
namespace
{

int leg_length(const common::PreprocessResult& preprocess, int from_vertex, int goal_vertex)
{
    return std::max(1, common::distance_to_goal_vertex(preprocess, from_vertex, goal_vertex));
}

} // namespace

int64_t transition_loss(
    const common::EventGraph& graph,
    const State& source,
    const State& destination)
{
    int64_t loss = 0;
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        const int final_goal = graph.final_goal_vertex(agent);
        const bool resting = source.k[agent] == graph.num_goals(agent) &&
            source.pos[agent] == final_goal && destination.pos[agent] == final_goal;
        if (!resting)
            ++loss;
    }
    return loss;
}

ChainBound::ChainBound(const common::PreprocessResult& preprocess)
    : preprocess_(preprocess)
{
    const common::EventGraph& graph = preprocess.event_graph;
    remaining_legs_.resize(graph.num_agents());
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        const int goals = graph.num_goals(agent);
        std::vector<int64_t>& remaining = remaining_legs_[agent];
        remaining.assign(goals, 0);
        for (int goal = goals - 2; goal >= 0; --goal)
        {
            remaining[goal] = remaining[goal + 1] + leg_length(preprocess,
                graph.goal_vertex(graph.event_id(agent, goal)),
                graph.goal_vertex(graph.event_id(agent, goal + 1)));
        }
    }
}

int64_t ChainBound::evaluate(const State& state) const
{
    const common::EventGraph& graph = preprocess_.event_graph;
    int64_t total = 0;
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        const int k = state.k[agent];
        if (k == graph.num_goals(agent))
        {
            total += common::distance_to_goal_vertex(
                preprocess_, state.pos[agent], graph.final_goal_vertex(agent));
            continue;
        }
        total += leg_length(preprocess_, state.pos[agent],
                     graph.goal_vertex(graph.event_id(agent, k))) +
            remaining_legs_[agent][k];
    }
    return total;
}

ResidualSTNBound::ResidualSTNBound(const common::PreprocessResult& preprocess)
    : preprocess_(preprocess)
{
    const common::EventGraph& graph = preprocess.event_graph;
    graph.topological_order(topological_order_);
    outgoing_.resize(graph.num_events());
    earliest_.resize(graph.num_events());
    for (const common::EventEdge& edge : graph.edges())
    {
        const int lag = edge.kind == common::EventEdgeKind::WithinAgent
            ? leg_length(preprocess, graph.goal_vertex(edge.from), graph.goal_vertex(edge.to))
            : 1;
        outgoing_[edge.from].push_back({edge.to, lag});
    }
}

int64_t ResidualSTNBound::evaluate(const State& state)
{
    const common::EventGraph& graph = preprocess_.event_graph;
    std::fill(earliest_.begin(), earliest_.end(), 0);
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        if (state.k[agent] == graph.num_goals(agent))
            continue;
        const int active = graph.event_id(agent, state.k[agent]);
        earliest_[active] = leg_length(preprocess_, state.pos[agent], graph.goal_vertex(active));
    }
    for (int event : topological_order_)
    {
        const common::Event from = graph.event_from_id(event);
        if (from.goal_index < state.k[from.agent])
            continue;
        for (const Edge& edge : outgoing_[event])
            earliest_[edge.to] = std::max(earliest_[edge.to], earliest_[event] + edge.lag);
    }

    int64_t total = 0;
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        const int final_event = graph.event_id(agent, graph.num_goals(agent) - 1);
        if (state.k[agent] < graph.num_goals(agent))
            total += earliest_[final_event];
        else
            total += common::distance_to_goal_vertex(
                preprocess_, state.pos[agent], graph.final_goal_vertex(agent));
    }
    return total;
}

} // namespace lacam_pc
