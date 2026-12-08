#pragma once

#include "common/RuntimeState.h"

#include <utility>
#include <vector>

namespace common
{

std::vector<std::pair<int, int>> build_donation_edges(
    const RuntimeState& state,
    const EventGraph& graph,
    const std::vector<AgentStatus>& status);

// Raise every receiver to the largest value among the agents that donate to it, directly or
// through a chain of donation edges (donor, receiver). The donation graph is acyclic because
// the precedence graph is, so one pass in topological order reaches the fixed point.
template <typename Value>
void propagate_donations(std::vector<Value>& values, const std::vector<std::pair<int, int>>& edges)
{
    const int num_agents = static_cast<int>(values.size());
    std::vector<std::vector<int>> receivers(num_agents);
    std::vector<int> pending_donors(num_agents, 0);
    for (const auto& edge : edges)
    {
        receivers[edge.first].push_back(edge.second);
        ++pending_donors[edge.second];
    }
    std::vector<int> ready;
    for (int agent = 0; agent < num_agents; ++agent)
    {
        if (pending_donors[agent] == 0)
            ready.push_back(agent);
    }
    while (!ready.empty())
    {
        const int donor = ready.back();
        ready.pop_back();
        for (int receiver : receivers[donor])
        {
            if (values[receiver] < values[donor])
                values[receiver] = values[donor];
            if (--pending_donors[receiver] == 0)
                ready.push_back(receiver);
        }
    }
}

} // namespace common
