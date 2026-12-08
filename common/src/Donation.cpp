#include "common/Donation.h"

#include <algorithm>
#include <utility>
#include <vector>

namespace common
{

// Each blocked agent points to the owners of the unfinished predecessors of its next goal.
std::vector<std::pair<int, int>> build_donation_edges(
    const RuntimeState& state,
    const EventGraph& graph,
    const std::vector<AgentStatus>& status)
{
    std::vector<std::pair<int, int>> edges;
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        if (status[agent] != AgentStatus::Blocked)
            continue;
        for (int predecessor : graph.preds()[next_event_id(state, agent, graph)])
        {
            if (state.completion_time[predecessor] < 0)
                edges.push_back({agent, graph.owner(predecessor)});
        }
    }
    std::sort(edges.begin(), edges.end());
    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
    return edges;
}

} // namespace common
