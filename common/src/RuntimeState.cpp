#include "common/RuntimeState.h"

#include <cassert>
#include <vector>

namespace common
{
namespace
{

bool predecessors_complete(const EventGraph& graph, const std::vector<int>& completion_time, int event)
{
    for (int predecessor : graph.preds()[event])
    {
        if (completion_time[predecessor] < 0)
            return false;
    }
    return true;
}

} // namespace

RuntimeState make_initial_runtime_state(const Instance& instance, const EventGraph& graph)
{
    RuntimeState state;
    state.pos = instance.getStartLocations();
    state.k.assign(graph.num_agents(), 0);
    state.completion_time.assign(graph.num_events(), -1);
    state.age.assign(graph.num_agents(), 0);
    state.paths.resize(graph.num_agents());
    for (int agent = 0; agent < graph.num_agents(); ++agent)
        state.paths[agent].push_back(state.pos[agent]);
    return state;
}

int next_event_id(const RuntimeState& state, int agent, const EventGraph& graph)
{
    return graph.event_id(agent, state.k[agent]);
}

std::vector<AgentStatus> compute_agent_statuses(const RuntimeState& state, const EventGraph& graph)
{
    std::vector<AgentStatus> status(graph.num_agents(), AgentStatus::Done);
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        const int event = next_event_id(state, agent, graph);
        if (event < 0)
        {
            if (state.pos[agent] != graph.final_goal_vertex(agent))
                status[agent] = AgentStatus::Returning;
            continue;
        }
        status[agent] = predecessors_complete(graph, state.completion_time, event)
            ? AgentStatus::Ready
            : AgentStatus::Blocked;
    }
    return status;
}

std::vector<int> complete_eligible_events(RuntimeState& state, const EventGraph& graph, int time)
{
    // Eligibility reads the state before this step, so a goal completed now unlocks others only next step.
    const std::vector<int> parent_k = state.k;
    const std::vector<int> parent_completion = state.completion_time;
    std::vector<int> completed;
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        const int event = graph.event_id(agent, parent_k[agent]);
        if (event < 0 || state.pos[agent] != graph.goal_vertex(event) ||
            !predecessors_complete(graph, parent_completion, event))
        {
            continue;
        }
        assert(state.completion_time[event] < 0);
        state.completion_time[event] = time;
        state.k[agent] = parent_k[agent] + 1;
        completed.push_back(event);
    }
    return completed;
}

} // namespace common
