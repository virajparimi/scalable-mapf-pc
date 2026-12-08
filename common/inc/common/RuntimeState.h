#pragma once

#include "common/Preprocess.h"

#include <vector>

namespace common
{

// Positions and task progress of all agents. k[agent] counts the goals the agent has completed.
struct RuntimeState
{
    std::vector<int> pos;
    std::vector<int> k;
    std::vector<int> completion_time;
    std::vector<int> age;
    std::vector<std::vector<int>> paths;
};

// Ready: the next goal's predecessors are complete. Blocked: it still waits on one.
// Returning: all goals are complete but the agent is away from its final goal.
enum class AgentStatus
{
    Done,
    Returning,
    Ready,
    Blocked
};

RuntimeState make_initial_runtime_state(const Instance& instance, const EventGraph& graph);
int next_event_id(const RuntimeState& state, int agent, const EventGraph& graph);
std::vector<AgentStatus> compute_agent_statuses(const RuntimeState& state, const EventGraph& graph);
std::vector<int> complete_eligible_events(RuntimeState& state, const EventGraph& graph, int time);

} // namespace common
