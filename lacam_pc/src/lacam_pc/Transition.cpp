#include "lacam_pc/Transition.h"

#include <algorithm>
#include <vector>

namespace lacam_pc
{

// A goal completes when its agent reaches it after all its predecessors completed in an earlier state.
TransitionResult advance_state(
    const State& parent,
    const std::vector<int>& next_pos,
    const common::EventGraph& graph)
{
    TransitionResult result;
    result.state.pos = next_pos;
    result.state.k = parent.k;
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        if (parent.k[agent] == graph.num_goals(agent))
            continue;
        const int event = graph.event_id(agent, parent.k[agent]);
        if (next_pos[agent] != graph.goal_vertex(event))
            continue;
        const std::vector<int>& preds = graph.preds()[event];
        const bool preds_done = std::all_of(preds.begin(), preds.end(), [&](int pred) {
            const common::Event pred_event = graph.event_from_id(pred);
            return parent.k[pred_event.agent] > pred_event.goal_index;
        });
        if (preds_done)
        {
            ++result.state.k[agent];
            result.advanced_events.push_back(event);
        }
    }
    return result;
}

bool is_goal(const State& state, const common::EventGraph& graph)
{
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        if (state.k[agent] != graph.num_goals(agent) ||
            state.pos[agent] != graph.final_goal_vertex(agent))
            return false;
    }
    return true;
}

} // namespace lacam_pc
