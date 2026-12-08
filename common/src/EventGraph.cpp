#include "common/EventGraph.h"

#include <algorithm>
#include <string>
#include <vector>

namespace common
{

bool EventGraph::build(const Instance& instance, std::string& error)
{
    *this = EventGraph();
    const auto& goals = instance.getGoalLocations();
    const int agents = static_cast<int>(goals.size());
    num_goals_.assign(agents, 0);
    first_event_id_.assign(agents, 0);
    for (int agent = 0; agent < agents; agent++)
    {
        first_event_id_[agent] = static_cast<int>(events_.size());
        num_goals_[agent] = static_cast<int>(goals[agent].size());
        for (int goal_index = 0; goal_index < num_goals_[agent]; goal_index++)
        {
            events_.push_back({agent, goal_index});
            goal_vertices_.push_back(goals[agent][goal_index]);
        }
    }
    preds_.resize(events_.size());
    succs_.resize(events_.size());

    for (int agent = 0; agent < agents; agent++)
    {
        for (int goal = 1; goal < num_goals_[agent]; goal++)
            add_edge({agent, goal - 1}, {agent, goal}, EventEdgeKind::WithinAgent);
    }

    for (const PrecedenceConstraint& constraint : instance.getPrecedenceConstraints())
    {
        const Event from{constraint.from_agent, constraint.from_goal};
        const Event to{constraint.to_agent, constraint.to_goal};
        if (!has_event(from.agent, from.goal_index) || !has_event(to.agent, to.goal_index))
        {
            error = "precedence constraint (" + std::to_string(from.agent) + "," +
                    std::to_string(from.goal_index) + ") -> (" + std::to_string(to.agent) +
                    "," + std::to_string(to.goal_index) + ") refers to a missing goal";
            return false;
        }
        add_edge(from, to, EventEdgeKind::External);
    }

    std::vector<int> order;
    if (!topological_order(order))
    {
        error = "precedence constraints contain a cycle";
        return false;
    }
    return true;
}

int EventGraph::num_goals(int agent) const
{
    if (agent < 0 || agent >= num_agents())
        return 0;
    return num_goals_[agent];
}

bool EventGraph::has_event(int agent, int goal_index) const
{
    return goal_index >= 0 && goal_index < num_goals(agent);
}

int EventGraph::event_id(int agent, int goal_index) const
{
    if (!has_event(agent, goal_index))
        return -1;
    return first_event_id_[agent] + goal_index;
}

Event EventGraph::event_from_id(int id) const
{
    if (id < 0 || id >= num_events())
        return {-1, -1};
    return events_[id];
}

int EventGraph::owner(int id) const
{
    if (id < 0 || id >= num_events())
        return -1;
    return events_[id].agent;
}

int EventGraph::goal_vertex(int id) const
{
    if (id < 0 || id >= num_events())
        return -1;
    return goal_vertices_[id];
}

int EventGraph::final_goal_vertex(int agent) const
{
    return goal_vertex(event_id(agent, num_goals(agent) - 1));
}

int EventGraph::target_vertex(int agent, int goals_done) const
{
    return goal_vertex(event_id(agent, std::min(goals_done, num_goals(agent) - 1)));
}

std::vector<std::vector<int>> EventGraph::per_agent(const std::vector<int>& event_values) const
{
    std::vector<std::vector<int>> values(num_agents());
    for (int event = 0; event < static_cast<int>(event_values.size()); ++event)
        values[owner(event)].push_back(event_values[event]);
    return values;
}

void EventGraph::add_edge(const Event& from, const Event& to, EventEdgeKind kind)
{
    const int from_id = event_id(from.agent, from.goal_index);
    const int to_id = event_id(to.agent, to.goal_index);
    if (!edge_pairs_.insert({from_id, to_id}).second)
        return;
    edges_.push_back({from_id, to_id, kind});
    succs_[from_id].push_back(to_id);
    preds_[to_id].push_back(from_id);
}

bool EventGraph::topological_order(std::vector<int>& order) const
{
    order.clear();
    std::vector<int> indegree(num_events(), 0);
    for (const auto& edge : edges_)
        indegree[edge.to]++;

    for (int id = 0; id < num_events(); id++)
    {
        if (indegree[id] == 0)
            order.push_back(id);
    }
    for (size_t next = 0; next < order.size(); next++)
    {
        for (int succ : succs_[order[next]])
        {
            if (--indegree[succ] == 0)
                order.push_back(succ);
        }
    }
    return static_cast<int>(order.size()) == num_events();
}

} // namespace common
