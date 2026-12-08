#pragma once

#include "common/Instance.h"

#include <set>
#include <string>
#include <utility>
#include <vector>

namespace common
{

// One goal of one agent. Completing that goal is the event.
struct Event
{
    int agent = -1;
    int goal_index = -1;
};

// WithinAgent edges order each agent's own goals. External edges are precedence constraints.
enum class EventEdgeKind
{
    WithinAgent,
    External
};

struct EventEdge
{
    int from = -1;
    int to = -1;
    EventEdgeKind kind = EventEdgeKind::External;
};

class EventGraph
{
public:
    bool build(const Instance& instance, std::string& error);

    int num_agents() const { return static_cast<int>(num_goals_.size()); }
    int num_events() const { return static_cast<int>(events_.size()); }
    int num_goals(int agent) const;

    int event_id(int agent, int goal_index) const;
    Event event_from_id(int id) const;
    int owner(int id) const;
    int goal_vertex(int id) const;
    int final_goal_vertex(int agent) const;
    // An agent heads to its next goal, and back to its final goal once all goals are done.
    int target_vertex(int agent, int goals_done) const;
    // Splits one value per event into one list per agent, in goal order.
    std::vector<std::vector<int>> per_agent(const std::vector<int>& event_values) const;

    const std::vector<EventEdge>& edges() const { return edges_; }
    const std::vector<std::vector<int>>& preds() const { return preds_; }
    const std::vector<std::vector<int>>& succs() const { return succs_; }

    bool topological_order(std::vector<int>& order) const;

private:
    bool has_event(int agent, int goal_index) const;
    void add_edge(const Event& from, const Event& to, EventEdgeKind kind);

    std::vector<Event> events_;
    std::vector<int> first_event_id_;
    std::vector<int> num_goals_;
    std::vector<int> goal_vertices_;
    std::vector<std::vector<int>> preds_;
    std::vector<std::vector<int>> succs_;
    std::vector<EventEdge> edges_;
    std::set<std::pair<int, int>> edge_pairs_;
};

} // namespace common
