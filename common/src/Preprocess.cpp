#include "common/Preprocess.h"

#include <algorithm>
#include <string>
#include <vector>

namespace common
{
namespace
{

bool validate_vertices(const Instance& instance, std::string& error)
{
    const auto& starts = instance.getStartLocations();
    const auto& goals = instance.getGoalLocations();
    for (int agent = 0; agent < instance.getNumAgents(); ++agent)
    {
        if (instance.isObstacle(starts[agent]))
        {
            error = "agent " + std::to_string(agent) + " starts on an obstacle or outside the map";
            return false;
        }
        for (int goal = 0; goal < static_cast<int>(goals[agent].size()); ++goal)
        {
            if (instance.isObstacle(goals[agent][goal]))
            {
                error = "agent " + std::to_string(agent) + " goal " + std::to_string(goal) +
                        " is on an obstacle or outside the map";
                return false;
            }
        }
    }
    return true;
}

bool validate_unique_starts(const Instance& instance, std::string& error)
{
    std::vector<int> owner(instance.map_size, -1);
    const auto& starts = instance.getStartLocations();
    for (int agent = 0; agent < static_cast<int>(starts.size()); ++agent)
    {
        if (owner[starts[agent]] >= 0)
        {
            error = "agents " + std::to_string(owner[starts[agent]]) + " and " +
                    std::to_string(agent) + " start at the same vertex";
            return false;
        }
        owner[starts[agent]] = agent;
    }
    return true;
}

bool validate_unique_terminals(const Instance& instance, std::string& error)
{
    std::vector<int> owner(instance.map_size, -1);
    const auto& goals = instance.getGoalLocations();
    for (int agent = 0; agent < static_cast<int>(goals.size()); ++agent)
    {
        const int terminal = goals[agent].back();
        if (owner[terminal] >= 0)
        {
            error = "agents " + std::to_string(owner[terminal]) + " and " +
                    std::to_string(agent) + " have the same final goal, so both cannot finish there";
            return false;
        }
        owner[terminal] = agent;
    }
    return true;
}

bool validate_static_reachability(const Instance& instance,
                                  const PreprocessResult& preprocess,
                                  std::string& error)
{
    const auto& starts = instance.getStartLocations();
    const auto& goals = instance.getGoalLocations();
    for (int agent = 0; agent < static_cast<int>(goals.size()); ++agent)
    {
        int from = starts[agent];
        for (int goal = 0; goal < static_cast<int>(goals[agent].size()); ++goal)
        {
            if (distance_to_goal_vertex(preprocess, from, goals[agent][goal]) == UNREACHABLE)
            {
                error = "agent " + std::to_string(agent) + " cannot reach goal " +
                        std::to_string(goal);
                return false;
            }
            from = goals[agent][goal];
        }
    }
    return true;
}

std::vector<int> collect_unique_goal_vertices(const Instance& instance)
{
    std::vector<int> vertices;
    for (const auto& goals : instance.getGoalLocations())
        vertices.insert(vertices.end(), goals.begin(), goals.end());
    std::sort(vertices.begin(), vertices.end());
    vertices.erase(std::unique(vertices.begin(), vertices.end()), vertices.end());
    return vertices;
}

int edge_weight(const PreprocessResult& preprocess, const EventGraph& graph, int from, int to)
{
    const Event from_event = graph.event_from_id(from);
    const Event to_event = graph.event_from_id(to);
    if (from_event.agent != to_event.agent || from_event.goal_index + 1 != to_event.goal_index)
        return 1;
    return std::max(1, distance_to_goal_vertex(
        preprocess, graph.goal_vertex(from), graph.goal_vertex(to)));
}

int makespan_lower_bound(const Instance& instance, const PreprocessResult& preprocess)
{
    const EventGraph& graph = preprocess.event_graph;
    std::vector<int> order;
    graph.topological_order(order);
    std::vector<int> earliest(graph.num_events(), 0);
    const auto& starts = instance.getStartLocations();
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        const int first = graph.event_id(agent, 0);
        earliest[first] = distance_to_goal_vertex(preprocess, starts[agent], graph.goal_vertex(first));
    }
    for (int event : order)
    {
        for (int successor : graph.succs()[event])
        {
            earliest[successor] = std::max(
                earliest[successor], earliest[event] + edge_weight(preprocess, graph, event, successor));
        }
    }
    int result = 0;
    for (int value : earliest)
        result = std::max(result, value);
    return result;
}

} // namespace

int distance_to_goal_vertex(const PreprocessResult& preprocess, int vertex, int goal_vertex)
{
    return preprocess.exact_distance_table->distance(vertex, goal_vertex);
}

PreprocessResult preprocess_instance(const Instance& instance)
{
    PreprocessResult result;
    if (!validate_vertices(instance, result.error) ||
        !validate_unique_starts(instance, result.error) ||
        !validate_unique_terminals(instance, result.error) ||
        !result.event_graph.build(instance, result.error))
    {
        return result;
    }
    result.exact_distance_table =
        ExactDistanceTable::build(instance, collect_unique_goal_vertices(instance));
    if (!validate_static_reachability(instance, result, result.error))
        return result;
    result.makespan_lower_bound = makespan_lower_bound(instance, result);
    result.ok = true;
    return result;
}

} // namespace common
