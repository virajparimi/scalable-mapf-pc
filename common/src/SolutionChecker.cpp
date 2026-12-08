#include "common/SolutionChecker.h"

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace common
{
namespace
{

CheckResult fail(const std::string& message)
{
    return {false, message};
}

std::string at_time(int time)
{
    return " at t=" + std::to_string(time);
}

int path_horizon(const std::vector<std::vector<int>>& paths)
{
    int horizon = 0;
    for (const auto& path : paths)
        horizon = std::max(horizon, static_cast<int>(path.size()) - 1);
    return horizon;
}

// An agent stays at its last vertex after its path ends.
int location_at(const std::vector<int>& path, int time)
{
    return time < static_cast<int>(path.size()) ? path[time] : path.back();
}

CheckResult check_paths(
    const Instance& instance,
    const std::vector<std::vector<int>>& paths,
    int horizon)
{
    const std::vector<int>& starts = instance.getStartLocations();
    const int num_agents = static_cast<int>(starts.size());
    if (static_cast<int>(paths.size()) != num_agents)
        return fail("path count does not match the agent count");
    for (int agent = 0; agent < num_agents; ++agent)
    {
        const std::vector<int>& path = paths[agent];
        const std::string name = "agent " + std::to_string(agent);
        if (path.empty())
            return fail(name + " has an empty path");
        if (path[0] != starts[agent])
            return fail(name + " does not begin at its start");
        for (int time = 0; time < static_cast<int>(path.size()); ++time)
        {
            if (instance.isObstacle(path[time]))
                return fail(name + " is on a blocked vertex" + at_time(time));
            if (time > 0 && !instance.validMove(path[time - 1], path[time]))
                return fail(name + " makes an illegal move" + at_time(time - 1));
        }
    }

    std::vector<int> occupant(instance.map_size, -1);
    for (int time = 0; time <= horizon; ++time)
    {
        for (int agent = 0; agent < num_agents; ++agent)
        {
            const int vertex = location_at(paths[agent], time);
            if (occupant[vertex] >= 0)
            {
                return fail("agents " + std::to_string(occupant[vertex]) + " and " +
                    std::to_string(agent) + " collide" + at_time(time));
            }
            occupant[vertex] = agent;
        }
        for (int agent = 0; time < horizon && agent < num_agents; ++agent)
        {
            const int from = location_at(paths[agent], time);
            const int to = location_at(paths[agent], time + 1);
            const int other = occupant[to];
            if (from != to && other >= 0 && location_at(paths[other], time + 1) == from)
            {
                return fail("agents " + std::to_string(agent) + " and " +
                    std::to_string(other) + " swap vertices" + at_time(time));
            }
        }
        for (int agent = 0; agent < num_agents; ++agent)
            occupant[location_at(paths[agent], time)] = -1;
    }
    return {true, "ok"};
}

// A goal completes at the first step its agent is there after all its predecessors completed.
CheckResult check_completion_times(
    const std::vector<std::vector<int>>& paths,
    const EventGraph& graph,
    int horizon,
    const std::vector<int>& completion_time)
{
    std::vector<int> goals_done(graph.num_agents(), 0);
    std::vector<int> replayed(graph.num_events(), -1);
    for (int time = 0; time <= horizon; ++time)
    {
        const std::vector<int> completed_before = replayed;
        for (int agent = 0; agent < graph.num_agents(); ++agent)
        {
            if (goals_done[agent] == graph.num_goals(agent))
                continue;
            const int event = graph.event_id(agent, goals_done[agent]);
            if (location_at(paths[agent], time) != graph.goal_vertex(event))
                continue;
            const std::vector<int>& preds = graph.preds()[event];
            if (std::any_of(preds.begin(), preds.end(),
                    [&](int pred) { return completed_before[pred] < 0; }))
                continue;
            replayed[event] = time;
            ++goals_done[agent];
        }
    }
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        if (goals_done[agent] < graph.num_goals(agent))
        {
            return fail("goal " + std::to_string(goals_done[agent]) + " of agent " +
                std::to_string(agent) + " never completes");
        }
    }
    if (replayed != completion_time)
        return fail("the reported completion times differ from the replay");
    return {true, "ok"};
}

CheckResult check_final_goals(
    const std::vector<std::vector<int>>& paths,
    const EventGraph& graph,
    int horizon)
{
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        if (location_at(paths[agent], horizon) != graph.final_goal_vertex(agent))
            return fail("agent " + std::to_string(agent) + " does not end at its final goal");
    }
    return {true, "ok"};
}

} // namespace

// Each agent's cost is the step from which it stays at its final goal.
int64_t compute_sum_of_costs(
    const std::vector<std::vector<int>>& paths,
    const EventGraph& graph)
{
    int64_t sum = 0;
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        const std::vector<int>& path = paths[agent];
        int time = static_cast<int>(path.size()) - 1;
        while (time > 0 && path[time - 1] == graph.final_goal_vertex(agent))
            --time;
        sum += time;
    }
    return sum;
}

// Each step costs an agent 1 until its final goal is complete and it stays there.
int64_t compute_sum_of_loss(
    const std::vector<std::vector<int>>& paths,
    const std::vector<int>& completion_time,
    const EventGraph& graph)
{
    const int horizon = path_horizon(paths);
    int64_t sum = 0;
    for (int agent = 0; agent < graph.num_agents(); ++agent)
    {
        const int final_vertex = graph.final_goal_vertex(agent);
        const int final_completion =
            completion_time[graph.event_id(agent, graph.num_goals(agent) - 1)];
        for (int time = 0; time < horizon; ++time)
        {
            const bool resting = final_completion <= time &&
                location_at(paths[agent], time) == final_vertex &&
                location_at(paths[agent], time + 1) == final_vertex;
            if (!resting)
                ++sum;
        }
    }
    return sum;
}

CheckResult check_solution(
    const Instance& instance,
    const std::vector<std::vector<int>>& paths,
    const std::vector<int>& completion_time)
{
    EventGraph graph;
    std::string error;
    if (!graph.build(instance, error))
        return fail(error);
    if (static_cast<int>(completion_time.size()) != graph.num_events())
        return fail("completion time count does not match the goal count");

    const int horizon = path_horizon(paths);
    CheckResult check = check_paths(instance, paths, horizon);
    if (check.ok)
        check = check_completion_times(paths, graph, horizon, completion_time);
    if (check.ok)
        check = check_final_goals(paths, graph, horizon);
    return check;
}

} // namespace common
