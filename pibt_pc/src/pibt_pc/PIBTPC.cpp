#include "pibt_pc/PIBTPC.h"

#include "pibt_pc/Priority.h"
#include "common/RuntimeState.h"
#include "common/SolutionChecker.h"
#include "pibt_pc/SpatialPIBT.h"

#include <algorithm>
#include <chrono>
#include <random>
#include <string>
#include <vector>

namespace pibt_pc
{
namespace
{

using Clock = std::chrono::steady_clock;

double seconds_since(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

bool all_done(const std::vector<common::AgentStatus>& status)
{
    return std::all_of(status.begin(), status.end(),
        [](common::AgentStatus agent_status) { return agent_status == common::AgentStatus::Done; });
}

} // namespace

std::string to_string(FailureKind kind)
{
    switch (kind)
    {
    case FailureKind::None: return "None";
    case FailureKind::PreprocessFailed: return "PreprocessFailed";
    case FailureKind::ResourceLimit: return "ResourceLimit";
    case FailureKind::MaxStepsExceeded: return "MaxStepsExceeded";
    case FailureKind::CheckerRejectedSolution: return "CheckerRejectedSolution";
    }
    return "Unknown";
}

Solver::Solver(const Instance& instance, const Options& options)
    : instance_(instance), options_(options)
{
}

common::PreprocessResult Solver::preprocess() const
{
    return common::preprocess_instance(instance_);
}

Result Solver::solve() const
{
    return solve(preprocess());
}

Result Solver::solve(const common::PreprocessResult& preprocess) const
{
    const auto search_start = Clock::now();
    Result result;
    if (!preprocess.ok)
    {
        result.failure_kind = FailureKind::PreprocessFailed;
        result.message = "preprocess failed: " + preprocess.error;
        return result;
    }

    const common::EventGraph& graph = preprocess.event_graph;
    common::RuntimeState state = common::make_initial_runtime_state(instance_, graph);
    // PIBT-PC can cycle forever, so cap the number of steps.
    const int max_steps = options_.max_steps >= 0
        ? options_.max_steps
        : std::max(100, 8 * preprocess.makespan_lower_bound + 50);
    std::mt19937 rng(static_cast<std::mt19937::result_type>(options_.search_seed));
    const std::vector<float> fixed_epsilons = generate_fixed_epsilons(graph.num_agents(), rng);
    const std::vector<int> initial_work_distances =
        compute_initial_work_distances(instance_, preprocess);

    const auto finish = [&](FailureKind kind, const std::string& message) {
        result.success = kind == FailureKind::None;
        result.failure_kind = kind;
        result.message = message;
        result.paths = state.paths;
        result.completion_time = state.completion_time;
        return result;
    };

    for (int time = 0;; ++time)
    {
        result.search_runtime_seconds = seconds_since(search_start);
        if (options_.time_limit_seconds >= 0.0 &&
            result.search_runtime_seconds >= options_.time_limit_seconds)
        {
            return finish(FailureKind::ResourceLimit,
                "time limit reached at t=" + std::to_string(time));
        }

        std::vector<bool> completed_goal(graph.num_agents(), false);
        for (int event : common::complete_eligible_events(state, graph, time))
        {
            completed_goal[graph.owner(event)] = true;
            state.age[graph.owner(event)] = 0;
        }

        const std::vector<common::AgentStatus> status = common::compute_agent_statuses(state, graph);
        if (all_done(status))
        {
            result.search_runtime_seconds = seconds_since(search_start);
            const common::CheckResult check = common::check_solution(
                instance_, state.paths, state.completion_time);
            if (!check.ok)
            {
                return finish(FailureKind::CheckerRejectedSolution,
                    "checker rejected solution: " + check.message);
            }
            result.sum_of_costs = common::compute_sum_of_costs(state.paths, graph);
            result.sum_of_loss = common::compute_sum_of_loss(state.paths, state.completion_time, graph);
            return finish(FailureKind::None, "ok");
        }
        if (time == max_steps)
        {
            return finish(FailureKind::MaxStepsExceeded,
                "max_steps exceeded at t=" + std::to_string(time));
        }

        const std::vector<PriorityValue> base =
            compute_base_priorities(state, initial_work_distances);
        const std::vector<PriorityValue> effective =
            compute_effective_priorities(state, graph, status, base);
        const std::vector<MotionKey> motion =
            compute_motion_keys(base, effective, status, fixed_epsilons);
        state.pos = plan_next_positions(instance_, preprocess, state, motion, rng);

        // Age counts the steps since the agent last completed a goal.
        // It is zero while the agent rests at its final goal with no goals left.
        for (int agent = 0; agent < graph.num_agents(); ++agent)
        {
            state.paths[agent].push_back(state.pos[agent]);
            if (completed_goal[agent])
                continue;
            if (state.k[agent] < graph.num_goals(agent) ||
                state.pos[agent] != graph.final_goal_vertex(agent))
                ++state.age[agent];
            else
                state.age[agent] = 0;
        }
    }
}

} // namespace pibt_pc
