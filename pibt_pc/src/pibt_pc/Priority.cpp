#include "pibt_pc/Priority.h"

#include <algorithm>
#include <numeric>
#include <random>
#include <utility>
#include <vector>

namespace pibt_pc
{

bool operator<(const PriorityValue& lhs, const PriorityValue& rhs)
{
    if (lhs.age != rhs.age)
        return lhs.age < rhs.age;
    return lhs.initial_work_distance < rhs.initial_work_distance;
}

bool operator<(const MotionKey& lhs, const MotionKey& rhs)
{
    if (lhs.effective_age != rhs.effective_age)
        return lhs.effective_age < rhs.effective_age;
    if (lhs.effective_initial_work_distance != rhs.effective_initial_work_distance)
        return lhs.effective_initial_work_distance < rhs.effective_initial_work_distance;
    if (lhs.ready != rhs.ready)
        return lhs.ready < rhs.ready;
    if (lhs.base_age != rhs.base_age)
        return lhs.base_age < rhs.base_age;
    if (lhs.base_initial_work_distance != rhs.base_initial_work_distance)
        return lhs.base_initial_work_distance < rhs.base_initial_work_distance;
    if (lhs.fixed_epsilon != rhs.fixed_epsilon)
        return lhs.fixed_epsilon < rhs.fixed_epsilon;
    return lhs.agent > rhs.agent;
}

std::vector<int> compute_initial_work_distances(const Instance& instance, const common::PreprocessResult& preprocess)
{
    const std::vector<int>& starts = instance.getStartLocations();
    const std::vector<std::vector<int>>& goals = instance.getGoalLocations();
    std::vector<int> distances(starts.size(), 0);
    for (int agent = 0; agent < static_cast<int>(starts.size()); agent++)
    {
        int from = starts[agent];
        for (int goal : goals[agent])
        {
            distances[agent] += common::distance_to_goal_vertex(preprocess, from, goal);
            from = goal;
        }
    }
    return distances;
}

std::vector<float> generate_fixed_epsilons(int num_agents, std::mt19937& rng)
{
    std::vector<float> epsilon(num_agents);
    std::uniform_real_distribution<float> distribution(0.0f, 1.0f);
    for (int agent = 0; agent < num_agents; agent++)
        epsilon[agent] = distribution(rng);
    return epsilon;
}

std::vector<PriorityValue> compute_base_priorities(
    const common::RuntimeState& state,
    const std::vector<int>& initial_work_distances)
{
    std::vector<PriorityValue> base(state.age.size());
    for (int agent = 0; agent < static_cast<int>(base.size()); agent++)
        base[agent] = {state.age[agent], initial_work_distances[agent]};
    return base;
}

// Precedence donation: raise each predecessor owner to the priority of the agents it blocks.
std::vector<PriorityValue> compute_effective_priorities(
    const common::RuntimeState& state,
    const common::EventGraph& graph,
    const std::vector<common::AgentStatus>& status,
    const std::vector<PriorityValue>& base)
{
    std::vector<PriorityValue> effective = base;
    common::propagate_donations(effective, common::build_donation_edges(state, graph, status));
    return effective;
}

std::vector<MotionKey> compute_motion_keys(
    const std::vector<PriorityValue>& base,
    const std::vector<PriorityValue>& effective,
    const std::vector<common::AgentStatus>& status,
    const std::vector<float>& fixed_epsilons)
{
    std::vector<MotionKey> motion(base.size());
    for (int agent = 0; agent < static_cast<int>(motion.size()); agent++)
    {
        motion[agent] = {
            effective[agent].age,
            effective[agent].initial_work_distance,
            status[agent] == common::AgentStatus::Ready ? 1 : 0,
            base[agent].age,
            base[agent].initial_work_distance,
            fixed_epsilons[agent],
            agent};
    }
    return motion;
}

std::vector<int> sort_agents_by_motion_key(const std::vector<MotionKey>& motion_keys)
{
    std::vector<int> order(motion_keys.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&motion_keys](int lhs, int rhs) {
        return motion_keys[rhs] < motion_keys[lhs];
    });
    return order;
}

} // namespace pibt_pc
