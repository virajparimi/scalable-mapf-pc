#pragma once

#include "common/Donation.h"

#include <random>
#include <vector>

namespace pibt_pc
{

// An agent's priority: its age first, then the total distance of its goal sequence.
struct PriorityValue
{
    int age = 0;
    int initial_work_distance = 0;
};

// Agents plan in decreasing order of this key. Ties on donated priority go to ready agents,
// then to the agent's own priority, then to a fixed random value.
struct MotionKey
{
    int effective_age = 0;
    int effective_initial_work_distance = 0;
    int ready = 0;
    int base_age = 0;
    int base_initial_work_distance = 0;
    float fixed_epsilon = 0.0f;
    int agent = -1;
};

bool operator<(const PriorityValue& lhs, const PriorityValue& rhs);
bool operator<(const MotionKey& lhs, const MotionKey& rhs);

std::vector<int> compute_initial_work_distances(const Instance& instance, const common::PreprocessResult& preprocess);
std::vector<float> generate_fixed_epsilons(int num_agents, std::mt19937& rng);
std::vector<PriorityValue> compute_base_priorities(
    const common::RuntimeState& state,
    const std::vector<int>& initial_work_distances);
std::vector<PriorityValue> compute_effective_priorities(
    const common::RuntimeState& state,
    const common::EventGraph& graph,
    const std::vector<common::AgentStatus>& status,
    const std::vector<PriorityValue>& base);
std::vector<MotionKey> compute_motion_keys(
    const std::vector<PriorityValue>& base,
    const std::vector<PriorityValue>& effective,
    const std::vector<common::AgentStatus>& status,
    const std::vector<float>& fixed_epsilons);
std::vector<int> sort_agents_by_motion_key(const std::vector<MotionKey>& motion_keys);

} // namespace pibt_pc
