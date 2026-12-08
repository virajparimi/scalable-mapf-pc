#include "pibt_pc/SpatialPIBT.h"

#include <algorithm>
#include <random>
#include <vector>

namespace pibt_pc
{
namespace
{

constexpr int NONE = -1;

class PIBTStep
{
public:
    PIBTStep(
        const Instance& instance,
        const common::PreprocessResult& preprocess,
        const common::RuntimeState& state,
        std::mt19937& rng)
        : instance_(instance),
          preprocess_(preprocess),
          state_(state),
          rng_(rng),
          next_pos_(state.pos.size(), NONE),
          occupant_now_(instance.map_size, NONE),
          occupant_next_(instance.map_size, NONE)
    {
        for (int agent = 0; agent < static_cast<int>(state.pos.size()); ++agent)
            occupant_now_[state.pos[agent]] = agent;
    }

    std::vector<int> run(const std::vector<MotionKey>& motion_keys)
    {
        // An agent that nobody has pushed can always stay put, so planning it always succeeds.
        for (int agent : sort_agents_by_motion_key(motion_keys))
        {
            if (next_pos_[agent] == NONE)
                plan(agent, NONE);
        }
        return next_pos_;
    }

private:
    // Moving onto an occupied vertex pushes its occupant, which then plans next.
    // If the occupant cannot get out of the way, the agent tries its next candidate.
    bool plan(int agent, int pusher)
    {
        const int origin = state_.pos[agent];
        const int pusher_origin = pusher == NONE ? NONE : state_.pos[pusher];
        for (int destination : candidates(agent))
        {
            if (occupant_next_[destination] != NONE || destination == pusher_origin)
                continue;
            const int occupant = occupant_now_[destination];
            const bool other_occupant = occupant != NONE && occupant != agent;
            if (other_occupant && next_pos_[occupant] == origin)
                continue;

            next_pos_[agent] = destination;
            occupant_next_[destination] = agent;
            const bool pushes_occupant = other_occupant && next_pos_[occupant] == NONE;
            if (!pushes_occupant || plan(occupant, agent))
                return true;
            next_pos_[agent] = NONE;
            occupant_next_[destination] = NONE;
        }
        return false;
    }

    // The current vertex and its neighbors, closest to the target first.
    // Ties go to vertices that are empty now, then to a random order.
    std::vector<int> candidates(int agent)
    {
        std::vector<int> vertices = instance_.getNeighbors(state_.pos[agent]);
        vertices.push_back(state_.pos[agent]);
        std::shuffle(vertices.begin(), vertices.end(), rng_);

        const int target = preprocess_.event_graph.target_vertex(agent, state_.k[agent]);
        std::stable_sort(vertices.begin(), vertices.end(), [this, target](int lhs, int rhs) {
            const int lhs_distance = common::distance_to_goal_vertex(preprocess_, lhs, target);
            const int rhs_distance = common::distance_to_goal_vertex(preprocess_, rhs, target);
            if (lhs_distance != rhs_distance)
                return lhs_distance < rhs_distance;
            return occupant_now_[lhs] == NONE && occupant_now_[rhs] != NONE;
        });
        return vertices;
    }

    const Instance& instance_;
    const common::PreprocessResult& preprocess_;
    const common::RuntimeState& state_;
    std::mt19937& rng_;
    std::vector<int> next_pos_;
    std::vector<int> occupant_now_;
    std::vector<int> occupant_next_;
};

} // namespace

std::vector<int> plan_next_positions(
    const Instance& instance,
    const common::PreprocessResult& preprocess,
    const common::RuntimeState& state,
    const std::vector<MotionKey>& motion_keys,
    std::mt19937& rng)
{
    return PIBTStep(instance, preprocess, state, rng).run(motion_keys);
}

} // namespace pibt_pc
