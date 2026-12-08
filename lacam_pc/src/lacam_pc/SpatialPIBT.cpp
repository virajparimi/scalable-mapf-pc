#include "lacam_pc/SpatialPIBT.h"

#include <algorithm>
#include <cstdint>
#include <vector>

namespace lacam_pc
{
namespace
{

constexpr int NONE = -1;

uint64_t mix64(uint64_t value)
{
    value += UINT64_C(0x9e3779b97f4a7c15);
    value = (value ^ (value >> 30)) * UINT64_C(0xbf58476d1ce4e5b9);
    value = (value ^ (value >> 27)) * UINT64_C(0x94d049bb133111eb);
    return value ^ (value >> 31);
}

uint64_t hash_append(uint64_t hash, uint64_t value)
{
    return mix64(hash ^ mix64(value));
}

uint64_t hash_int(uint64_t hash, int value)
{
    return hash_append(hash, static_cast<uint64_t>(static_cast<int64_t>(value)));
}

uint64_t state_hash(uint64_t seed, const State& state)
{
    uint64_t hash = hash_append(mix64(seed), state.pos.size());
    for (int value : state.pos)
        hash = hash_int(hash, value);
    hash = hash_append(hash, state.k.size());
    for (int value : state.k)
        hash = hash_int(hash, value);
    return hash;
}

uint64_t tie_break(uint64_t state_hash, uint64_t context, int agent, int vertex)
{
    const uint64_t hash = hash_int(hash_int(hash_append(state_hash, context), agent), vertex);
    return hash_append(hash, 0);
}

struct CandidateKey
{
    int distance = 0;
    int hindrance = 0;
    int occupied = 0;
    uint64_t tie_break = 0;
    int vertex = 0;
};

bool operator<(const CandidateKey& lhs, const CandidateKey& rhs)
{
    if (lhs.distance != rhs.distance)
        return lhs.distance < rhs.distance;
    if (lhs.hindrance != rhs.hindrance)
        return lhs.hindrance < rhs.hindrance;
    if (lhs.occupied != rhs.occupied)
        return lhs.occupied < rhs.occupied;
    if (lhs.tie_break != rhs.tie_break)
        return lhs.tie_break < rhs.tie_break;
    return lhs.vertex < rhs.vertex;
}

class Planner
{
public:
    Planner(
        const Instance& instance,
        const common::PreprocessResult& preprocess,
        const State& state,
        const std::vector<int>& constrained_next_pos,
        uint64_t search_seed,
        uint64_t tie_break_context,
        bool use_hindrance,
        const std::function<bool()>& time_is_up)
        : instance_(instance),
          preprocess_(preprocess),
          state_(state),
          constrained_(constrained_next_pos),
          state_hash_(state_hash(search_seed, state)),
          context_(tie_break_context),
          use_hindrance_(use_hindrance),
          time_is_up_(time_is_up),
          next_pos_(state.pos.size(), NONE),
          occupant_now_(instance.map_size, NONE),
          occupant_next_(instance.map_size, NONE),
          constrained_owner_(instance.map_size, NONE)
    {
    }

    StepResult run(const std::vector<int>& agent_order, std::vector<int>& next_pos)
    {
        for (int agent = 0; agent < static_cast<int>(state_.pos.size()); ++agent)
            occupant_now_[state_.pos[agent]] = agent;
        for (int agent = 0; agent < static_cast<int>(constrained_.size()); ++agent)
        {
            const int vertex = constrained_[agent];
            if (vertex == NONE)
                continue;
            if (constrained_owner_[vertex] != NONE)
                return StepResult::NoValidMove;
            constrained_owner_[vertex] = agent;
        }
        for (int agent : agent_order)
        {
            if (next_pos_[agent] == NONE && !pibt(agent, NONE))
                return out_of_time_ ? StepResult::OutOfTime : StepResult::NoValidMove;
        }
        next_pos = next_pos_;
        return StepResult::Planned;
    }

private:
    int distance(int agent, int vertex) const
    {
        const int target = preprocess_.event_graph.target_vertex(agent, state_.k[agent]);
        return common::distance_to_goal_vertex(preprocess_, vertex, target);
    }

    // How many neighboring agents this vertex would bring closer to their targets.
    int hindrance(int agent, int vertex) const
    {
        int count = 0;
        for (int neighbor : instance_.getNeighbors(state_.pos[agent]))
        {
            const int other = occupant_now_[neighbor];
            if (other == NONE || state_.pos[other] == vertex)
                continue;
            if (distance(other, vertex) < distance(other, state_.pos[other]))
                ++count;
        }
        return count;
    }

    // Closest to the target first, then least hindrance, then empty, then a seeded random order.
    // The swap rule reverses the distance order.
    std::vector<int> candidates(int agent, bool reverse_distance) const
    {
        if (constrained_[agent] != NONE)
            return {constrained_[agent]};
        std::vector<int> vertices = instance_.getNeighbors(state_.pos[agent]);
        vertices.push_back(state_.pos[agent]);
        std::vector<CandidateKey> keys;
        for (int vertex : vertices)
        {
            CandidateKey key;
            key.distance = reverse_distance ? -distance(agent, vertex) : distance(agent, vertex);
            key.hindrance = use_hindrance_ && !reverse_distance ? hindrance(agent, vertex) : 0;
            key.occupied = occupant_now_[vertex] == NONE ? 0 : 1;
            key.tie_break = tie_break(state_hash_, context_, agent, vertex);
            key.vertex = vertex;
            keys.push_back(key);
        }
        std::sort(keys.begin(), keys.end());
        for (std::size_t i = 0; i < keys.size(); ++i)
            vertices[i] = keys[i].vertex;
        return vertices;
    }

    bool free_to_plan(int agent) const
    {
        return next_pos_[agent] == NONE && constrained_[agent] == NONE;
    }

    // Follows the corridor from the two agents and reports whether they must pass each other.
    bool swap_required(int pusher, int puller, int pusher_vertex, int puller_vertex) const
    {
        for (int steps = 0;
             distance(pusher, puller_vertex) < distance(pusher, pusher_vertex);
             ++steps)
        {
            int exits = 0;
            int next_vertex = NONE;
            for (int neighbor : instance_.getNeighbors(puller_vertex))
            {
                if (neighbor != pusher_vertex)
                {
                    ++exits;
                    next_vertex = neighbor;
                }
            }
            if (exits >= 2)
                return false;
            if (exits == 0)
                break;
            if (steps >= instance_.map_size)
                return false;
            pusher_vertex = puller_vertex;
            puller_vertex = next_vertex;
        }
        const int pusher_from = distance(pusher, pusher_vertex);
        return distance(puller, pusher_vertex) < distance(puller, puller_vertex) &&
            (pusher_from == 0 || distance(pusher, puller_vertex) < pusher_from);
    }

    // Follows the corridor and reports whether it opens up so that the two agents can pass.
    bool swap_possible(int pusher_vertex, int puller_vertex) const
    {
        const int start = pusher_vertex;
        for (int steps = 0; puller_vertex != start; ++steps)
        {
            int exits = 0;
            int next_vertex = NONE;
            for (int neighbor : instance_.getNeighbors(puller_vertex))
            {
                if (neighbor != pusher_vertex)
                {
                    ++exits;
                    next_vertex = neighbor;
                }
            }
            if (exits >= 2)
                return true;
            if (exits == 0 || steps >= instance_.map_size)
                return false;
            pusher_vertex = puller_vertex;
            puller_vertex = next_vertex;
        }
        return false;
    }

    int find_swap_partner(int agent, int preferred_vertex) const
    {
        if (constrained_[agent] != NONE)
            return NONE;
        const int origin = state_.pos[agent];
        const int blocker = occupant_now_[preferred_vertex];
        if (blocker != NONE && blocker != agent && free_to_plan(blocker) &&
            swap_required(agent, blocker, origin, state_.pos[blocker]) &&
            swap_possible(state_.pos[blocker], origin))
        {
            return blocker;
        }
        if (preferred_vertex == origin)
            return NONE;
        for (int neighbor : instance_.getNeighbors(origin))
        {
            const int other = occupant_now_[neighbor];
            if (other == NONE || state_.pos[other] == preferred_vertex)
                continue;
            if (swap_required(other, agent, origin, preferred_vertex) &&
                swap_possible(preferred_vertex, origin))
            {
                return other;
            }
        }
        return NONE;
    }

    void pull(int partner, int agent, int destination)
    {
        const int target = state_.pos[agent];
        if (!free_to_plan(partner) || destination == state_.pos[partner] ||
            !instance_.validMove(state_.pos[partner], target) ||
            occupant_next_[target] != NONE ||
            (constrained_owner_[target] != NONE && constrained_owner_[target] != partner))
        {
            return;
        }
        occupant_next_[target] = partner;
        next_pos_[partner] = target;
    }

    // LaCAM2's swap rule: when two agents must pass each other in a corridor, the agent
    // moves away from its target and pulls its partner into the vertex it leaves.
    bool pibt(int agent, int pusher)
    {
        if (out_of_time_ || time_is_up_())
        {
            out_of_time_ = true;
            return false;
        }
        std::vector<int> ordered = candidates(agent, false);
        const int partner = find_swap_partner(agent, ordered.front());
        if (partner != NONE)
            ordered = candidates(agent, true);

        for (std::size_t index = 0; index < ordered.size(); ++index)
        {
            const int vertex = ordered[index];
            if ((constrained_owner_[vertex] != NONE && constrained_owner_[vertex] != agent) ||
                occupant_next_[vertex] != NONE ||
                (pusher != NONE && vertex == state_.pos[pusher]))
            {
                continue;
            }
            const int occupant = occupant_now_[vertex];
            const bool other_occupant = occupant != NONE && occupant != agent;
            if (other_occupant && next_pos_[occupant] == state_.pos[agent])
                continue;

            occupant_next_[vertex] = agent;
            next_pos_[agent] = vertex;
            if (other_occupant && next_pos_[occupant] == NONE && !pibt(occupant, agent))
            {
                occupant_next_[vertex] = NONE;
                next_pos_[agent] = NONE;
                if (out_of_time_)
                    return false;
                continue;
            }
            if (partner != NONE && index == 0)
                pull(partner, agent, vertex);
            return true;
        }
        return false;
    }

    const Instance& instance_;
    const common::PreprocessResult& preprocess_;
    const State& state_;
    const std::vector<int>& constrained_;
    uint64_t state_hash_;
    uint64_t context_;
    bool use_hindrance_;
    const std::function<bool()>& time_is_up_;
    bool out_of_time_ = false;
    std::vector<int> next_pos_;
    std::vector<int> occupant_now_;
    std::vector<int> occupant_next_;
    std::vector<int> constrained_owner_;
};

} // namespace

StepResult plan_next_positions(
    const Instance& instance,
    const common::PreprocessResult& preprocess,
    const State& state,
    const std::vector<int>& constrained_next_pos,
    const std::vector<int>& agent_order,
    uint64_t search_seed,
    uint64_t tie_break_context,
    bool use_hindrance,
    const std::function<bool()>& time_is_up,
    std::vector<int>& next_pos)
{
    Planner planner(instance, preprocess, state, constrained_next_pos, search_seed,
        tie_break_context, use_hindrance, time_is_up);
    return planner.run(agent_order, next_pos);
}

bool valid_joint_move(
    const Instance& instance,
    const std::vector<int>& pos,
    const std::vector<int>& next_pos)
{
    std::vector<int> now(instance.map_size, NONE);
    std::vector<int> next(instance.map_size, NONE);
    for (int agent = 0; agent < static_cast<int>(pos.size()); ++agent)
        now[pos[agent]] = agent;
    for (int agent = 0; agent < static_cast<int>(next_pos.size()); ++agent)
    {
        const int vertex = next_pos[agent];
        if (!instance.validMove(pos[agent], vertex) || next[vertex] != NONE)
            return false;
        next[vertex] = agent;
    }
    for (int agent = 0; agent < static_cast<int>(next_pos.size()); ++agent)
    {
        const int other = now[next_pos[agent]];
        if (other != NONE && other != agent && next_pos[other] == pos[agent])
            return false;
    }
    return true;
}

} // namespace lacam_pc
