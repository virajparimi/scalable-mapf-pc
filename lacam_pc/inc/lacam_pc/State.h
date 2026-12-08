#pragma once

#include <cstddef>
#include <vector>

namespace lacam_pc
{

// A search state: each agent's vertex and how many of its goals it has completed.
struct State
{
    std::vector<int> pos;
    std::vector<int> k;
};

inline bool operator==(const State& lhs, const State& rhs)
{
    return lhs.pos == rhs.pos && lhs.k == rhs.k;
}

struct StateHash
{
    std::size_t operator()(const State& state) const;
};

} // namespace lacam_pc
