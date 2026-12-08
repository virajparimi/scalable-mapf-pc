#include "lacam_pc/State.h"

#include <cstdint>

namespace lacam_pc
{
namespace
{

uint64_t mix(uint64_t value)
{
    value += UINT64_C(0x9e3779b97f4a7c15);
    value = (value ^ (value >> 30)) * UINT64_C(0xbf58476d1ce4e5b9);
    value = (value ^ (value >> 27)) * UINT64_C(0x94d049bb133111eb);
    return value ^ (value >> 31);
}

uint64_t append(uint64_t hash, int value)
{
    return mix(hash ^ mix(static_cast<uint64_t>(static_cast<int64_t>(value))));
}

} // namespace

std::size_t StateHash::operator()(const State& state) const
{
    uint64_t hash = mix(state.pos.size());
    for (int value : state.pos)
        hash = append(hash, value);
    hash = mix(hash ^ mix(state.k.size()));
    for (int value : state.k)
        hash = append(hash, value);
    return static_cast<std::size_t>(hash);
}

} // namespace lacam_pc
