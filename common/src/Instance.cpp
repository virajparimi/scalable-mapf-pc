#include "common/Instance.h"

#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

bool starts_with(const std::string& value, const std::string& prefix)
{
    return value.compare(0, prefix.size(), prefix) == 0;
}

std::vector<int> parse_integers(const std::string& line)
{
    std::istringstream input(line);
    std::vector<int> values;
    int value = 0;
    while (input >> value)
        values.push_back(value);
    return values;
}

} // namespace

Instance::Instance(const std::string& map_file, const std::string& agents_file, int num_agents)
{
    loadMap(map_file);
    loadAgents(agents_file, num_agents);
}

bool Instance::isObstacle(int location) const
{
    return location < 0 || location >= map_size || map[location];
}

bool Instance::validMove(int current, int next) const
{
    if (isObstacle(current) || isObstacle(next))
        return false;
    const int row_delta = std::abs(getRowCoordinate(current) - getRowCoordinate(next));
    const int col_delta = std::abs(getColCoordinate(current) - getColCoordinate(next));
    return row_delta + col_delta <= 1;
}

std::vector<int> Instance::getNeighbors(int current) const
{
    std::vector<int> neighbors;
    if (isObstacle(current))
        return neighbors;
    const int candidates[4] = {
        current + 1,
        current - 1,
        current + num_of_cols,
        current - num_of_cols};
    for (int next : candidates)
    {
        if (validMove(current, next))
            neighbors.push_back(next);
    }
    return neighbors;
}

void Instance::loadMap(const std::string& path)
{
    std::ifstream input(path.c_str());
    if (!input)
        throw std::runtime_error("cannot open map file: " + path);

    std::string line, height, width, marker;
    std::getline(input, line);
    input >> height >> num_of_rows >> width >> num_of_cols >> marker;
    if (!input || height != "height" || width != "width" || marker != "map" ||
        num_of_rows <= 0 || num_of_cols <= 0)
    {
        throw std::runtime_error("invalid map header in: " + path);
    }
    std::getline(input, line);

    map_size = num_of_rows * num_of_cols;
    map.assign(map_size, true);
    for (int row = 0; row < num_of_rows; ++row)
    {
        if (!std::getline(input, line) || static_cast<int>(line.size()) < num_of_cols)
            throw std::runtime_error("truncated map row in: " + path);
        for (int col = 0; col < num_of_cols; ++col)
            map[linearizeCoordinate(row, col)] = line[col] != '.';
    }
}

void Instance::loadAgents(const std::string& path, int num_agents)
{
    if (num_agents <= 0)
        throw std::runtime_error("agent count must be positive");
    std::ifstream input(path.c_str());
    if (!input)
        throw std::runtime_error("cannot open agents file: " + path);

    num_of_agents = num_agents;
    start_locations.assign(num_agents, -1);
    goal_locations.assign(num_agents, {});
    precedence_constraints.clear();

    std::string line;
    std::getline(input, line);
    for (int agent = 0; agent < num_agents; ++agent)
    {
        do
        {
            if (!std::getline(input, line))
                throw std::runtime_error("agents file has fewer agent rows than requested");
        }
        while (line.empty() || line[0] == '#');

        const std::vector<int> values = parse_integers(line);
        if (!values.empty() && values[0] < 1)
            throw std::runtime_error("agent " + std::to_string(agent) + " needs at least one goal");
        if (values.empty() || static_cast<int>(values.size()) != 3 + 2 * values[0])
            throw std::runtime_error("invalid row for agent " + std::to_string(agent));

        const auto free_cell = [&](int col, int row) {
            if (row < 0 || row >= num_of_rows || col < 0 || col >= num_of_cols ||
                map[linearizeCoordinate(row, col)])
            {
                throw std::runtime_error(
                    "agent " + std::to_string(agent) + " has a start or goal outside the free cells");
            }
            return linearizeCoordinate(row, col);
        };
        start_locations[agent] = free_cell(values[1], values[2]);
        for (int goal = 0; goal < values[0]; ++goal)
            goal_locations[agent].push_back(free_cell(values[3 + 2 * goal], values[4 + 2 * goal]));
    }

    while (std::getline(input, line))
    {
        if (line.empty() || starts_with(line, "temporal"))
            continue;
        const std::vector<int> values = parse_integers(line);
        if (values.empty())
            continue;
        if (values.size() != 4)
            throw std::runtime_error("invalid precedence constraint row: " + line);
        const int from_agent = values[0];
        const int from_goal = values[1];
        const int to_agent = values[2];
        const int to_goal = values[3];
        if (from_agent < 0 || from_agent >= num_agents ||
            to_agent < 0 || to_agent >= num_agents)
        {
            throw std::runtime_error("precedence constraint refers to a missing agent");
        }
        precedence_constraints.push_back({from_agent, from_goal, to_agent, to_goal});
    }
}
