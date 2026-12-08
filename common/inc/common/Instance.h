#pragma once

#include <string>
#include <vector>

struct PrecedenceConstraint
{
    int from_agent = -1;
    int from_goal = -1;
    int to_agent = -1;
    int to_goal = -1;
};

class Instance
{
public:
    Instance(const std::string& map_file, const std::string& agents_file, int num_agents);

    bool isObstacle(int location) const;
    bool validMove(int current, int next) const;
    std::vector<int> getNeighbors(int current) const;

    int linearizeCoordinate(int row, int col) const
    {
        return num_of_cols * row + col;
    }

    int getNumAgents() const { return num_of_agents; }
    const std::vector<int>& getStartLocations() const { return start_locations; }
    const std::vector<std::vector<int>>& getGoalLocations() const { return goal_locations; }
    const std::vector<PrecedenceConstraint>& getPrecedenceConstraints() const
    {
        return precedence_constraints;
    }

    int map_size = 0;

private:
    void loadMap(const std::string& path);
    void loadAgents(const std::string& path, int num_agents);
    int getRowCoordinate(int id) const { return id / num_of_cols; }
    int getColCoordinate(int id) const { return id % num_of_cols; }

    int num_of_rows = 0;
    int num_of_cols = 0;

    std::vector<char> map;
    int num_of_agents = 0;
    std::vector<int> start_locations;
    std::vector<std::vector<int>> goal_locations;
    std::vector<PrecedenceConstraint> precedence_constraints;
};
