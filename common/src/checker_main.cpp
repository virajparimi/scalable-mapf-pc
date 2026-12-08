#include "common/Instance.h"
#include "common/EventGraph.h"
#include "common/SolutionChecker.h"

#include <boost/program_options.hpp>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

struct Solution
{
    std::vector<std::vector<int>> paths;
    std::vector<int> completion_time;
};

Solution load_solution(const std::string& path, const common::EventGraph& graph)
{
    std::ifstream input(path);
    if (!input)
        throw std::runtime_error("cannot open solution file: " + path);

    Solution solution;
    solution.paths.resize(graph.num_agents());
    solution.completion_time.assign(graph.num_events(), -1);
    std::string line;
    while (std::getline(input, line))
    {
        std::istringstream fields(line);
        std::string kind;
        fields >> kind;
        int agent = -1;
        char colon = 0;
        if (kind == "agent")
        {
            fields >> agent >> colon;
            if (!fields || colon != ':' || agent < 0 || agent >= graph.num_agents() ||
                !solution.paths[agent].empty())
                throw std::runtime_error("bad path line: " + line);
            int vertex = -1;
            while (fields >> vertex)
                solution.paths[agent].push_back(vertex);
            if (!fields.eof())
                throw std::runtime_error("bad path line: " + line);
        }
        else if (kind == "event")
        {
            int goal = -1;
            int time = -1;
            char open = 0;
            char comma = 0;
            char close = 0;
            fields >> open >> agent >> comma >> goal >> close >> colon >> time;
            const int event = fields ? graph.event_id(agent, goal) : -1;
            if (event < 0)
                throw std::runtime_error("bad completion line: " + line);
            solution.completion_time[event] = time;
        }
    }
    return solution;
}

} // namespace

int main(int argc, char** argv)
{
    namespace po = boost::program_options;
    po::options_description description("Checks a MAPF-PC solution file");
    description.add_options()
        ("help,h", "show this help")
        ("map,m", po::value<std::string>()->required(), "map file")
        ("agents,a", po::value<std::string>()->required(), "instance file")
        ("agentNum,k", po::value<int>()->required(), "number of agents")
        ("solution", po::value<std::string>()->required(), "solution file");

    try
    {
        po::variables_map values;
        po::store(po::parse_command_line(argc, argv, description), values);
        if (values.count("help"))
        {
            std::cout << description << std::endl;
            return 0;
        }
        po::notify(values);

        const Instance instance(values["map"].as<std::string>(),
            values["agents"].as<std::string>(), values["agentNum"].as<int>());
        common::EventGraph graph;
        std::string error;
        if (!graph.build(instance, error))
            throw std::runtime_error(error);
        const Solution solution = load_solution(values["solution"].as<std::string>(), graph);
        const common::CheckResult check =
            common::check_solution(instance, solution.paths, solution.completion_time);
        if (!check.ok)
        {
            std::cout << "invalid: " << check.message << std::endl;
            return 1;
        }
        std::cout << "valid, sum of loss "
                  << common::compute_sum_of_loss(solution.paths, solution.completion_time, graph)
                  << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "checker error: " << error.what() << std::endl;
        return 2;
    }
}
