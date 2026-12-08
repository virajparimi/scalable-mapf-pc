#pragma once

#include "CBS.h"
#include "common/RunOutput.h"
#include "FinalGoalValidation.h"

#include <boost/program_options.hpp>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

// The command line and output shared by cbs_pc and pbs_pc. make_solver builds the configured solver.
template <typename Solver>
int run_baseline(
    int argc,
    char** argv,
    const std::string& solver_name,
    const std::function<std::unique_ptr<Solver>(const Instance&, int screen)>& make_solver)
{
    namespace po = boost::program_options;
    po::options_description description(solver_name + " options");
    description.add_options()
        ("help,h", "show this help")
        ("map,m", po::value<std::string>()->required(), "map file")
        ("agents,a", po::value<std::string>()->required(), "instance file")
        ("agentNum,k", po::value<int>()->required(), "number of agents")
        ("output,o", po::value<std::string>(), "append a result row to this CSV file")
        ("savePaths", po::value<std::string>(), "write the solution to this file")
        ("screen,s", po::value<int>()->default_value(1), "0: quiet, 1: results, 2: detailed")
        ("seed", po::value<int>()->default_value(1), "random seed")
        ("timeLimit,t", po::value<double>()->default_value(-1.0),
            "search time limit in seconds (-1 for none)");
    po::variables_map values;
    try
    {
        po::store(po::parse_command_line(argc, argv, description), values);
        if (values.count("help"))
        {
            std::cout << description << std::endl;
            return 0;
        }
        po::notify(values);
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << "\n" << description << std::endl;
        return 2;
    }
    const double time_limit = values["timeLimit"].as<double>();
    if (!std::isfinite(time_limit) || time_limit < -1.0)
    {
        std::cerr << "timeLimit must be -1 or nonnegative" << std::endl;
        return 2;
    }

    std::srand(values["seed"].as<int>());
    const Instance instance(values["map"].as<std::string>(), values["agents"].as<std::string>(),
        values["agentNum"].as<int>(), 0, 0, 0, 0);
    const auto preprocess_start = run_output::Clock::now();
    std::string error;
    std::unique_ptr<Solver> solver;
    if (baseline::validate_final_goals(instance, error))
    {
        solver = make_solver(instance, values["screen"].as<int>());
        solver->clear();
    }
    const double preprocess_seconds = run_output::seconds_since(preprocess_start);

    std::vector<std::vector<int>> locations;
    std::vector<std::vector<int>> goal_times;
    std::string failure_kind = "PreprocessFailed";
    std::string message = error;
    int64_t sum_of_loss = -1;
    int64_t sum_of_costs = -1;
    double search_seconds = 0.0;
    if (solver)
    {
        solver->solve(time_limit);
        search_seconds = solver->runtime;
        solver->getSolution(locations, goal_times);
        failure_kind = solver->solution_found ? "None"
            : solver->solution_cost == -1 ? "ResourceLimit" : "NoSolution";
        message = solver->solution_found ? "ok"
            : solver->solution_cost == -1 ? "time limit reached" : "no solution found";
        if (solver->solution_found)
        {
            sum_of_loss = solver->solution_cost;
            sum_of_costs = 0;
            for (const std::vector<int>& path : locations)
            {
                int time = static_cast<int>(path.size()) - 1;
                while (time > 0 && path[time - 1] == path.back())
                    --time;
                sum_of_costs += time;
            }
        }
    }

    int num_events = 0;
    for (const std::vector<int>& goals : instance.getGoalLocations())
        num_events += static_cast<int>(goals.size());
    const run_output::Fields fields = {
        {"solver", solver_name},
        {"success", run_output::text(failure_kind == "None")},
        {"failure_kind", failure_kind},
        {"message", message},
        {"num_agents", run_output::text(instance.getDefaultNumberOfAgents())},
        {"num_events", run_output::text(num_events)},
        {"sum_of_loss", run_output::text(sum_of_loss)},
        {"sum_of_costs", run_output::text(sum_of_costs)},
        {"preprocess_runtime_seconds", run_output::text(preprocess_seconds)},
        {"search_runtime_seconds", run_output::text(search_seconds)}};
    if (values["screen"].as<int>() > 0)
        run_output::print_fields(fields);
    if (values.count("output"))
        run_output::append_csv_row(values["output"].as<std::string>(), fields);
    if (values.count("savePaths"))
        run_output::save_solution(values["savePaths"].as<std::string>(), locations, goal_times);
    if (solver)
        solver->clearSearchEngines();
    return 0;
}
