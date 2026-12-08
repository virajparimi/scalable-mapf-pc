#include "pibt_pc/PIBTPC.h"
#include "common/RunOutput.h"

#include <boost/program_options.hpp>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char** argv)
{
    namespace po = boost::program_options;
    po::options_description description("PIBT-PC options");
    description.add_options()
        ("help,h", "show this help")
        ("map,m", po::value<std::string>()->required(), "map file")
        ("agents,a", po::value<std::string>()->required(), "instance file")
        ("agentNum,k", po::value<int>()->required(), "number of agents")
        ("output,o", po::value<std::string>(), "append a result row to this CSV file")
        ("savePaths", po::value<std::string>(), "write the solution to this file")
        ("screen,s", po::value<bool>()->default_value(true), "print the result (0 or 1)")
        ("seed", po::value<uint64_t>()->default_value(1), "random seed")
        ("timeLimit,t", po::value<double>()->default_value(-1.0),
            "search time limit in seconds (-1 for none)")
        ("maxSteps", po::value<int>()->default_value(-1),
            "step limit (-1 for max(100, 8 * makespan lower bound + 50))");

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

        pibt_pc::Options options;
        options.max_steps = values["maxSteps"].as<int>();
        options.time_limit_seconds = values["timeLimit"].as<double>();
        options.search_seed = values["seed"].as<uint64_t>();
        if (options.max_steps < -1)
            throw std::runtime_error("maxSteps must be -1 or nonnegative");
        if (!std::isfinite(options.time_limit_seconds) ||
            options.time_limit_seconds < -1.0)
            throw std::runtime_error("timeLimit must be -1 or nonnegative");

        const Instance instance(values["map"].as<std::string>(),
            values["agents"].as<std::string>(), values["agentNum"].as<int>());
        const auto preprocess_start = run_output::Clock::now();
        const common::PreprocessResult preprocess = common::preprocess_instance(instance);
        const double preprocess_seconds = run_output::seconds_since(preprocess_start);
        const pibt_pc::Result result = pibt_pc::Solver(instance, options).solve(preprocess);

        const run_output::Fields fields = {
            {"solver", "PIBT-PC"},
            {"success", run_output::text(result.success)},
            {"failure_kind", pibt_pc::to_string(result.failure_kind)},
            {"message", result.message},
            {"num_agents", run_output::text(instance.getNumAgents())},
            {"num_events", run_output::text(preprocess.event_graph.num_events())},
            {"sum_of_loss", run_output::text(result.sum_of_loss)},
            {"sum_of_costs", run_output::text(result.sum_of_costs)},
            {"preprocess_runtime_seconds", run_output::text(preprocess_seconds)},
            {"search_runtime_seconds", run_output::text(result.search_runtime_seconds)}};
        if (values["screen"].as<bool>())
            run_output::print_fields(fields);
        if (values.count("output"))
            run_output::append_csv_row(values["output"].as<std::string>(), fields);
        if (values.count("savePaths"))
        {
            run_output::save_solution(values["savePaths"].as<std::string>(),
                result.paths, preprocess.event_graph.per_agent(result.completion_time));
        }
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "PIBT-PC error: " << error.what() << std::endl;
        return 1;
    }
}
