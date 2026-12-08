#pragma once

#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace run_output
{

using Clock = std::chrono::steady_clock;
using Fields = std::vector<std::pair<std::string, std::string>>;

inline double seconds_since(Clock::time_point start)
{
    return std::chrono::duration<double>(Clock::now() - start).count();
}

template <typename T>
std::string text(const T& value)
{
    std::ostringstream out;
    out << std::boolalpha << value;
    return out.str();
}

inline void print_fields(const Fields& fields)
{
    for (const auto& field : fields)
        std::cout << field.first << ": " << field.second << std::endl;
}

inline std::string csv_escape(const std::string& value)
{
    if (value.find_first_of(",\"\n\r") == std::string::npos)
        return value;
    std::string escaped = "\"";
    for (char ch : value)
        escaped += ch == '"' ? "\"\"" : std::string(1, ch);
    return escaped + "\"";
}

inline void append_csv_row(const std::string& path, const Fields& fields)
{
    const bool new_file = std::ifstream(path, std::ios::ate).tellg() <= 0;
    std::ofstream output(path, std::ios::app);
    if (!output)
        throw std::runtime_error("cannot open output CSV: " + path);
    for (std::size_t i = 0; new_file && i < fields.size(); ++i)
        output << (i > 0 ? "," : "") << fields[i].first;
    if (new_file)
        output << "\n";
    for (std::size_t i = 0; i < fields.size(); ++i)
        output << (i > 0 ? "," : "") << csv_escape(fields[i].second);
    output << "\n";
}

// goal_times[agent][goal] is the step at which that goal completes.
inline void save_solution(
    const std::string& path,
    const std::vector<std::vector<int>>& paths,
    const std::vector<std::vector<int>>& goal_times)
{
    std::ofstream output(path);
    if (!output)
        throw std::runtime_error("cannot open solution output: " + path);
    output << "paths:\n";
    for (int agent = 0; agent < static_cast<int>(paths.size()); ++agent)
    {
        output << "agent " << agent << ":";
        for (int vertex : paths[agent])
            output << " " << vertex;
        output << "\n";
    }
    output << "completion_times:\n";
    for (int agent = 0; agent < static_cast<int>(goal_times.size()); ++agent)
    {
        for (int goal = 0; goal < static_cast<int>(goal_times[agent].size()); ++goal)
            output << "event (" << agent << "," << goal << "): " << goal_times[agent][goal] << "\n";
    }
}

} // namespace run_output
