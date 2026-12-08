find_package(Boost 1.49.0 REQUIRED COMPONENTS program_options)
add_compile_options(-Wall -Wextra -Wpedantic)

add_library(mapf_pc_common STATIC
  src/Instance.cpp
  src/EventGraph.cpp
  src/ExactDistanceTable.cpp
  src/Preprocess.cpp
  src/RuntimeState.cpp
  src/Donation.cpp
  src/SolutionChecker.cpp
)
target_include_directories(mapf_pc_common PUBLIC inc)

add_executable(mapf_pc_checker src/checker_main.cpp)
target_link_libraries(mapf_pc_checker PRIVATE mapf_pc_common Boost::program_options)
