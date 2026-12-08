find_package(Boost 1.49.0 REQUIRED COMPONENTS program_options)
add_compile_options(-Wall -Wextra -Wpedantic)

add_library(pibt_pc_core STATIC
  src/pibt_pc/Priority.cpp
  src/pibt_pc/SpatialPIBT.cpp
  src/pibt_pc/PIBTPC.cpp
)
target_include_directories(pibt_pc_core PUBLIC inc)
target_link_libraries(pibt_pc_core PUBLIC mapf_pc_common)

add_executable(pibt_pc src/main.cpp)
target_link_libraries(pibt_pc PRIVATE pibt_pc_core Boost::program_options)
