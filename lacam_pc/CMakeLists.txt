find_package(Boost 1.49.0 REQUIRED COMPONENTS program_options)

set(LACAM_PC_CORE_SOURCES
  src/lacam_pc/State.cpp
  src/lacam_pc/Transition.cpp
  src/lacam_pc/SpatialPIBT.cpp
  src/lacam_pc/Successors.cpp
  src/lacam_pc/LaCAMPC.cpp
  src/lacam_pc/LossBounds.cpp
  src/lacam_pc/LaCAMStarPC.cpp
)

add_library(lacam_pc_core STATIC ${LACAM_PC_CORE_SOURCES})
target_include_directories(lacam_pc_core
  PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/inc"
)
target_link_libraries(lacam_pc_core PUBLIC mapf_pc_common)
target_compile_options(lacam_pc_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(lacam_pc src/main.cpp)
target_link_libraries(lacam_pc PRIVATE lacam_pc_core Boost::program_options)
target_compile_options(lacam_pc PRIVATE -Wall -Wextra -Wpedantic)

add_executable(lacam_star_pc src/star_main.cpp)
target_link_libraries(lacam_star_pc PRIVATE lacam_pc_core Boost::program_options)
target_compile_options(lacam_star_pc PRIVATE -Wall -Wextra -Wpedantic)
