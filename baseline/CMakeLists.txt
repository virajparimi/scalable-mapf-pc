find_package(Boost 1.49.0 REQUIRED COMPONENTS program_options)

set(BASELINE_CORE_SOURCES
  src/FinalGoalValidation.cpp
  src/cbs/CBS.cpp
  src/cbs/CBSHeuristic.cpp
  src/cbs/CBSNode.cpp
  src/cbs/CGHeuristic.cpp
  src/cbs/Conflict.cpp
  src/cbs/ConstraintPropagation.cpp
  src/cbs/ConstraintTable.cpp
  src/cbs/CorridorReasoning.cpp
  src/cbs/DGHeuristic.cpp
  src/cbs/ILPforWMVC.cpp
  src/cbs/IncrementalPairwiseMutexPropagation.cpp
  src/cbs/Instance.cpp
  src/cbs/LossSpaceTimeAStar.cpp
  src/cbs/MDD.cpp
  src/cbs/MutexReasoning.cpp
  src/cbs/PBS.cpp
  src/cbs/RectangleReasoning.cpp
  src/cbs/ReservationTable.cpp
  src/cbs/STPHelper.cpp
  src/cbs/SingleAgentSolver.cpp
  src/cbs/SpaceTimeAStar.cpp
  src/cbs/WDGHeuristic.cpp
  src/cbs/common.cpp
  src/stp/TemporalGraph.cpp
)

add_library(mapf_pc_loss_baseline STATIC ${BASELINE_CORE_SOURCES})
target_include_directories(mapf_pc_loss_baseline
  PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/inc"
    ${Boost_INCLUDE_DIRS}
)
target_compile_options(mapf_pc_loss_baseline PRIVATE -Wall)

add_executable(cbs_pc src/cbs_main.cpp)
target_link_libraries(cbs_pc PRIVATE mapf_pc_loss_baseline Boost::program_options)
target_include_directories(cbs_pc PRIVATE "${CMAKE_SOURCE_DIR}/common/inc")
target_compile_options(cbs_pc PRIVATE -Wall)

add_executable(pbs_pc src/pbs_main.cpp)
target_link_libraries(pbs_pc PRIVATE mapf_pc_loss_baseline Boost::program_options)
target_include_directories(pbs_pc PRIVATE "${CMAKE_SOURCE_DIR}/common/inc")
target_compile_options(pbs_pc PRIVATE -Wall)
