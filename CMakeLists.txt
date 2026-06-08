cmake_minimum_required(VERSION 3.16)

project(AutonomousPathPlanner LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenCV REQUIRED)

add_executable(autonomous_planner
    src/main.cpp
    src/map/GridMap.cpp
    src/planner/AStar.cpp
    src/planner/DWA.cpp
    src/planner/PathSmoother.cpp
    src/planner/PurePursuit.cpp
    src/vehicle/Vehicle.cpp
    src/obstacle/Obstacle.cpp
    src/perception/VideoPerception.cpp
    src/simulation/SimulationConfig.cpp
    src/visualization/Viewer.cpp
)

target_include_directories(autonomous_planner PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(autonomous_planner PRIVATE ${OpenCV_LIBS})
