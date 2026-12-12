# Examples CMakeLists.txt

# Main executable from src/main.cpp
add_executable(msr_main ../src/main.cpp)
find_package(Threads REQUIRED)
target_link_libraries(msr_main msr_cpp Threads::Threads)

# Simple A* example


# MSR A* example with full robot kinematics (commented out - file deleted)
# add_executable(msr_astar_example msr_astar_example.cpp)
# target_link_libraries(msr_astar_example msr_cpp)

# JSON-based motion planner example (commented out - file deleted)
# add_executable(json_planner_example json_planner_example.cpp)
# target_link_libraries(json_planner_example msr_cpp)

# Robot kinematics example (TODO: Implement when robot classes are created)
# add_executable(robot_kinematics_example robot_kinematics_example.cpp)
# target_link_libraries(robot_kinematics_example msr_cpp)

# Collision detection example (TODO: Implement when collision detection is created)
# add_executable(collision_detection_example collision_detection_example.cpp)
# target_link_libraries(collision_detection_example msr_cpp)