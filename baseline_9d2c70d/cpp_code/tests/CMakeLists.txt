# Tests CMakeLists.txt

# Obstacle cache test (standalone, no GTest required)
add_executable(test_obstacle_cache test_obstacle_cache.cpp)
target_link_libraries(test_obstacle_cache msr_cpp)
target_include_directories(test_obstacle_cache PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Collision performance test (standalone, no GTest required)
add_executable(test_collision_performance test_collision_performance.cpp)
target_link_libraries(test_collision_performance msr_cpp)
target_include_directories(test_collision_performance PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Collision comparison test (standalone, no GTest required)
add_executable(test_collision_comparison test_collision_comparison.cpp)
target_link_libraries(test_collision_comparison msr_cpp)
target_include_directories(test_collision_comparison PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Edge collision test (standalone, no GTest required)
add_executable(edge_collision_test edge_collision_test.cpp)
target_link_libraries(edge_collision_test msr_cpp)
target_include_directories(edge_collision_test PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Forward kinematics test (standalone, no GTest required)
add_executable(forward_kinematics_test forward_kinematics_test.cpp)
target_link_libraries(forward_kinematics_test msr_cpp)
target_include_directories(forward_kinematics_test PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Frusta vertices test (standalone, no GTest required)
add_executable(frusta_vertices_test frusta_vertices_test.cpp)
target_link_libraries(frusta_vertices_test msr_cpp)
target_include_directories(frusta_vertices_test PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Collision test (standalone, no GTest required)
add_executable(collision_test collision_test.cpp)
target_link_libraries(collision_test msr_cpp)
target_include_directories(collision_test PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Cache verification test (standalone, no GTest required)
add_executable(cache_verification_test cache_verification_test.cpp)
target_link_libraries(cache_verification_test msr_cpp)
target_include_directories(cache_verification_test PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Actions forward kinematics test (standalone, no GTest required)
add_executable(actions_forward_kinematics_test actions_forward_kinematics_test.cpp)
target_link_libraries(actions_forward_kinematics_test msr_cpp)
target_include_directories(actions_forward_kinematics_test PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Actions configuration test (standalone, no GTest required)
add_executable(actions_config_test actions_config_test.cpp)
target_link_libraries(actions_config_test msr_cpp)
target_include_directories(actions_config_test PRIVATE ${CMAKE_SOURCE_DIR}/include)

# A* comparison test (standalone, no GTest required)
add_executable(astar_comparison_test astar_comparison_test.cpp)
target_link_libraries(astar_comparison_test msr_cpp)
target_include_directories(astar_comparison_test PRIVATE ${CMAKE_SOURCE_DIR}/include)

# FK comparison test (standalone, no GTest required)
add_executable(fk_comparison_test fk_comparison_test.cpp)
target_link_libraries(fk_comparison_test msr_cpp)
target_include_directories(fk_comparison_test PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Path test (standalone, no GTest required)
add_executable(path_test path_test.cpp)
target_link_libraries(path_test msr_cpp)
target_include_directories(path_test PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Roadmap test (standalone, no GTest required)
add_executable(test_roadmap test_roadmap.cpp)
target_link_libraries(test_roadmap msr_cpp)
target_include_directories(test_roadmap PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Obstacle test (standalone, no GTest required)
add_executable(test_obstacle test_obstacle.cpp)
target_link_libraries(test_obstacle msr_cpp)
target_include_directories(test_obstacle PRIVATE ${CMAKE_SOURCE_DIR}/include)

find_package(GTest QUIET)

if(GTest_FOUND)
    # Unit tests (commented out until test files are created)
    # add_executable(test_data_structures test_data_structures.cpp)
    # target_link_libraries(test_data_structures msr_cpp GTest::gtest GTest::gtest_main)
    # add_test(NAME DataStructuresTest COMMAND test_data_structures)

    # add_executable(test_msr_robot test_msr_robot.cpp)
    # target_link_libraries(test_msr_robot msr_cpp GTest::gtest GTest::gtest_main)
    # add_test(NAME MSRRobotTest COMMAND test_msr_robot)

    # add_executable(test_astar test_astar.cpp)
    # target_link_libraries(test_astar msr_cpp GTest::gtest GTest::gtest_main)
    # add_test(NAME AStarTest COMMAND test_astar)

    # add_executable(test_collision_detection test_collision_detection.cpp)
    # target_link_libraries(test_collision_detection msr_cpp GTest::gtest GTest::gtest_main)
    # add_test(NAME CollisionDetectionTest COMMAND test_collision_detection)

    message(STATUS "GTest found but tests are not yet implemented.")
else()
    message(WARNING "GTest not found. Tests will not be built.")
endif()