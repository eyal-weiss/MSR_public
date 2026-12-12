# C++ test programs used by the Python verification tests in tests/verification/.
# They are built on demand by tests/utilities/utils.py; compile_cpp.sh does not build them.

# Forward kinematics test (standalone, no GTest required)
add_executable(forward_kinematics_test forward_kinematics_test.cpp)
target_link_libraries(forward_kinematics_test msr_cpp)
target_include_directories(forward_kinematics_test PRIVATE ${CMAKE_SOURCE_DIR}/include)

# Frusta vertices test (standalone, no GTest required)
add_executable(frusta_vertices_test frusta_vertices_test.cpp)
target_link_libraries(frusta_vertices_test msr_cpp)
target_include_directories(frusta_vertices_test PRIVATE ${CMAKE_SOURCE_DIR}/include)
