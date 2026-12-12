#include "collision_detection.hpp"
#include "msr_kinematic_model.hpp"
#include "motion_planner.hpp"
#include <iostream>
#include <chrono>
#include <vector>

int main() {
    // Initialize MSR model
    MSR_Kinematic_Model::initialize(
        {0.0, 0.0, 0.0},  // base position
        5,                 // 5 links
        0.174533,         // bent angle
        15.0,             // ldyn
        25.0,             // lstat
        10.0,             // rmax
        5.0,              // rmin
        {1.0, 0.0, 0.0},  // base orientation
        1.0               // scale
    );
    
    // Create simple obstacles
    std::vector<Obstacle> obstacles;
    obstacles.push_back(Obstacle({{50.0, 50.0}, {60.0, 50.0}, {60.0, 60.0}, {50.0, 60.0}}));
    obstacles.push_back(Obstacle({{100.0, 100.0}, {110.0, 100.0}, {110.0, 110.0}, {100.0, 110.0}}));
    obstacles.push_back(Obstacle({{150.0, 150.0}, {160.0, 150.0}, {160.0, 160.0}, {150.0, 160.0}}));
    
    std::array<double, 4> borders = {-100.0, 300.0, -100.0, 300.0};
    double clearance = 2.0;
    
    std::cout << "Creating collision detector..." << std::endl;
    auto start = std::chrono::high_resolution_clock::now();
    MSRCollisionDetection collision_detector(obstacles, borders, clearance);
    auto end = std::chrono::high_resolution_clock::now();
    auto init_duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    std::cout << "Initialization time: " << init_duration << " μs" << std::endl;
    
    // Create a test state
    MotionPlannerConfig config;
    config.number_of_links = 5;
    config.base_position = {0.0, 0.0, 0.0};
    config.base_orientation = {1.0, 0.0, 0.0};
    config.bent_link_angle_rad = 0.174533;
    config.l_dyn = 15.0;
    config.l_stat = 25.0;
    config.r_max = 10.0;
    config.r_min = 5.0;
    config.scale = 1.0;
    
    MSR_Kinematic_Model state(config);
    
    // Extend all links
    for (auto& link : state.links) {
        link.extend();
    }
    state.forward_kinematics();
    
    std::cout << "\nTesting state collision detection..." << std::endl;
    
    // First call
    start = std::chrono::high_resolution_clock::now();
    bool collision1 = collision_detector.is_state_in_collision(state);
    end = std::chrono::high_resolution_clock::now();
    auto duration1 = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    std::cout << "First collision check: " << duration1 << " μs (collision=" << collision1 << ")" << std::endl;
    
    // Second call (should use cache)
    start = std::chrono::high_resolution_clock::now();
    bool collision2 = collision_detector.is_state_in_collision(state);
    end = std::chrono::high_resolution_clock::now();
    auto duration2 = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    std::cout << "Second collision check: " << duration2 << " μs (should be cached)" << std::endl;
    
    // Test with a different state
    for (auto& link : state.links) {
        link.contract();
    }
    state.forward_kinematics();
    
    start = std::chrono::high_resolution_clock::now();
    bool collision3 = collision_detector.is_state_in_collision(state);
    end = std::chrono::high_resolution_clock::now();
    auto duration3 = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    std::cout << "Third collision check (different state): " << duration3 << " μs (collision=" << collision3 << ")" << std::endl;
    
    // Test many collision checks to see average performance
    int num_tests = 1000;
    std::cout << "\nRunning " << num_tests << " collision checks..." << std::endl;
    
    start = std::chrono::high_resolution_clock::now();
    for (int i = 0; i < num_tests; ++i) {
        // Vary the state slightly
        if (i % 2 == 0) {
            state.links[0].extend();
        } else {
            state.links[0].contract();
        }
        state.forward_kinematics();
        collision_detector.is_state_in_collision(state);
    }
    end = std::chrono::high_resolution_clock::now();
    auto total_duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    double avg_duration = total_duration / (double)num_tests;
    
    std::cout << "Total time: " << total_duration << " μs" << std::endl;
    std::cout << "Average per check: " << avg_duration << " μs" << std::endl;
    
    // Print cache stats
    auto stats = collision_detector.get_cache_stats();
    std::cout << "\n=== Cache Statistics ===" << std::endl;
    std::cout << "State hits: " << stats.state_hits << std::endl;
    std::cout << "State misses: " << stats.state_misses << std::endl;
    std::cout << "Edge hits: " << stats.edge_hits << std::endl;
    std::cout << "Edge misses: " << stats.edge_misses << std::endl;
    
    double hit_rate = 0.0;
    if (stats.state_hits + stats.state_misses > 0) {
        hit_rate = 100.0 * stats.state_hits / (stats.state_hits + stats.state_misses);
    }
    std::cout << "State cache hit rate: " << hit_rate << "%" << std::endl;
    
    return 0;
}
