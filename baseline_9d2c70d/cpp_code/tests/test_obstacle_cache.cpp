#include "obstacle.hpp"
#include "collision_detection.hpp"
#include <iostream>
#include <chrono>

int main() {
    // Create a test obstacle
    std::vector<std::array<double, 2>> vertices = {
        {0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}, {0.0, 10.0}
    };
    Obstacle obs(vertices);
    
    double clearance = 0.5;
    double radius1 = 5.0;
    double radius2 = 10.0;
    
    std::cout << "Testing obstacle buffering cache..." << std::endl;
    
    // First call - should compute
    auto start = std::chrono::high_resolution_clock::now();
    auto buffered1 = obs.getBufferedVertices(clearance);
    auto end = std::chrono::high_resolution_clock::now();
    auto duration1 = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    std::cout << "First call (clearance=" << clearance << "): " << duration1 << " μs" << std::endl;
    
    // Second call with same radius - should use cache
    start = std::chrono::high_resolution_clock::now();
    auto buffered2 = obs.getBufferedVertices(clearance);
    end = std::chrono::high_resolution_clock::now();
    auto duration2 = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    std::cout << "Second call (clearance=" << clearance << "): " << duration2 << " μs (should be much faster)" << std::endl;
    
    // Third call with different radius - should compute
    start = std::chrono::high_resolution_clock::now();
    auto buffered3 = obs.getBufferedVertices(radius1);
    end = std::chrono::high_resolution_clock::now();
    auto duration3 = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    std::cout << "Third call (radius=" << radius1 << "): " << duration3 << " μs" << std::endl;
    
    // Fourth call with same radius as third - should use cache
    start = std::chrono::high_resolution_clock::now();
    auto buffered4 = obs.getBufferedVertices(radius1);
    end = std::chrono::high_resolution_clock::now();
    auto duration4 = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    std::cout << "Fourth call (radius=" << radius1 << "): " << duration4 << " μs (should be much faster)" << std::endl;
    
    // Test with scaled obstacle (mimicking ObstacleGrid behavior)
    std::cout << "\nTesting scaled obstacle caching..." << std::endl;
    
    std::vector<std::array<double, 2>> scaled_verts;
    for (const auto& v : buffered1) {
        scaled_verts.push_back({v[0] * 10.0, v[1] * 10.0});
    }
    Obstacle scaled_obs(scaled_verts);
    
    // Pre-populate cache
    start = std::chrono::high_resolution_clock::now();
    scaled_obs.getBufferedVertices(radius1);
    scaled_obs.getBufferedVertices(radius2);
    end = std::chrono::high_resolution_clock::now();
    auto pre_pop_duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    std::cout << "Pre-populating cache: " << pre_pop_duration << " μs" << std::endl;
    
    // Use cached values
    start = std::chrono::high_resolution_clock::now();
    auto cached1 = scaled_obs.getBufferedVertices(radius1);
    auto cached2 = scaled_obs.getBufferedVertices(radius2);
    end = std::chrono::high_resolution_clock::now();
    auto cached_duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    std::cout << "Using cached values: " << cached_duration << " μs (should be much faster)" << std::endl;
    
    // Test cache survival after copy
    std::cout << "\nTesting cache survival after copy..." << std::endl;
    Obstacle copied_obs = scaled_obs;
    
    start = std::chrono::high_resolution_clock::now();
    auto copied_cached1 = copied_obs.getBufferedVertices(radius1);
    auto copied_cached2 = copied_obs.getBufferedVertices(radius2);
    end = std::chrono::high_resolution_clock::now();
    auto copied_cached_duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    std::cout << "After copy: " << copied_cached_duration << " μs" << std::endl;
    
    // Test cache survival after push_back
    std::cout << "\nTesting cache survival after vector push_back..." << std::endl;
    std::vector<Obstacle> obstacle_vec;
    obstacle_vec.push_back(scaled_obs);
    
    start = std::chrono::high_resolution_clock::now();
    auto vec_cached1 = obstacle_vec[0].getBufferedVertices(radius1);
    auto vec_cached2 = obstacle_vec[0].getBufferedVertices(radius2);
    end = std::chrono::high_resolution_clock::now();
    auto vec_cached_duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();
    std::cout << "After push_back: " << vec_cached_duration << " μs" << std::endl;
    
    std::cout << "\n=== Summary ===" << std::endl;
    std::cout << "Speedup (cached vs uncached): ~" << (duration1 / (double)duration2) << "x" << std::endl;
    
    if (duration2 > duration1 * 0.1) {
        std::cout << "WARNING: Cache doesn't seem to be working properly!" << std::endl;
        return 1;
    }
    
    std::cout << "Cache is working correctly!" << std::endl;
    return 0;
}
