#include "obstacle.hpp"
#include "collision_detection.hpp"
#include <iostream>
#include <cassert>

int main() {
    std::cout << "Testing Obstacle class...\n";

    // Test 1: Create a polygon obstacle
    std::vector<std::array<double, 2>> vertices = {
        {0.0, 0.0},
        {10.0, 0.0},
        {10.0, 10.0},
        {0.0, 10.0}
    };

    Obstacle poly_obstacle(vertices, Obstacle::Type::POLYGON);
    std::cout << "✓ Created polygon obstacle with " << poly_obstacle.getVertexCount() << " vertices\n";
    assert(poly_obstacle.getVertexCount() == 4);
    assert(poly_obstacle.getType() == Obstacle::Type::POLYGON);
    assert(poly_obstacle.getTypeString() == "Polygon");
    assert(poly_obstacle.isValid());

    // Test 2: Get bounds
    auto bounds = poly_obstacle.getBounds();
    std::cout << "✓ Bounds: [" << bounds[0] << ", " << bounds[1] << ", "
              << bounds[2] << ", " << bounds[3] << "]\n";
    assert(bounds[0] == 0.0);
    assert(bounds[1] == 0.0);
    assert(bounds[2] == 10.0);
    assert(bounds[3] == 10.0);

    // Test 3: Get centroid
    auto centroid = poly_obstacle.getCentroid();
    std::cout << "✓ Centroid: [" << centroid[0] << ", " << centroid[1] << "]\n";
    assert(centroid[0] == 5.0);
    assert(centroid[1] == 5.0);

    // Test 4: Buffer the obstacle
    Obstacle buffered = poly_obstacle.buffer(2.0);
    std::cout << "✓ Created buffered obstacle with " << buffered.getVertexCount() << " vertices\n";
    assert(buffered.getVertexCount() == 4);

    // Test 5: Get scaled vertices
    auto scaled = poly_obstacle.getScaledVertices(2.0);
    std::cout << "✓ Scaled vertices (2x): " << scaled.size() << " vertices\n";
    assert(scaled.size() == 4);
    assert(scaled[0][0] == 0.0);
    assert(scaled[1][0] == 20.0);

    // Test 6: Create a circle obstacle
    std::array<double, 2> center = {50.0, 50.0};
    double radius = 10.0;
    Obstacle circle_obstacle = Obstacle::createCircle(center, radius, 16);
    std::cout << "✓ Created circle obstacle with " << circle_obstacle.getVertexCount() << " vertices\n";
    assert(circle_obstacle.getVertexCount() == 16);
    assert(circle_obstacle.getType() == Obstacle::Type::CIRCLE);
    assert(circle_obstacle.getTypeString() == "Circle");
    assert(circle_obstacle.isValid());

    // Test 7: Circle bounds should approximate the circle
    auto circle_bounds = circle_obstacle.getBounds();
    std::cout << "✓ Circle bounds: [" << circle_bounds[0] << ", " << circle_bounds[1] << ", "
              << circle_bounds[2] << ", " << circle_bounds[3] << "]\n";
    // Bounds should be approximately [40, 40, 60, 60] but will vary based on polygon approximation
    assert(circle_bounds[0] < 41.0 && circle_bounds[0] > 39.0);
    assert(circle_bounds[2] < 61.0 && circle_bounds[2] > 59.0);

    // Test 8: Test buffered bounds
    auto buffered_bounds = poly_obstacle.getBufferedBounds(5.0);
    std::cout << "✓ Buffered bounds: [" << buffered_bounds[0] << ", " << buffered_bounds[1] << ", "
              << buffered_bounds[2] << ", " << buffered_bounds[3] << "]\n";

    // Test 9: Test ObstacleList
    ObstacleList obstacle_list;
    obstacle_list.push_back(poly_obstacle);
    obstacle_list.push_back(circle_obstacle);
    std::cout << "✓ Created ObstacleList with " << obstacle_list.size() << " obstacles\n";
    assert(obstacle_list.size() == 2);

    std::cout << "\n✅ All Obstacle class tests passed!\n";
    return 0;
}
