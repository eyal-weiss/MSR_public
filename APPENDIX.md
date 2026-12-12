# Technical Appendix

This document supplements the paper with implementation details, parameter values, and algorithm descriptions. All values listed here match those used in the experiments.

---

## A. Robot Geometry Parameters

All experiments use the following physical parameters for each frustum link:

| Parameter | Symbol | Value | Description |
|-----------|--------|-------|-------------|
| Static length | l_s | 35 | Non-deformable portion |
| Dynamic length | l_d | 15 | Deformable portion |
| Outer radius | r_out | 10 | Outer frustum radius |
| Inner radius | r_in | 8 | Inner frustum radius |
| Bending angle | Theta | 0.21 rad | From frustum geometry |

Derived quantities:
- Extended link length: l_E = l_s + l_d = 50
- Contracted link length: l_C = l_s - l_d = 20
- Dynamic side-length: h_d = sqrt((r_out - r_in)^2 + l_d^2) ≈ 15.13

All lengths are in dimensionless units consistent with the simulator coordinate system.

## B. Initial Configuration

All experiments start from the same initial configuration:
- Base position: (0, 0, 0)
- Base orientation: (1, 0, 0) (pointing in the +x direction)
- All links contracted (C)
- Actuator at link 0 (base)
- Actuator oriented right

## C. Goal Specification

| Parameter | Symbol | Value | Description |
|-----------|--------|-------|-------------|
| Position tolerance | epsilon_p | 25–26 | End-effector Euclidean distance |
| Orientation tolerance | epsilon_theta | 0.3 rad | End-effector angular tolerance |

Goal positions are scenario-specific; see the JSON scenario files.

## D. Visibility Graph Heuristic

Obstacle inflation radius: 2 * r_out + clearance = 2 * 10 + 1 = 21. This ensures the shortest path on the visibility graph accounts for the robot's physical cross-section. The inflation uses the outer radius (worst-case width) of the frustum links. Environment clearance is 1 (minimum distance from obstacles for collision-free paths).

## E. Hierarchical Planner Parameters

**Waypoint generation.** Laplacian smoothing weight alpha = 0.5, smoothing iterations: 3. For each visibility-graph vertex on an obstacle, a ray is cast outward from the obstacle centroid through the vertex. The waypoint is placed at half the distance to the next obstacle or workspace boundary along that ray.

**Segment planning.** Intermediate waypoint tolerance: 2 * epsilon_p (relaxed relative to the final goal tolerance). Per-segment timeout: 15 s.

**Adaptive backtracking.** Maximum backtracking attempts: dynamic, equal to the current segment index (segment 0 cannot backtrack; segment i can backtrack up to i times). Failed waypoints are redistributed evenly along the straight line from the anchor position to the next target waypoint. If a redistributed waypoint falls inside an obstacle, it is pushed outward along the ray from the obstacle centroid until sufficient clearance is achieved.

## F. A\* Search Details

**Tie-breaking strategy.** The A\* open list uses a three-level tie-breaking scheme:
1. Lowest f-value (f = g + w * h)
2. Lowest action enum value (C=0, E=1, B=2, O=3, MF=4, MB=5), preferring state-changing actions over movement
3. FIFO insertion order (earlier-generated nodes are expanded first)

**Resource limits.** Maximum node expansions: 10,000,000. Maximum memory: 25 GB. Maximum runtime: 300 s.

## G. Collision Detection Details

**Link polygon construction.** Each link is approximated as a convex polygon for SAT collision checking:
- Contracted links (C): 4-vertex rectangle defined by the inner and outer radii at the link's start and end positions.
- Extended links (E): 6-vertex polygon capturing the trapezoidal frustum shape with both the static and dynamic portions.
- Bent links (B_R, B_L): 4-vertex polygon similar to contracted, rotated by the bending angle Theta.

Vertex positions are computed from the forward kinematics chain using the link's position, orientation, and the radii r_out and r_in.

**Spatial hashing (obstacle grid).** Grid cell size equals the collision detection radius (r_out). This provides O(1) early rejection for links far from any obstacle, avoiding unnecessary SAT checks. An AABB overlap test is applied before the full SAT check.

**Lazy collision detection.** When enabled, successor nodes are added to the open list without collision checking. Collision is only evaluated when a node is popped for expansion. This avoids expensive SAT checks on nodes that are never expanded, with increasing benefit for longer robots (more links = more per-node SAT checks).

## H. Discrete RRT Planner (Sampling-Based Baseline)

The paper describes the discrete RRT planner at a high level. This section provides the full algorithmic details.

### H.1. Motivation

Standard RRT operates in continuous configuration spaces by sampling a random configuration, finding the nearest tree node, and "steering" toward the sample. The MSR's configuration space is discrete (each of N links has 4 states, the actuator occupies one of N links, and has 2 orientations), so continuous steering is not applicable. We adapt RRT using an action-space extension strategy (kinodynamic RRT style).

### H.2. Algorithm

```
DISCRETE-RRT(start_state, goal_test, successors, edge_eval, workspace_bounds):
    tree ← {Node(start_state)}
    tips ← {tip_position(start_state)}

    for iteration = 1 to max_iterations:
        // Sample target
        if random() < goal_bias:
            target ← goal_position          // bias toward goal
        else:
            target ← uniform_random(workspace_bounds)  // explore

        // Find nearest tree node by 2D tip distance
        nearest ← argmin_{n in tree} ||tip(n) - target||^2

        // Greedy extension (up to extend_steps actions)
        current ← nearest
        for step = 1 to extend_steps:
            candidates ← []
            for (action, new_state, cost) in successors(current):
                child ← Node(new_state, parent=current, action, cost)
                if not edge_eval(child, current):   // collision check
                    continue
                candidates.append(child, tip(new_state), ||tip(new_state) - target||^2)

            if candidates is empty:
                break   // all actions collide

            sort candidates by distance to target
            best ← candidates[0]

            if best.distance >= ||tip(current) - target||^2:
                // No improvement; with probability random_action_prob, take random action
                if random() < random_action_prob:
                    best ← random_choice(candidates)
                else:
                    break   // stuck, stop extending

            add best to tree
            if goal_test(best):
                return reconstruct_path(best)

            current ← best

    return FAILURE
```

### H.3. Key Design Decisions

**Workspace distance metric.** Nearest-neighbor queries use Euclidean distance between 2D tip (end-effector) positions, not configuration-space distance. This is because the goal is defined in workspace coordinates (tip position + orientation), and the discrete configuration space has no natural continuous metric. The tip position provides a meaningful proxy for progress.

**Greedy extension with random escape.** At each step within an extension, the planner selects the collision-free action that most reduces the squared distance from the tip to the sampled target. If no action improves the distance (local minimum), a random collision-free action is taken with probability `random_action_prob` (default: 0.25). This prevents the tree from getting permanently stuck at local minima while still maintaining mostly greedy progress.

**Goal biasing.** With probability `goal_bias` (default: 0.20), the sampled target is set to the actual goal position rather than a random workspace point. This directs the tree growth toward the goal.

**Multi-step extension.** Each sample-extend cycle takes up to `extend_steps` (default: 15) greedy actions, not just one. This amortizes the cost of nearest-neighbor queries and allows the tree to make meaningful progress per iteration.

**Action filtering.** The same `BuildingBlocks_MSR.successors()` function used by A\* generates candidate actions. This includes the MSR-specific action filtering rules (no consecutive E/O, no MF↔MB, Contract action filtered out). The same `edge_evaluation()` function performs collision detection. This ensures the RRT planner operates under exactly the same action and collision constraints as the A\* planner.

### H.4. Benchmark Parameters

The following parameters were used in the RRT benchmark experiments:

| Parameter | Value |
|-----------|-------|
| max_iterations | 200,000 |
| extend_steps | 15 |
| goal_bias | 0.20 |
| random_action_prob | 0.25 |
| seed | 42 |
| timeout | 300 s |

### H.5. Why RRT Struggles on the MSR Problem

The MSR's discrete action space has a constant branching factor of 6 primitive actions (Bend, Extend, Contract, Orient, MoveForward, MoveBackward), but only a subset produce meaningful workspace displacement. Most actions change the robot's shape without moving the tip. This means:

1. **Low workspace coverage per node.** Unlike continuous-space RRT where each extension makes guaranteed progress toward the sample, many MSR actions produce zero or negligible tip displacement (e.g., bending or orienting a link far from the tip). The greedy heuristic mitigates this but cannot eliminate it.

2. **No continuous steering.** In standard RRT, the steer function produces a new configuration that is geometrically closer to the target. In the MSR domain, the closest achievable successor may still be far from the target in workspace, and the planner must execute long action sequences to cover moderate workspace distances.

3. **Exponential state space with no metric structure.** The configuration space (4^N * N * 2 states) is enormous but discrete, with no natural distance metric. Nearest-neighbor in workspace is a poor proxy for "closeness" in the action graph — two configurations with similar tip positions may require completely different action sequences.

These factors explain why RRT succeeds only on easy instances (short robots, nearby goals) where the search tree does not need to grow large, and fails on instances requiring sustained, directed exploration.

## I. Benchmark Scenarios

The comprehensive benchmark uses 44 hand-crafted scenarios across four robot sizes:

| Robot size | Scenarios | Obstacle counts |
|------------|-----------|-----------------|
| 20 links | 4 | 0, 2, 5, 10 |
| 35 links | 6 | 0, 1, 3, 6, 8, 12 |
| 50 links | 5 | 0, 2, 6, 10, 15 |
| 75 links | 4 | 0, 3, 8, 12 |

Plus one 30-link blocking-wall scenario (`C_test_wall_oa_w3.json`) and additional test scenarios. Each scenario is tested at three A\* weights (w ∈ {1, 3, 10}), and with both the baseline and full planner configurations. The planner is deterministic; results are medians over 3 runs.

All scenario JSON files are in `experiments/comprehensive_experiments_2026/scenarios/`.

## J. Randomized Benchmark

45 randomly generated scenarios across three robot sizes (20, 40, 60 links), 15 scenarios each. Each scenario has 2–8 obstacles with seeded pseudo-random positions, sizes, and goal locations. Roughly half the obstacles are placed between the robot and the goal. All scenarios use w=5 and a 300 s timeout.

The scenario generator script (`experiments/randomized_benchmark/generate_scenarios.py`) uses deterministic seeds for full reproducibility. See `REPRODUCE.md` for instructions.
