#!/usr/bin/env python3
"""Generate randomized benchmark scenarios for systematic evaluation.

Creates 15 scenarios with randomized obstacle layouts (varying count,
positions, and sizes) to verify that planning results are not cherry-picked.
Uses seeded randomization for full reproducibility.

Usage:
    python3 generate_scenarios.py                          # 20-link default
    python3 generate_scenarios.py --links 40               # 40-link robots
    python3 generate_scenarios.py --seed 1000 --count 20   # custom seed/count
"""

import json
import os
import math
import random
import argparse

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SCENARIO_DIR = os.path.join(SCRIPT_DIR, "scenarios")

# ── Robot geometry constants ────────────────────────────────────────────
L_DYN = 15
L_STAT = 35
R_MAX = 10
R_MIN = 8
CONTRACTED_PER_LINK = L_STAT - L_DYN   # 20
EXTENDED_PER_LINK = L_STAT + L_DYN     # 50

# ── Safety: initial robot lies along x-axis [0, contracted_tip] ─────────
ROBOT_BODY_HALFWIDTH = R_MAX + 5       # generous clearance from robot body
ROBOT_SAFETY_MARGIN = 25              # extra margin so obstacles don't touch


# ═══════════════════════════════════════════════════════════════════════
# Obstacle generation helpers
# ═══════════════════════════════════════════════════════════════════════

def make_rect(cx, cy, w, h):
    """Rectangular polygon obstacle centered at (cx, cy)."""
    return {
        "type": "Polygon",
        "vertices": [
            [cx - w/2, cy - h/2],
            [cx + w/2, cy - h/2],
            [cx + w/2, cy + h/2],
            [cx - w/2, cy + h/2],
        ]
    }


def make_polygon(cx, cy, radius, num_sides, rng):
    """Random convex polygon with roughly the given radius."""
    angles = sorted([rng.uniform(0, 2 * math.pi) for _ in range(num_sides)])
    vertices = []
    for angle in angles:
        r = radius * rng.uniform(0.7, 1.3)
        vertices.append([cx + r * math.cos(angle), cy + r * math.sin(angle)])
    return {"type": "Polygon", "vertices": vertices}


def obstacle_collides_with_robot(cx, cy, effective_radius, contracted_tip):
    """Check if obstacle overlaps with the initial robot body (straight line
    from origin to (contracted_tip, 0) with half-width R_MAX)."""
    closest_x = max(0, min(contracted_tip, cx))
    dist = math.sqrt((cx - closest_x)**2 + cy**2)
    return dist < (effective_radius + ROBOT_BODY_HALFWIDTH + ROBOT_SAFETY_MARGIN)


def obstacles_overlap(cx1, cy1, r1, cx2, cy2, r2, margin=15):
    """Check if two obstacles (approximated as circles) overlap."""
    dist = math.sqrt((cx1 - cx2)**2 + (cy1 - cy2)**2)
    return dist < (r1 + r2 + margin)


def generate_obstacles(rng, num_obstacles, borders, goal_pos, contracted_tip):
    """Generate non-overlapping obstacles that don't collide with the initial
    robot configuration.  Approximately half are placed deliberately in the
    *corridor* between the robot tip and the goal so they actually affect
    planning; the rest are scattered throughout the workspace."""
    x_min, x_max, y_min, y_max = borders
    obstacles = []
    obs_info = []           # (cx, cy, effective_radius)

    # Obstacle size range: 30-80 for each dimension
    size_lo, size_hi = 30, 80

    # How many obstacles go into the "corridor" vs random placement
    n_corridor = max(1, num_obstacles // 2)
    n_random = num_obstacles - n_corridor

    # Corridor definition: x between the contracted tip and goal,
    # y within ±150 of the line from tip to goal.
    corridor_x_lo = max(contracted_tip + 50, 200)
    corridor_x_hi = max(goal_pos[0] + 50, corridor_x_lo + 100)
    corridor_y_center = goal_pos[1] / 2   # midpoint between y=0 and goal_y
    corridor_y_half = max(120, abs(goal_pos[1]) + 40)

    def _place_one(cx_lo, cx_hi, cy_lo, cy_hi):
        """Try to place one obstacle in the given region."""
        for _attempt in range(400):
            w = rng.uniform(size_lo, size_hi)
            h = rng.uniform(size_lo, size_hi)
            eff_r = math.sqrt(w**2 + h**2) / 2

            margin = eff_r + 10
            cx = rng.uniform(max(cx_lo, x_min + margin),
                             min(cx_hi, x_max - margin))
            cy = rng.uniform(max(cy_lo, y_min + margin),
                             min(cy_hi, y_max - margin))

            if obstacle_collides_with_robot(cx, cy, eff_r, contracted_tip):
                continue

            if any(obstacles_overlap(cx, cy, eff_r, ocx, ocy, or_)
                   for ocx, ocy, or_ in obs_info):
                continue

            # 60 % rectangles, 40 % random polygons
            if rng.random() < 0.6:
                obs = make_rect(cx, cy, w, h)
            else:
                sides = rng.randint(4, 7)
                obs = make_polygon(cx, cy, min(w, h) / 2, sides, rng)

            obstacles.append(obs)
            obs_info.append((cx, cy, eff_r))
            return True
        return False

    # Place corridor obstacles (near the robot-to-goal path)
    for _ in range(n_corridor):
        if not _place_one(corridor_x_lo, corridor_x_hi,
                          corridor_y_center - corridor_y_half,
                          corridor_y_center + corridor_y_half):
            print(f"  Warning: could not place corridor obstacle "
                  f"(placed {len(obstacles)}/{num_obstacles})")

    # Place remaining obstacles anywhere in the workspace
    for _ in range(n_random):
        if not _place_one(x_min + 50, x_max - 50, y_min + 50, y_max - 50):
            print(f"  Warning: could not place random obstacle "
                  f"(placed {len(obstacles)}/{num_obstacles})")

    return obstacles


# ═══════════════════════════════════════════════════════════════════════
# Goal generation
# ═══════════════════════════════════════════════════════════════════════

def generate_goal(rng, contracted_tip, extended_tip):
    """Generate a reachable goal that requires extension + bending.

    Goals placed at x in [0.85*contracted, 0.7*extended], |y| in [40, 200].
    """
    goal_x = rng.uniform(contracted_tip * 0.85, extended_tip * 0.7)

    # Ensure meaningful y-offset (avoid near-zero which is trivial)
    goal_y = rng.uniform(40, 200) * rng.choice([-1, 1])

    return [round(goal_x, 1), round(goal_y, 1), 0]


# ═══════════════════════════════════════════════════════════════════════
# Full scenario builder
# ═══════════════════════════════════════════════════════════════════════

def build_scenario(num_links, obstacles, goal_pos, borders, seed):
    """Assemble a complete scenario JSON dict."""
    # Goal orientation: unit vector from origin toward goal
    dx, dy = goal_pos[0], goal_pos[1]
    norm = math.sqrt(dx**2 + dy**2)
    goal_orient = [round(dx / norm, 6), round(dy / norm, 6), 0] if norm > 0 else [1, 0, 0]

    return {
        "run_parameters": {
            "planner": "Astar",
            "Astar_weight": 5,
            "heuristic_Astar_weight": 1.0,
            "Astar_heuristic": "ObstacleAware",
            "max_nodes": 10000000,
            "max_memory_mb": 25000,
            "max_runtime_seconds": 300,
            "logging_level": "INFO",
            "save_path": True,
            "use_cpp": True,
            "random_seed": seed,
            "relative_move_actuator_cost": 1.0,
            "lazy_collision_detection": True,
            "anytime_search": False,
            "use_automatic_subgoals": True,
            "segment_timeout_seconds": 15,
            "use_progressive_restriction": False,
            "active_links_margin": 2.1,
            "collision_cache_flag": True,
            "validate_result": False
        },
        "robot": {
            "type": "MSR_Kinematic_Model",
            "number_of_links": num_links,
            "scale": 1,
            "base_position": [0, 0, 0],
            "base_orientation": [1, 0, 0],
            "bent_link_angle_rad": 0.21,
            "l_dyn": L_DYN,
            "l_stat": L_STAT,
            "r_max": R_MAX,
            "r_min": R_MIN,
            "actuator_actuation_length": 100,
            "simplified_actuator": True
        },
        "goal": {
            "position": goal_pos,
            "orientation": goal_orient,
            "tolerance_radius": 26,
            "orientation_tolerance_rad": 0.3,
            "link_id": -1
        },
        "environment": {
            "borders": borders,
            "clearance": 1,
            "obstacles": obstacles,
            "quick_collision_detection": True
        }
    }


# ═══════════════════════════════════════════════════════════════════════
# Main generation
# ═══════════════════════════════════════════════════════════════════════

def main():
    parser = argparse.ArgumentParser(description="Generate randomized MSR benchmark scenarios")
    parser.add_argument("--seed", type=int, default=2026, help="Base random seed (default: 2026)")
    parser.add_argument("--count", type=int, default=15, help="Number of scenarios (default: 15)")
    parser.add_argument("--links", type=int, default=20, help="Number of robot links (default: 20)")
    args = parser.parse_args()

    num_links = args.links
    contracted_tip = num_links * CONTRACTED_PER_LINK
    extended_tip = num_links * EXTENDED_PER_LINK

    os.makedirs(SCENARIO_DIR, exist_ok=True)

    # Environment borders scaled to robot size
    borders = [-100, int(extended_tip * 1.2), int(-contracted_tip * 0.8), int(contracted_tip * 0.8)]

    # Scenario naming prefix
    if num_links == 20:
        prefix = "rand"
    else:
        prefix = "rand%d" % num_links

    # Obstacle-count distribution: systematic variation
    # 5 easy (2-3 obs), 5 medium (4-5 obs), 5 hard (6-8 obs)
    if args.count == 15:
        obs_counts = [2, 2, 3, 3, 3, 4, 4, 5, 5, 5, 6, 6, 7, 7, 8]
    else:
        # For custom counts, spread evenly from 2-8
        obs_counts = [2 + int(6 * i / max(args.count - 1, 1)) for i in range(args.count)]

    print(f"Generating {args.count} randomized scenarios (base seed={args.seed})")
    print(f"Robot: {num_links} links, contracted tip at x={contracted_tip}, "
          f"extended tip at x={extended_tip}")
    print(f"Borders: {borders}")
    print()
    print(f"{'#':<4} {'Name':<24} {'Obs':>4} {'Goal Position':<22} {'Seed':>6}")
    print("-" * 70)

    for i in range(args.count):
        scenario_seed = args.seed + i
        rng = random.Random(scenario_seed)

        num_obs = obs_counts[i]
        goal_pos = generate_goal(rng, contracted_tip, extended_tip)
        obstacles = generate_obstacles(rng, num_obs, borders, goal_pos, contracted_tip)

        scenario = build_scenario(num_links, obstacles, goal_pos, borders, scenario_seed)

        name = f"{prefix}_{i+1:02d}_{num_obs}obs"
        filepath = os.path.join(SCENARIO_DIR, f"{name}.json")
        with open(filepath, 'w') as f:
            json.dump(scenario, f, indent=4)

        gx, gy = goal_pos[0], goal_pos[1]
        print(f"{i+1:<4} {name:<24} {len(obstacles):>4}   ({gx:>7.1f}, {gy:>7.1f})       {scenario_seed:>6}")

    print(f"\n{'='*70}")
    print(f"Generated {args.count} scenarios in {SCENARIO_DIR}/")
    print(f"Obstacle counts: {[obs_counts[i] for i in range(args.count)]}")
    print(f"\nRun with:")
    print(f"  python3 experiments/randomized_benchmark/run_benchmark.py --scenario-prefix {prefix}")


if __name__ == "__main__":
    main()
