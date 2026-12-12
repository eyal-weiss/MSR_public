#include "motion_planner.hpp"
#include "msr_actuator_only.hpp"
#include "building_blocks_actuator_only.hpp"
#include <iostream>

// Explicit template instantiations (now with only 2 template parameters!)
template class MotionPlanner<MSR_Kinematic_Model, BuildingBlocks>;
template class MotionPlanner<MSR_Dynamic_Model, BuildingBlocks_Dynamic>;
template class MotionPlanner<RoadmapRobot, BuildingBlocks_Roadmap>;
template class MotionPlanner<MSR_Actuator_Only, BuildingBlocks_ActuatorOnly>;