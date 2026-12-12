#include "msr_kinematic_model.hpp"
#include "motion_planner.hpp"
#include <cmath>
#include <stdexcept>
#include <algorithm>
#include <sstream>

// ============================================================================
// CompactState_MSR Implementation
// ============================================================================

std::string CompactState_MSR::toLinkString() const {
    static const char* STATE_NAMES[] = {"C", "E", "BR", "BL"};
    std::string result;
    result.reserve(num_links * 3);  // Rough estimate
    for (int i = 0; i < num_links; ++i) {
        if (i > 0) result += ',';
        result += STATE_NAMES[getLinkState(i)];
    }
    return result;
}

void CompactState_MSR::fromLinkString(const std::string& str) {
    // Count links first
    int n = 1;
    for (char c : str) {
        if (c == ',') ++n;
    }
    num_links = static_cast<uint8_t>(n);
    link_bits.assign((num_links + 31) / 32, 0ULL);

    int link_idx = 0;
    size_t pos = 0;
    while (pos < str.size() && link_idx < num_links) {
        size_t comma_pos = str.find(',', pos);
        if (comma_pos == std::string::npos) comma_pos = str.size();

        // Extract just the state name (before any ':' delimiter for dynamic model format)
        size_t end = comma_pos;
        size_t colon_pos = str.find(':', pos);
        if (colon_pos != std::string::npos && colon_pos < comma_pos) {
            end = colon_pos;
        }

        // Parse state name
        size_t len = end - pos;
        uint8_t state = LINK_C;
        if (len == 1) {
            char c = str[pos];
            if (c == 'E') state = LINK_E;
            else if (c == 'C') state = LINK_C;
        } else if (len == 2) {
            if (str[pos] == 'B') {
                if (str[pos + 1] == 'R') state = LINK_BR;
                else if (str[pos + 1] == 'L') state = LINK_BL;
            }
        }

        setLinkState(link_idx, state);
        pos = comma_pos + 1;
        ++link_idx;
    }
}

// LinkPose implementation
std::vector<LinkPose> LinkPose::generate_discretized_orientations(
    const std::array<double, 3>& position, int max_bends, int link_id) {

    std::vector<LinkPose> poses;

    // Use max_bends * bent_link_angle as discretization step
    // This creates orientations spaced by the maximum bend angle change
    double angle_step = max_bends * MSR_Kinematic_Model::bent_link_angle;

    // Generate orientations from 0 to 2π
    double angle = 0.0;
    const double TWO_PI = 2.0 * M_PI;

    while (angle < TWO_PI) {
        // Create orientation as unit vector (2D, z = 0)
        std::array<double, 3> orientation = {
            std::cos(angle),
            std::sin(angle),
            0.0
        };

        poses.emplace_back(position, orientation, link_id);
        angle += angle_step;
    }

    return poses;
}

// Initialize static members
std::array<double, 3> MSR_Kinematic_Model::initial_base_position = {0.0, 0.0, 0.0};
int MSR_Kinematic_Model::number_of_links = 30;
double MSR_Kinematic_Model::bent_link_angle = 0.174533;
double MSR_Kinematic_Model::ldyn = 15.0;
double MSR_Kinematic_Model::lstat = 25.0;
double MSR_Kinematic_Model::rmax = 10.0;
double MSR_Kinematic_Model::rmin = 5.0;
double MSR_Kinematic_Model::scale = 1.0;
std::array<double, 3> MSR_Kinematic_Model::initial_base_orientation = {0.0, 0.0, 0.0};
double MSR_Kinematic_Model::contracted_link_radius = 0.0;
double MSR_Kinematic_Model::extended_link_radius = 0.0;
double MSR_Kinematic_Model::inv_length_of_extension = 0.0;
double MSR_Kinematic_Model::inv_bend_angle = 0.0;

void MSR_Kinematic_Model::initialize(
    const std::array<double, 3>& init_base_pos,
    int num_links,
    double bent_angle,
    double l_dyn,
    double l_stat,
    double r_max,
    double r_min,
    const std::array<double, 3>& init_base_orient,
    double scale_factor) {

    // Apply scale transformations:
    // - Number of links is multiplied by scale
    // - Link lengths are divided by scale (more links, shorter each)
    // - Bend angle is divided by scale (more links, smaller bends)
    // - Radii remain unchanged
    
    initial_base_position = init_base_pos;
    number_of_links = static_cast<int>(num_links * scale_factor);
    bent_link_angle = bent_angle / scale_factor;
    ldyn = l_dyn / scale_factor;
    lstat = l_stat / scale_factor;
    rmax = r_max;  // NOT scaled
    rmin = r_min;  // NOT scaled
    scale = scale_factor;
    initial_base_orientation = init_base_orient;

    // Precompute link radii for kinematic model
    // Contracted state: 4 vertices at (lstat, ±rmax), (0, ±rmin)
    // Extended state: 6 vertices at (lstat+ldyn, ±rmin), (lstat, ±rmax), (0, ±rmin)
    // Calculate max distance from centroid to vertices
    
    // Contracted state vertices (at origin, no rotation)
    std::vector<std::array<double, 2>> contracted_verts = {
        {lstat, -rmax}, {lstat, rmax}, {0.0, rmin}, {0.0, -rmin}
    };
    
    // Calculate contracted centroid
    double cx = 0.0, cy = 0.0;
    for (const auto& v : contracted_verts) {
        cx += v[0];
        cy += v[1];
    }
    cx /= contracted_verts.size();
    cy /= contracted_verts.size();
    
    // Calculate max distance for contracted
    contracted_link_radius = 0.0;
    for (const auto& v : contracted_verts) {
        double dx = v[0] - cx;
        double dy = v[1] - cy;
        double dist = std::sqrt(dx * dx + dy * dy);
        contracted_link_radius = std::max(contracted_link_radius, dist);
    }
    
    // Extended state vertices (at origin, no rotation)
    std::vector<std::array<double, 2>> extended_verts = {
        {lstat + ldyn, -rmin}, {lstat + ldyn, rmin},
        {lstat, rmax}, {0.0, rmin}, {0.0, -rmin}, {lstat, -rmax}
    };
    
    // Calculate extended centroid
    cx = 0.0;
    cy = 0.0;
    for (const auto& v : extended_verts) {
        cx += v[0];
        cy += v[1];
    }
    cx /= extended_verts.size();
    cy /= extended_verts.size();
    
    // Calculate max distance for extended
    extended_link_radius = 0.0;
    for (const auto& v : extended_verts) {
        double dx = v[0] - cx;
        double dy = v[1] - cy;
        double dist = std::sqrt(dx * dx + dy * dy);
        extended_link_radius = std::max(extended_link_radius, dist);
    }

    // Precompute inverse values for heuristic calculations
    double length_of_extension = 2.0 * ldyn;
    inv_length_of_extension = (length_of_extension != 0.0) ? (1.0 / length_of_extension) : (1.0 / 100.0);
    inv_bend_angle = (bent_link_angle != 0.0) ? (1.0 / bent_link_angle) : (1.0 / (M_PI / 2.0));
}

MSR_Kinematic_Model::MSR_Kinematic_Model(const MotionPlannerConfig& config)
    : isUpdated(false), cached_end_position({0.0, 0.0, 0.0}) {

    // Initialize static parameters using the config
    // Always update static members to ensure consistency with config
    initialize(
        config.base_position,
        config.number_of_links,
        config.bent_link_angle_rad,
        config.l_dyn,
        config.l_stat,
        config.r_max,
        config.r_min,
        config.base_orientation,
        config.scale
    );
    // Initialize links with default contracted state
    // Use the scaled number_of_links from static member (set by initialize())
    links.reserve(MSR_Kinematic_Model::number_of_links);
    for (int i = 0; i < MSR_Kinematic_Model::number_of_links; ++i) {
        links.emplace_back(false, false, false, i);
    }

    // Set initial link states if provided
    if (!config.initial_state.empty()) {
        set_link_states(config.initial_state);
    }
    // Otherwise, all links default to 'C' (contracted) as initialized above

    // Initialize actuator at specified link (default: 0)
    int initial_actuator_link = config.initial_actuator_link;
    if (initial_actuator_link < 0 || initial_actuator_link >= MSR_Kinematic_Model::number_of_links) {
        initial_actuator_link = 0;  // Fallback to safe default
    }
    actuator = SimpleActuator(initial_actuator_link);
    actuator.is_oriented_right = config.initial_actuator_right;
}

void MSR_Kinematic_Model::set_link_states(const std::vector<std::string>& link_states) {
    for (size_t i = 0; i < link_states.size() && i < links.size(); ++i) {
        const std::string& state = link_states[i];
        if (state == "E") {
            links[i].extend();
        } else if (state == "BR") {
            links[i].bend_right();
        } else if (state == "BL") {
            links[i].bend_left();
        } else if (state == "C") {
            links[i].contract();
        } else {
            throw std::invalid_argument("Invalid link state: " + state);
        }
    }
    // State has changed, need to recompute forward kinematics
    isUpdated = false;
}

std::vector<std::string> MSR_Kinematic_Model::get_link_states() const {
    std::vector<std::string> states;
    states.reserve(links.size());
    for (const auto& link : links) {
        states.push_back(link.get_state());
    }
    return states;
}

std::vector<std::string> MSR_Kinematic_Model::get_link_states_cache_strings() const {
    std::vector<std::string> states;
    states.reserve(links.size());
    for (const auto& link : links) {
        states.push_back(link.get_state());
    }
    return states;
}

std::vector<std::string> MSR_Kinematic_Model::get_configuration(int link_index) const {
    if (link_index == -1) {
        link_index = static_cast<int>(links.size()) - 1;
    }

    std::vector<std::string> config;
    int end_index = std::min(link_index + 1, static_cast<int>(links.size()));
    config.reserve(end_index);

    for (int i = 0; i < end_index; ++i) {
        config.push_back(links[i].get_state());
    }
    return config;
}

std::vector<std::string> MSR_Kinematic_Model::get_configuration_cache_strings(int link_index) const {
    if (link_index == -1) {
        link_index = static_cast<int>(links.size()) - 1;
    }

    std::vector<std::string> config;
    int end_index = std::min(link_index + 1, static_cast<int>(links.size()));
    config.reserve(end_index);

    for (int i = 0; i < end_index; ++i) {
        config.push_back(links[i].get_state());
    }
    return config;
}

CompactState_MSR MSR_Kinematic_Model::toCompactState() const {
    CompactState_MSR compact(static_cast<uint8_t>(links.size()),
                             actuator.current_link,
                             actuator.is_oriented_right);

    for (size_t i = 0; i < links.size(); ++i) {
        uint8_t state;
        switch (links[i].state) {
            case LinkStateEnum::E:  state = CompactState_MSR::LINK_E;  break;
            case LinkStateEnum::BR: state = CompactState_MSR::LINK_BR; break;
            case LinkStateEnum::BL: state = CompactState_MSR::LINK_BL; break;
            default:                state = CompactState_MSR::LINK_C;  break;
        }
        compact.setLinkState(static_cast<int>(i), state);
    }

    return compact;
}

MSR_Kinematic_Model MSR_Kinematic_Model::fromCompactState(const CompactState_MSR& compact) {
    MSR_Kinematic_Model robot;

    // Decode compact bitfield representation
    for (size_t i = 0; i < robot.links.size() && i < compact.num_links; ++i) {
        uint8_t state = compact.getLinkState(static_cast<int>(i));
        switch (state) {
            case CompactState_MSR::LINK_E:  robot.links[i].extend();     break;
            case CompactState_MSR::LINK_BR: robot.links[i].bend_right(); break;
            case CompactState_MSR::LINK_BL: robot.links[i].bend_left();  break;
            default:                        robot.links[i].contract();   break;
        }
    }

    // Set actuator state
    robot.actuator.current_link = compact.actuator_link;
    robot.actuator.is_oriented_right = compact.actuator_oriented_right;
    robot.actuator.is_oriented_left = !compact.actuator_oriented_right;

    // Mark as needing kinematics update
    robot.isUpdated = false;

    return robot;
}

std::tuple<std::array<double, 3>, std::vector<std::array<double, 4>>, std::vector<std::array<double, 3>>>
MSR_Kinematic_Model::forward_kinematics(int link_number) {
    if (link_number == -1) {
        link_number = static_cast<int>(links.size()) - 1;
    }

    std::array<double, 3> current_position = initial_base_position;
    double current_angle = 0.0;

    std::vector<std::array<double, 3>> all_link_positions;
    all_link_positions.push_back(current_position);

    // Note: Scaling is already applied in initialize()
    // so we use the parameters as-is
    double lstat_scaled = lstat;
    double ldyn_scaled = ldyn;

    for (int i = 0; i <= link_number && i < static_cast<int>(links.size()); ++i) {
        LinkState& link = links[i];

        // Store the position and orientation for this link BEFORE moving
        // (matching Python: link.set_frusta(position=prev_position, orientation=[np.cos(prev_angle), np.sin(prev_angle), 0], state=state))
        link.set_position(current_position);
        link.set_orientation({std::cos(current_angle), std::sin(current_angle), 0.0});

        // Calculate base length for this link
        double link_length = 0.0;
        double angle_change = 0.0;

        switch (link.state) {
            case LinkStateEnum::E:
                // Extended link
                link_length = ldyn_scaled + lstat_scaled;
                break;
            case LinkStateEnum::BL:
                // Bent left
                link_length = lstat_scaled;
                angle_change = bent_link_angle;
                break;
            case LinkStateEnum::BR:
                // Bent right
                link_length = lstat_scaled;
                angle_change = -bent_link_angle;
                break;
            case LinkStateEnum::C:
            default:
                // Contracted link
                link_length = lstat_scaled - ldyn_scaled;
                break;
        }

        // Update position based on length
        current_position[0] += link_length * std::cos(current_angle);
        current_position[1] += link_length * std::sin(current_angle);

        // Update angle
        current_angle += angle_change;

        all_link_positions.push_back(current_position);
    }

    // Create 4x4 transformation matrix (matching Python format)
    std::vector<std::array<double, 4>> transform;
    std::array<double, 4> row0 = {std::cos(current_angle), -std::sin(current_angle), 0.0, current_position[0]};
    std::array<double, 4> row1 = {std::sin(current_angle), std::cos(current_angle), 0.0, current_position[1]};
    std::array<double, 4> row2 = {0.0, 0.0, 1.0, current_position[2]};
    std::array<double, 4> row3 = {0.0, 0.0, 0.0, 1.0};
    transform.push_back(row0);
    transform.push_back(row1);
    transform.push_back(row2);
    transform.push_back(row3);

    // Cache the end position and mark kinematics as up-to-date
    cached_end_position = current_position;
    isUpdated = true;

    return std::make_tuple(current_position, transform, all_link_positions);
}

LinkPose MSR_Kinematic_Model::get_link_pose(int link_id) const {
    // If link_id is -1, return end effector pose
    if (link_id == -1) {
        // Compute forward kinematics for end effector
        auto [end_pos, transform, all_positions] = const_cast<MSR_Kinematic_Model*>(this)->forward_kinematics();

        // Extract orientation by multiplying rotation matrix with [1, 0, 0]
        std::array<double, 3> orientation = {
            transform[0][0] * 1.0 + transform[0][1] * 0.0 + transform[0][2] * 0.0,
            transform[1][0] * 1.0 + transform[1][1] * 0.0 + transform[1][2] * 0.0,
            transform[2][0] * 1.0 + transform[2][1] * 0.0 + transform[2][2] * 0.0
        };

        return LinkPose(end_pos, orientation, -1);
    }
    
    // For specific link, compute forward kinematics up to that link
    if (link_id < 0 || link_id >= static_cast<int>(links.size())) {
        // Invalid link ID, return default pose
        return LinkPose();
    }
    
    // Compute forward kinematics up to specified link
    auto [end_pos, transform, all_positions] = const_cast<MSR_Kinematic_Model*>(this)->forward_kinematics(link_id);
    
    // Extract orientation from transform
    std::array<double, 3> orientation = {
        transform[0][0] * 1.0 + transform[0][1] * 0.0 + transform[0][2] * 0.0,
        transform[1][0] * 1.0 + transform[1][1] * 0.0 + transform[1][2] * 0.0,
        transform[2][0] * 1.0 + transform[2][1] * 0.0 + transform[2][2] * 0.0
    };
    
    return LinkPose(end_pos, orientation, link_id);
}

bool SimpleActuator::do_action(Actions_MSR action, MSR_Kinematic_Model* robot) {
    if (!robot) return false;

    bool action_successful = false;

    switch (action) {
        case Actions_MSR::MF:
            // Move forward
            if (current_link + 1 < static_cast<int>(robot->links.size())) {
                current_link++;
                action_successful = true;
            }
            break;

        case Actions_MSR::MB:
            // Move backward
            if (current_link > 0) {
                current_link--;
                action_successful = true;
            }
            break;

        case Actions_MSR::B:
            // Bend
            if (current_link < static_cast<int>(robot->links.size())) {
                if (is_oriented_right) {
                    robot->links[current_link].bend_right();
                } else {
                    robot->links[current_link].bend_left();
                }
                action_successful = true;
            }
            break;

        case Actions_MSR::E:
            // Extend
            if (current_link < static_cast<int>(robot->links.size())) {
                robot->links[current_link].extend();
                action_successful = true;
            }
            break;

        case Actions_MSR::C:
            // Contract
            if (current_link < static_cast<int>(robot->links.size())) {
                robot->links[current_link].contract();
                action_successful = true;
            }
            break;

        case Actions_MSR::O:
            // Orient (flip orientation)
            is_oriented_left = !is_oriented_left;
            is_oriented_right = !is_oriented_right;
            action_successful = true;
            break;

        default:
            break;
    }

    // If action modified the robot state, mark kinematics as outdated
    if (action_successful) {
        robot->isUpdated = false;
    }

    return action_successful;
}

std::vector<std::array<double, 3>> LinkState::get_vertices() const {
    std::vector<std::array<double, 3>> vertices;

    // Note: Scaling is already applied in initialize()
    // so we use the parameters as-is
    double lstat_scaled = MSR_Kinematic_Model::lstat;
    double ldyn_scaled = MSR_Kinematic_Model::ldyn;
    double rmax_scaled = MSR_Kinematic_Model::rmax;
    double rmin_scaled = MSR_Kinematic_Model::rmin;

    // Determine if link is in extended state (anything but contracted)
    bool is_extended_state = (state != LinkStateEnum::C);

    if (!is_extended_state) {
        // Contracted state - 4 vertices
        vertices = {
            {lstat_scaled, -rmax_scaled, 0.0},
            {lstat_scaled, rmax_scaled, 0.0},
            {0.0, rmin_scaled, 0.0},
            {0.0, -rmin_scaled, 0.0}
        };
    } else {
        // Extended state - 6 vertices
        vertices = {
            {lstat_scaled + ldyn_scaled, -rmin_scaled, 0.0},
            {lstat_scaled + ldyn_scaled, rmin_scaled, 0.0},
            {lstat_scaled, rmax_scaled, 0.0},
            {0.0, rmin_scaled, 0.0},
            {0.0, -rmin_scaled, 0.0},
            {lstat_scaled, -rmax_scaled, 0.0}
        };
    }

    // Calculate angle from orientation vector
    // Direct access for performance (hot path in collision detection)
    double angle = std::atan2(pose.orientation[1], pose.orientation[0]);

    // Rotate and translate vertices
    double cos_angle = std::cos(angle);
    double sin_angle = std::sin(angle);

    for (auto& vertex : vertices) {
        // Rotate
        double x = vertex[0] * cos_angle - vertex[1] * sin_angle;
        double y = vertex[0] * sin_angle + vertex[1] * cos_angle;

        // Translate - direct access for performance
        vertex[0] = x + pose.position[0];
        vertex[1] = y + pose.position[1];
        vertex[2] = pose.position[2];
    }

    return vertices;
}

double LinkState::get_radius() const {
    // OPTIMIZATION: For kinematic model, link geometry is fixed.
    // Use precomputed radii instead of calculating every time.
    // This is significantly faster than computing vertices and centroid.
    
    bool is_extended_state = (state != LinkStateEnum::C);
    
    if (is_extended_state) {
        return MSR_Kinematic_Model::extended_link_radius;
    } else {
        return MSR_Kinematic_Model::contracted_link_radius;
    }
}

std::vector<Actions_MSR> MSR_Kinematic_Model::get_valid_actions() const {
    // Start with all possible actions
    std::vector<Actions_MSR> allowed_actions = {
        Actions_MSR::B,
        Actions_MSR::E,
        Actions_MSR::C,
        Actions_MSR::O,
        Actions_MSR::MF,
        Actions_MSR::MB
    };

    // Get current link and actuator
    const LinkState& link = links[actuator.current_link];

    // If link is extended or bent, remove E and B actions (but keep C)
    if (link.state != LinkStateEnum::C) {
        allowed_actions.erase(
            std::remove_if(allowed_actions.begin(), allowed_actions.end(),
                [](Actions_MSR a) { return a == Actions_MSR::E || a == Actions_MSR::B; }),
            allowed_actions.end()
        );
    }

    // Remove contract action if already contracted
    if (link.state == LinkStateEnum::C) {
        allowed_actions.erase(
            std::remove_if(allowed_actions.begin(), allowed_actions.end(),
                [](Actions_MSR a) { return a == Actions_MSR::C; }),
            allowed_actions.end()
        );
    }
    
    // Boundary constraints for actuator movement
    if (actuator.current_link == 0) {
        allowed_actions.erase(
            std::remove_if(allowed_actions.begin(), allowed_actions.end(),
                [](Actions_MSR a) { return a == Actions_MSR::MB; }),
            allowed_actions.end()
        );
    }

    if (actuator.current_link == static_cast<int>(links.size()) - 1) {
        allowed_actions.erase(
            std::remove_if(allowed_actions.begin(), allowed_actions.end(),
                [](Actions_MSR a) { return a == Actions_MSR::MF; }),
            allowed_actions.end()
        );
    }

    return allowed_actions;
}

std::ostream& operator<<(std::ostream& os, MSR_Kinematic_Model& robot) {
    // Ensure forward kinematics is up-to-date
    robot.ensure_updated();

    os << "MSR_Kinematic_Model State:\n";

    // Actuator information
    os << "  Actuator:\n";
    os << "    Position (current link): " << robot.actuator.current_link << "\n";
    os << "    Orientation: " << (robot.actuator.is_oriented_right ? "Right" : "Left") << "\n";

    // End effector position
    os << "  End Effector Position: ["
       << robot.cached_end_position[0] << ", "
       << robot.cached_end_position[1] << ", "
       << robot.cached_end_position[2] << "]\n";

    // Links information
    os << "  Links (" << robot.links.size() << " total):\n";
    for (size_t i = 0; i < robot.links.size(); ++i) {
        const auto& link = robot.links[i];
        const auto& pos = link.get_position();
        const auto& orient = link.get_orientation();
        os << "    Link " << i << " [" << link.get_state() << "]:\n";
        os << "      Position: ["
           << pos[0] << ", "
           << pos[1] << ", "
           << pos[2] << "]\n";
        os << "      Orientation: ["
           << orient[0] << ", "
           << orient[1] << ", "
           << orient[2] << "]\n";
    }

    return os;
}
