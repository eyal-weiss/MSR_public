#include "msr_actuator_only.hpp"
#include "json_config_parser.hpp"
#include <cmath>
#include <stdexcept>
#include <sstream>

MSR_Actuator_Only::MSR_Actuator_Only() : MSR_Kinematic_Model() {
    // Parent constructor initializes all links to contracted state
    // Actuator starts at link 0, which we use as our "current_link" cursor
    actuator.current_link = 0;
    actuator.is_oriented_right = true;  // Default, not used for action selection
    
    // Initialize position and orientation using FK through all contracted links
    auto [end_pos, transform, all_positions] = forward_kinematics(-1);
    current_position = end_pos;
    current_orientation = {transform[0][0], transform[1][0], transform[2][0]};
}

MSR_Actuator_Only::MSR_Actuator_Only(const MotionPlannerConfig& config)
    : MSR_Kinematic_Model(config) {
    // Parent constructor handles all initialization including static params and links
    // Reset actuator position to use as our cursor
    // We use initial_actuator_link as the starting position
    actuator.current_link = config.initial_actuator_link;
    if (actuator.current_link < 0 || actuator.current_link > number_of_links) {
        actuator.current_link = 0;
    }
    
    // Initialize position and orientation using FK through all links
    auto [end_pos, transform, all_positions] = forward_kinematics(-1);
    current_position = end_pos;
    current_orientation = {transform[0][0], transform[1][0], transform[2][0]};
}

MSR_Actuator_Only::MSR_Actuator_Only(const MSR_Actuator_Only& other)
    : MSR_Kinematic_Model(other),
      current_position(other.current_position),
      current_orientation(other.current_orientation) {
    // Copy constructor from parent handles links and actuator
}

MSR_Actuator_Only& MSR_Actuator_Only::operator=(const MSR_Actuator_Only& other) {
    if (this != &other) {
        // Use parent assignment
        MSR_Kinematic_Model::operator=(other);
        current_position = other.current_position;
        current_orientation = other.current_orientation;
    }
    return *this;
}

CompactState_ActuatorOnly MSR_Actuator_Only::toCompactState() const {
    // Build link states string in the same format as MSR_Kinematic_Model
    // Format: "STATE:delta_length:delta_orientation,STATE:delta_length:delta_orientation,..."
    std::string link_states_str;

    for (int i = 0; i < number_of_links; ++i) {
        if (i > 0) {
            link_states_str += ',';
        }
        const LinkState& link = links[i];
        link_states_str += link.get_state() + ":0:0";  // No delta values for kinematic model
    }

    // Use cached position and orientation (updated incrementally in do_action)
    return CompactState_ActuatorOnly(std::move(link_states_str), actuator.current_link, 
                                      current_position, current_orientation);
}

MSR_Actuator_Only MSR_Actuator_Only::fromCompactState(const CompactState_ActuatorOnly& compact) {
    MSR_Actuator_Only robot;

    // Parse link states string
    const std::string& state_str = compact.link_states;
    int link_idx = 0;
    size_t pos = 0;

    while (pos < state_str.size() && link_idx < number_of_links) {
        // Find next comma
        size_t comma_pos = state_str.find(',', pos);
        if (comma_pos == std::string::npos) {
            comma_pos = state_str.size();
        }

        // Extract the state part (before first colon if present)
        std::string link_part = state_str.substr(pos, comma_pos - pos);
        size_t colon_pos = link_part.find(':');
        std::string state_name = (colon_pos != std::string::npos)
                                 ? link_part.substr(0, colon_pos)
                                 : link_part;

        // Set link state using parent class's LinkState
        if (state_name == "E") {
            robot.links[link_idx].extend();
        } else if (state_name == "BR") {
            robot.links[link_idx].bend_right();
        } else if (state_name == "BL") {
            robot.links[link_idx].bend_left();
        } else {
            robot.links[link_idx].contract();
        }

        pos = comma_pos + 1;
        link_idx++;
    }

    robot.actuator.current_link = compact.current_link;
    robot.current_position = compact.current_position;
    robot.current_orientation = compact.current_orientation;
    robot.isUpdated = false;

    return robot;
}

bool MSR_Actuator_Only::do_action(Actions_ActuatorOnly action) {
    // Check if we still have links to actuate
    if (actuator.current_link >= number_of_links) {
        return false;
    }

    int current = actuator.current_link;

    // Determine link length based on action
    switch (action) {
        case Actions_ActuatorOnly::C:
            links[current].contract();
            break;
        case Actions_ActuatorOnly::E:
            links[current].extend();
            break;
        case Actions_ActuatorOnly::BL:
            links[current].bend_left();
            break;
        case Actions_ActuatorOnly::BR:
            links[current].bend_right();
            break;
        default:
            return false;
    }

    // Advance to the next link (automatic progression)
    actuator.current_link++;
    isUpdated = false;

    // Update position and orientation using FK
    // We call FK with -1 to get position through ALL links (actuated + remaining contracted)
    auto [end_pos, transform, all_positions] = forward_kinematics(-1);
    current_position = end_pos;
    current_orientation = {transform[0][0], transform[1][0], transform[2][0]};

    return true;
}

std::vector<Actions_ActuatorOnly> MSR_Actuator_Only::get_valid_actions() const {
    // All 4 actions are valid if we still have links to actuate
    if (actuator.current_link >= number_of_links) {
        return {};  // No more valid actions - goal state reached
    }

    // All actions are always valid for any link
    return {
        Actions_ActuatorOnly::C,
        Actions_ActuatorOnly::E,
        Actions_ActuatorOnly::BL,
        Actions_ActuatorOnly::BR
    };
}

CompactState_ActuatorOnly MSR_Actuator_Only::apply_action_incremental(
    const CompactState_ActuatorOnly& state, Actions_ActuatorOnly action) {
    
    // Determine the action character and link length delta
    // Delta = new_length - old_contracted_length
    // where old_contracted_length = lstat - ldyn
    char action_char;
    double link_length_delta;
    
    switch (action) {
        case Actions_ActuatorOnly::C:
            action_char = 'C';
            link_length_delta = 0.0;  // C to C: no change
            break;
        case Actions_ActuatorOnly::E:
            action_char = 'E';
            // E length = lstat + ldyn, C length = lstat - ldyn
            // Delta = (lstat + ldyn) - (lstat - ldyn) = 2*ldyn
            link_length_delta = 2.0 * ldyn;
            break;
        case Actions_ActuatorOnly::BL:
            action_char = 'B';  // BL will be built as "BL" below
            // BL length = lstat, C length = lstat - ldyn
            // Delta = lstat - (lstat - ldyn) = ldyn
            link_length_delta = ldyn;
            break;
        case Actions_ActuatorOnly::BR:
            action_char = 'B';  // BR will be built as "BR" below
            // BR length = lstat, C length = lstat - ldyn
            // Delta = lstat - (lstat - ldyn) = ldyn
            link_length_delta = ldyn;
            break;
        default:
            // Should never reach here
            return state;
    }
    
    // Update the link_states string by appending the new action
    std::string new_link_states = state.link_states;
    if (!new_link_states.empty() && state.current_link > 0) {
        new_link_states += ',';
    }
    
    // Build the state string - handle BL/BR specially
    std::string action_state;
    if (action == Actions_ActuatorOnly::BL) {
        action_state = "BL:0:0";
    } else if (action == Actions_ActuatorOnly::BR) {
        action_state = "BR:0:0";
    } else {
        action_state = std::string(1, action_char) + ":0:0";
    }
    new_link_states += action_state;
    
    // Calculate new position by applying the delta in the current orientation direction
    std::array<double, 3> new_position = {{
        state.current_position[0] + link_length_delta * state.current_orientation[0],
        state.current_position[1] + link_length_delta * state.current_orientation[1],
        state.current_position[2] + link_length_delta * state.current_orientation[2]
    }};
    
    // Calculate new orientation
    std::array<double, 3> new_orientation = state.current_orientation;
    
    // For bent links, rotate the orientation around the Z-axis
    if (action == Actions_ActuatorOnly::BL || action == Actions_ActuatorOnly::BR) {
        double angle = (action == Actions_ActuatorOnly::BR) ? -bent_link_angle : bent_link_angle;
        double cos_a = std::cos(angle);
        double sin_a = std::sin(angle);
        
        // 2D rotation in XY plane (around Z-axis)
        // [cos -sin] [ox]
        // [sin  cos] [oy]
        new_orientation[0] = cos_a * state.current_orientation[0] - sin_a * state.current_orientation[1];
        new_orientation[1] = sin_a * state.current_orientation[0] + cos_a * state.current_orientation[1];
        // Z component stays the same (we're rotating around Z)
    }
    
    // Increment the current link
    int new_current_link = state.current_link + 1;
    
    return CompactState_ActuatorOnly(
        std::move(new_link_states),
        new_current_link,
        new_position,
        new_orientation
    );
}

bool MSR_Actuator_Only::operator==(const MSR_Actuator_Only& other) const {
    // For actuator-only, compare based on end-effector pose, not individual link states
    // This dramatically reduces state space since we don't care about internal configuration
    if (actuator.current_link != other.actuator.current_link) {
        return false;
    }

    // Compare position (with small epsilon for floating point)
    const double epsilon = 1e-6;
    for (int i = 0; i < 3; ++i) {
        if (std::abs(current_position[i] - other.current_position[i]) > epsilon) {
            return false;
        }
    }

    // Compare orientation (with small epsilon for floating point)
    for (int i = 0; i < 3; ++i) {
        if (std::abs(current_orientation[i] - other.current_orientation[i]) > epsilon) {
            return false;
        }
    }

    return true;
}

std::size_t MSR_Actuator_Only::Hash::operator()(const MSR_Actuator_Only& robot) const {
    // Hash based on end-effector pose, not all link states
    // Round to reduce floating point sensitivity
    std::size_t hash = std::hash<int>()(robot.actuator.current_link);
    
    // Hash position (rounded to 0.01 units)
    for (int i = 0; i < 3; ++i) {
        int rounded_pos = static_cast<int>(std::round(robot.current_position[i] * 100.0));
        hash ^= std::hash<int>()(rounded_pos) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
    }
    
    // Hash orientation (rounded to 0.001)
    for (int i = 0; i < 3; ++i) {
        int rounded_orient = static_cast<int>(std::round(robot.current_orientation[i] * 1000.0));
        hash ^= std::hash<int>()(rounded_orient) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
    }

    return hash;
}

std::ostream& operator<<(std::ostream& os, MSR_Actuator_Only& robot) {
    robot.forward_kinematics();

    os << "MSR_Actuator_Only State:\n";
    os << "  Current Link (cursor): " << robot.get_current_link() << "/" << robot.number_of_links << "\n";

    auto [end_pos, transform, all_positions] = robot.forward_kinematics();
    os << "  End Effector Position: ["
       << end_pos[0] << ", "
       << end_pos[1] << ", "
       << end_pos[2] << "]\n";

    os << "  Links (" << robot.number_of_links << " total):\n";
    for (int i = 0; i < robot.number_of_links; ++i) {
        const LinkState& link = robot.links[i];
        os << "    Link " << i << ": " << link.get_state();
        if (i == robot.actuator.current_link) {
            os << " <-- next to actuate";
        } else if (i < robot.actuator.current_link) {
            os << " (actuated)";
        }
        os << "\n";
    }

    return os;
}
