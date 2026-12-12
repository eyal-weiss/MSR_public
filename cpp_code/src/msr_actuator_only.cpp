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
    CompactState_ActuatorOnly compact(static_cast<uint8_t>(number_of_links),
                                      actuator.current_link,
                                      current_position, current_orientation);

    for (int i = 0; i < number_of_links; ++i) {
        uint8_t state;
        switch (links[i].state) {
            case LinkStateEnum::E:  state = CompactState_MSR::LINK_E;  break;
            case LinkStateEnum::BR: state = CompactState_MSR::LINK_BR; break;
            case LinkStateEnum::BL: state = CompactState_MSR::LINK_BL; break;
            default:                state = CompactState_MSR::LINK_C;  break;
        }
        compact.setLinkState(i, state);
    }

    return compact;
}

MSR_Actuator_Only MSR_Actuator_Only::fromCompactState(const CompactState_ActuatorOnly& compact) {
    MSR_Actuator_Only robot;

    // Decode compact bitfield representation
    for (int i = 0; i < number_of_links && i < compact.num_links; ++i) {
        uint8_t state = compact.getLinkState(i);
        switch (state) {
            case CompactState_MSR::LINK_E:  robot.links[i].extend();     break;
            case CompactState_MSR::LINK_BR: robot.links[i].bend_right(); break;
            case CompactState_MSR::LINK_BL: robot.links[i].bend_left();  break;
            default:                        robot.links[i].contract();   break;
        }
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

    // Map action to link state and length delta
    uint8_t link_state;
    double link_length_delta;

    switch (action) {
        case Actions_ActuatorOnly::C:
            link_state = CompactState_MSR::LINK_C;
            link_length_delta = 0.0;  // C to C: no change
            break;
        case Actions_ActuatorOnly::E:
            link_state = CompactState_MSR::LINK_E;
            link_length_delta = 2.0 * ldyn;
            break;
        case Actions_ActuatorOnly::BL:
            link_state = CompactState_MSR::LINK_BL;
            link_length_delta = ldyn;
            break;
        case Actions_ActuatorOnly::BR:
            link_state = CompactState_MSR::LINK_BR;
            link_length_delta = ldyn;
            break;
        default:
            return state;
    }

    // Copy state and set the new link's bitfield
    CompactState_ActuatorOnly new_state = state;
    new_state.setLinkState(state.current_link, link_state);

    // Calculate new position by applying the delta in the current orientation direction
    new_state.current_position = {{
        state.current_position[0] + link_length_delta * state.current_orientation[0],
        state.current_position[1] + link_length_delta * state.current_orientation[1],
        state.current_position[2] + link_length_delta * state.current_orientation[2]
    }};

    // Calculate new orientation
    new_state.current_orientation = state.current_orientation;

    // For bent links, rotate the orientation around the Z-axis
    if (action == Actions_ActuatorOnly::BL || action == Actions_ActuatorOnly::BR) {
        double angle = (action == Actions_ActuatorOnly::BR) ? -bent_link_angle : bent_link_angle;
        double cos_a = std::cos(angle);
        double sin_a = std::sin(angle);

        new_state.current_orientation[0] = cos_a * state.current_orientation[0] - sin_a * state.current_orientation[1];
        new_state.current_orientation[1] = sin_a * state.current_orientation[0] + cos_a * state.current_orientation[1];
    }

    // Increment the current link
    new_state.current_link = state.current_link + 1;

    return new_state;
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

// ============================================================================
// CompactState_ActuatorOnly string conversion
// ============================================================================

std::string CompactState_ActuatorOnly::toLinkString() const {
    static const char* STATE_NAMES[] = {"C", "E", "BR", "BL"};
    std::string result;
    result.reserve(num_links * 3);
    for (int i = 0; i < num_links; ++i) {
        if (i > 0) result += ',';
        result += STATE_NAMES[getLinkState(i)];
    }
    return result;
}

void CompactState_ActuatorOnly::fromLinkString(const std::string& str) {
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

        size_t end = comma_pos;
        size_t colon_pos = str.find(':', pos);
        if (colon_pos != std::string::npos && colon_pos < comma_pos) {
            end = colon_pos;
        }

        size_t len = end - pos;
        uint8_t state = CompactState_MSR::LINK_C;
        if (len == 1) {
            char c = str[pos];
            if (c == 'E') state = CompactState_MSR::LINK_E;
        } else if (len == 2 && str[pos] == 'B') {
            if (str[pos + 1] == 'R') state = CompactState_MSR::LINK_BR;
            else if (str[pos + 1] == 'L') state = CompactState_MSR::LINK_BL;
        }

        setLinkState(link_idx, state);
        pos = comma_pos + 1;
        ++link_idx;
    }
}
