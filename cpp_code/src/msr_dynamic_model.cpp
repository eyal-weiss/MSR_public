#include "msr_dynamic_model.hpp"
#include "motion_planner.hpp"
#include <iostream>
#include <sstream>
#include <string>
#include <cmath>

// ============================================================================
// msr_dynamics_query Implementation
// ============================================================================

msr_dynamics_query::msr_dynamics_query() {}
msr_dynamics_query::~msr_dynamics_query() {}

MSR_Dynamic_Model msr_dynamics_query::get_query(MSR_Dynamic_Model const& previous_state, const Actions_MSR action) {
    // Convert state to compact representation
    CompactState_MSR compact = previous_state.toCompactState();

    // Convert action to string
    std::string action_str = toString(action);

    // Output query to stdout using pipe delimiter
    // Format: DYNAMICS_QUERY: <link_states>|<actuator_link>|<actuator_oriented_right>|<action>
    std::cout << "DYNAMICS_QUERY: "
              << compact.toLinkString() << "|"
              << compact.actuator_link << "|"
              << (compact.actuator_oriented_right ? "1" : "0") << "|"
              << action_str << std::endl;
    std::cout.flush();

    // Read response from stdin
    // Format: <link_states>|<actuator_link>|<actuator_oriented_right>
    std::string response_line;
    std::getline(std::cin, response_line);

    // Parse response using pipe delimiter
    std::istringstream iss(response_line);
    std::string response_link_states;
    std::string actuator_link_str;
    std::string oriented_right_str;

    std::getline(iss, response_link_states, '|');
    std::getline(iss, actuator_link_str, '|');
    std::getline(iss, oriented_right_str, '|');

    // Convert strings to appropriate types
    int response_actuator_link = std::stoi(actuator_link_str);
    bool response_oriented_right = (oriented_right_str == "1");

    // Construct CompactState_MSR from response string
    CompactState_MSR response_compact;
    response_compact.fromLinkString(response_link_states);
    response_compact.actuator_link = response_actuator_link;
    response_compact.actuator_oriented_right = response_oriented_right;

    // Convert back to MSR_Dynamic_Model and return
    return MSR_Dynamic_Model::fromCompactState(response_compact);
}

MSR_Dynamic_Model msr_dynamics_query::get_query() {
    // Output state query to stdout with no parameters
    // Format: DYNAMICS_QUERY_STATE:
    std::cout << "DYNAMICS_QUERY_STATE:" << std::endl;
    std::cout.flush();

    // Read response from stdin
    // Format: <link_states>|<actuator_link>|<actuator_oriented_right>
    std::string response_line;
    std::getline(std::cin, response_line);

    // Parse response using pipe delimiter
    std::istringstream iss(response_line);
    std::string response_link_states;
    std::string actuator_link_str;
    std::string oriented_right_str;

    std::getline(iss, response_link_states, '|');
    std::getline(iss, actuator_link_str, '|');
    std::getline(iss, oriented_right_str, '|');

    // Convert strings to appropriate types
    int response_actuator_link = std::stoi(actuator_link_str);
    bool response_oriented_right = (oriented_right_str == "1");

    // Construct CompactState_MSR from response string
    CompactState_MSR response_compact;
    response_compact.fromLinkString(response_link_states);
    response_compact.actuator_link = response_actuator_link;
    response_compact.actuator_oriented_right = response_oriented_right;

    // Convert back to MSR_Dynamic_Model and return
    return MSR_Dynamic_Model::fromCompactState(response_compact);
}

// ============================================================================
// MSR_Dynamic_Model Implementation
// ============================================================================

MSR_Dynamic_Model::MSR_Dynamic_Model() : MSR_Kinematic_Model() {
    dynamics_query_ = nullptr;
    query_obj_ = nullptr;
    use_dynamics_ = true;
    // Initialize delta vectors to match number of links
    delta_lengths_.resize(number_of_links, 0);
    delta_orientations_.resize(number_of_links, 0.0);
}

MSR_Dynamic_Model::MSR_Dynamic_Model(const MotionPlannerConfig& config)
    : MSR_Kinematic_Model(config) {
    dynamics_query_ = nullptr;
    query_obj_ = nullptr;
    use_dynamics_ = true;
    // Initialize delta vectors to match number of links
    delta_lengths_.resize(config.number_of_links, 0);
    delta_orientations_.resize(config.number_of_links, 0.0);
}

MSR_Dynamic_Model::MSR_Dynamic_Model(const MotionPlannerConfig& config, DynamicsQueryFn query_fn)
    : MSR_Kinematic_Model(config) {
    dynamics_query_ = query_fn;
    query_obj_ = nullptr;
    use_dynamics_ = true;
    // Initialize delta vectors to match number of links
    delta_lengths_.resize(config.number_of_links, 0);
    delta_orientations_.resize(config.number_of_links, 0.0);
}

void MSR_Dynamic_Model::setDynamicsQuery(DynamicsQueryFn callback) {
    dynamics_query_ = callback;
}

MSR_Dynamic_Model::DynamicsQueryFn MSR_Dynamic_Model::getDynamicsQuery() const {
    return dynamics_query_;
}

void MSR_Dynamic_Model::setDynamicsQueryObject(std::shared_ptr<msr_dynamics_query> query_obj) {
    query_obj_ = query_obj;
}

std::shared_ptr<msr_dynamics_query> MSR_Dynamic_Model::getDynamicsQueryObject() const {
    return query_obj_;
}

bool MSR_Dynamic_Model::do_action(Actions_MSR action) {
    // If dynamics query is not set or disabled, fall back to kinematic model
    if (!use_dynamics_) {
        return MSR_Kinematic_Model::do_action(action);
    }

    // Prefer using query_obj_ if available
    if (query_obj_) {
        // Use msr_dynamics_query object - it now returns MSR_Dynamic_Model
        MSR_Dynamic_Model result = query_obj_->get_query(*this, action);
        
        // Update this robot with the result (copy all link states and actuator)
        this->links = result.links;
        this->actuator = result.actuator;
        this->isUpdated = false;  // Mark kinematics as outdated
        
        return true;
    }
    
    // Fall back to callback if available
    if (dynamics_query_) {
        // Get current compact state
        CompactState_MSR current_state = toCompactState();

        // Call dynamics query callback
        CompactState_MSR new_state = dynamics_query_(
            current_state.toLinkString(),
            current_state.actuator_link,
            current_state.actuator_oriented_right,
            action
        );

        // Update this robot with the new state
        *this = MSR_Dynamic_Model::fromCompactState(new_state);

        return true;
    }
    
    // No dynamics query available, fall back to kinematic model
    return MSR_Kinematic_Model::do_action(action);
}

MSR_Dynamic_Model MSR_Dynamic_Model::fromCompactState(const CompactState_MSR& compact) {
    MSR_Dynamic_Model dynamic;

    // Decode compact bitfield representation (discrete states only, zero deltas)
    for (size_t i = 0; i < dynamic.links.size() && i < compact.num_links; ++i) {
        uint8_t state = compact.getLinkState(static_cast<int>(i));
        switch (state) {
            case CompactState_MSR::LINK_E:  dynamic.links[i].extend();     break;
            case CompactState_MSR::LINK_BR: dynamic.links[i].bend_right(); break;
            case CompactState_MSR::LINK_BL: dynamic.links[i].bend_left();  break;
            default:                        dynamic.links[i].contract();   break;
        }
        dynamic.delta_lengths_[i] = 0;
        dynamic.delta_orientations_[i] = 0.0;
    }

    // Set actuator state
    dynamic.actuator.current_link = compact.actuator_link;
    dynamic.actuator.is_oriented_right = compact.actuator_oriented_right;
    dynamic.actuator.is_oriented_left = !compact.actuator_oriented_right;

    // Mark as needing kinematics update
    dynamic.isUpdated = false;

    return dynamic;
}

MSR_Dynamic_Model MSR_Dynamic_Model::copy() const {
    return MSR_Dynamic_Model(*this);
}

CompactState_MSR MSR_Dynamic_Model::toCompactState() const {
    // Store discrete states in bitfield (deltas remain in MSR_Dynamic_Model vectors)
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

std::vector<LinkStateInfo_Dynamic> MSR_Dynamic_Model::get_link_states_dynamic() const {
    std::vector<LinkStateInfo_Dynamic> states;
    states.reserve(links.size());
    for (size_t i = 0; i < links.size(); ++i) {
        std::string basic = links[i].get_state();
        states.emplace_back(basic, delta_lengths_[i], delta_orientations_[i]);
    }
    return states;
}

void MSR_Dynamic_Model::set_link_states_dynamic(const std::vector<LinkStateInfo_Dynamic>& link_states) {
    // Set discrete states using parent method
    std::vector<std::string> basic_states;
    basic_states.reserve(link_states.size());
    for (const auto& state : link_states) {
        basic_states.emplace_back(state.state);
    }
    MSR_Kinematic_Model::set_link_states(basic_states);

    // Set delta values
    for (size_t i = 0; i < link_states.size() && i < delta_lengths_.size(); ++i) {
        delta_lengths_[i] = link_states[i].delta_length;
        delta_orientations_[i] = link_states[i].delta_orientation;
    }
}

std::vector<std::pair<int, double>> MSR_Dynamic_Model::get_deltas() const {
    std::vector<std::pair<int, double>> deltas;
    deltas.reserve(delta_lengths_.size());
    for (size_t i = 0; i < delta_lengths_.size(); ++i) {
        deltas.emplace_back(delta_lengths_[i], delta_orientations_[i]);
    }
    return deltas;
}

void MSR_Dynamic_Model::set_deltas(const std::vector<std::pair<int, double>>& deltas) {
    for (size_t i = 0; i < deltas.size() && i < delta_lengths_.size(); ++i) {
        delta_lengths_[i] = deltas[i].first;
        delta_orientations_[i] = deltas[i].second;
    }
    isUpdated = false;  // Mark kinematics as outdated
}

std::tuple<std::array<double, 3>, std::vector<std::array<double, 4>>, std::vector<std::array<double, 3>>>
MSR_Dynamic_Model::forward_kinematics(int link_number) {
    // Use cached values from dynamic model if already updated
    // The dynamic model receives complete state information from ROS service
    // including positions and deltas, so we use that data directly
    
    if (link_number == -1) {
        link_number = static_cast<int>(links.size()) - 1;
    }

    std::array<double, 3> current_position = initial_base_position;
    double current_angle = 0.0;

    std::vector<std::array<double, 3>> all_link_positions;
    all_link_positions.push_back(current_position);

    double lstat_scaled = lstat;
    double ldyn_scaled = ldyn;

    for (int i = 0; i <= link_number && i < static_cast<int>(links.size()); ++i) {
        LinkState& link = links[i];

        // Store the position and orientation for this link BEFORE moving
        link.set_position(current_position);
        link.set_orientation({std::cos(current_angle), std::sin(current_angle), 0.0});

        // Calculate base length for this link based on its discrete state
        double link_length = 0.0;
        double angle_change = 0.0;

        switch (link.state) {
            case LinkStateEnum::E:
                link_length = ldyn_scaled + lstat_scaled;
                break;
            case LinkStateEnum::BL:
                link_length = lstat_scaled;
                angle_change = bent_link_angle;
                break;
            case LinkStateEnum::BR:
                link_length = lstat_scaled;
                angle_change = -bent_link_angle;
                break;
            case LinkStateEnum::C:
            default:
                link_length = lstat_scaled - ldyn_scaled;
                break;
        }

        // Add delta values from dynamic model
        // These deltas represent deviations from ideal kinematic positions
        // and are provided by the dynamic simulation (ROS service)
        link_length += delta_lengths_[i];
        angle_change += delta_orientations_[i];

        // Update position based on total length
        current_position[0] += link_length * std::cos(current_angle);
        current_position[1] += link_length * std::sin(current_angle);

        // Update angle
        current_angle += angle_change;

        all_link_positions.push_back(current_position);
    }

    // Create 4x4 transformation matrix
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
