#pragma once

#include "msr_kinematic_model.hpp"
#include <functional>
#include <memory>
#include <vector>

// Forward declarations
class MSR_Dynamic_Model;

/**
 * @brief Dynamics query interface for MSR robot.
 *
 * This class provides an interface to query the dynamics model via Python.
 * It converts robot states to/from compact representations and communicates
 * with Python through stdin/stdout.
 */
class msr_dynamics_query {
public:
    msr_dynamics_query();
    ~msr_dynamics_query();

    /**
     * @brief Query the dynamics model for the next state.
     *
     * Sends the current state and action to Python, which computes and returns
     * the resulting state after applying the action.
     *
     * @param previous_state Current robot state
     * @param action Action to apply
     * @return MSR_Dynamic_Model representing the next state
     */
    MSR_Dynamic_Model get_query(MSR_Dynamic_Model const& previous_state, const Actions_MSR action);

    /**
     * @brief Query the current state from Python.
     *
     * Sends a state query to Python without any parameters, which returns
     * the current robot state maintained by the Python dynamics model.
     *
     * @return MSR_Dynamic_Model representing the current state
     */
    MSR_Dynamic_Model get_query();
};

/**
 * @brief Extended state information for dynamic model (includes delta values).
 */
struct LinkStateInfo_Dynamic {
    std::string state;          // "E", "BR", "BL", or "C"
    int delta_length;           // Length adjustment
    double delta_orientation;   // Orientation adjustment

    LinkStateInfo_Dynamic(const std::string& s = "C", int d_len = 0, double d_orient = 0.0)
        : state(s), delta_length(d_len), delta_orientation(d_orient) {}

    bool operator==(const LinkStateInfo_Dynamic& other) const {
        return state == other.state &&
               delta_length == other.delta_length &&
               delta_orientation == other.delta_orientation;
    }

    bool operator!=(const LinkStateInfo_Dynamic& other) const {
        return !(*this == other);
    }

    // Serialize to compact string format for caching: "state:dlen:dorient"
    std::string to_cache_string() const {
        return state + ":" + std::to_string(delta_length) + ":" + std::to_string(delta_orientation);
    }
};

// Stream output operator for LinkStateInfo_Dynamic
inline std::ostream& operator<<(std::ostream& os, const LinkStateInfo_Dynamic& info) {
    os << "(" << info.state << ", " << info.delta_length << ", " << info.delta_orientation << ")";
    return os;
}

/**
 * @brief Dynamic model for MSR that extends kinematic model with dynamics simulation
 * 
 * Inherits from MSR_Kinematic_Model and adds:
 * - Delta tracking for link states (length and orientation deltas)
 * - Dynamics query for action execution
 * - Forward kinematics that accounts for deltas
 */
class MSR_Dynamic_Model : public MSR_Kinematic_Model {
public:
    using StateType = CompactState_MSR;
    using ActionType = Actions_MSR;

    /**
     * @brief Dynamics query callback function
     * Takes (link_states, actuator_link, actuator_oriented_right, action) -> new state
     */
    using DynamicsQueryFn = std::function<CompactState_MSR(
        const std::string&,  // link_states
        int,                 // actuator_link
        bool,                // actuator_oriented_right
        Actions_MSR          // action
    )>;

    /**
     * @brief Default constructor
     */
    MSR_Dynamic_Model();

    /**
     * @brief Construct from JSON configuration
     */
    explicit MSR_Dynamic_Model(const MotionPlannerConfig& config);

    /**
     * @brief Construct with dynamics query callback
     */
    MSR_Dynamic_Model(const MotionPlannerConfig& config, DynamicsQueryFn query_fn);

    /**
     * @brief Copy constructor
     */
    MSR_Dynamic_Model(const MSR_Dynamic_Model& other) = default;

    /**
     * @brief Assignment operator
     */
    MSR_Dynamic_Model& operator=(const MSR_Dynamic_Model& other) = default;

    /**
     * @brief Set the dynamics query callback
     */
    void setDynamicsQuery(DynamicsQueryFn callback);

    /**
     * @brief Get the dynamics query callback
     */
    DynamicsQueryFn getDynamicsQuery() const;

    /**
     * @brief Set the dynamics query object (uses msr_dynamics_query)
     */
    void setDynamicsQueryObject(std::shared_ptr<msr_dynamics_query> query_obj);

    /**
     * @brief Get the dynamics query object
     */
    std::shared_ptr<msr_dynamics_query> getDynamicsQueryObject() const;

    /**
     * @brief Execute an action using dynamics simulation
     * Uses dynamics query if available, otherwise falls back to kinematic model
     */
    bool do_action(Actions_MSR action);

    /**
     * @brief Create dynamic model from compact state
     */
    static MSR_Dynamic_Model fromCompactState(const CompactState_MSR& compact);

    /**
     * @brief Copy method for deep copying
     */
    MSR_Dynamic_Model copy() const;

    /**
     * @brief Get the number of links in the robot.
     */
    int get_num_links() const {
        return static_cast<int>(links.size());
    }

    /**
     * @brief Override toCompactState to include delta values
     */
    CompactState_MSR toCompactState() const;

    /**
     * @brief Get link states with delta values
     */
    std::vector<LinkStateInfo_Dynamic> get_link_states_dynamic() const;

    /**
     * @brief Set link states with delta values
     */
    void set_link_states_dynamic(const std::vector<LinkStateInfo_Dynamic>& link_states);

    /**
     * @brief Get delta values for all links
     */
    std::vector<std::pair<int, double>> get_deltas() const;

    /**
     * @brief Set delta values for all links
     */
    void set_deltas(const std::vector<std::pair<int, double>>& deltas);

    /**
     * @brief Override forward kinematics to account for deltas
     */
    std::tuple<std::array<double, 3>, std::vector<std::array<double, 4>>, std::vector<std::array<double, 3>>>
    forward_kinematics(int link_number = -1);

private:
    DynamicsQueryFn dynamics_query_;             // Callback for dynamics simulation
    std::shared_ptr<msr_dynamics_query> query_obj_;  // Dynamics query object
    bool use_dynamics_ = true;                   // Flag to enable/disable dynamics queries

    // Delta values for each link (length, orientation)
    std::vector<int> delta_lengths_;
    std::vector<double> delta_orientations_;
};
