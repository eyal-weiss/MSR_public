#pragma once

#include "msr_kinematic_model.hpp"
#include <array>
#include <vector>
#include <string>
#include <iostream>

// Forward declaration
struct MotionPlannerConfig;

/**
 * @brief Enumeration of MSR Actuator-Only robot actions.
 *
 * This robot has no actuator movement - it applies actions sequentially to each link.
 * The actions correspond to the physical movements of the original MSR robot:
 *   C: Move forward by contracted link distance (cost = 0)
 *   E: Move forward by extended link distance
 *   BL: Bend left (same as original MSR robot)
 *   BR: Bend right (same as original MSR robot)
 */
enum class Actions_ActuatorOnly {
    C = 1,   // Contract - move forward by contracted link distance (cost = 0)
    E = 2,   // Extend - move forward by extended link distance
    BL = 3,  // Bend Left
    BR = 4   // Bend Right
};

/**
 * @brief Convert Actions_ActuatorOnly to string representation
 */
inline std::string toString(Actions_ActuatorOnly action) {
    switch (action) {
        case Actions_ActuatorOnly::C:  return "C";
        case Actions_ActuatorOnly::E:  return "E";
        case Actions_ActuatorOnly::BL: return "BL";
        case Actions_ActuatorOnly::BR: return "BR";
        default: return "UNKNOWN";
    }
}

// Stream output operator for Actions_ActuatorOnly
inline std::ostream& operator<<(std::ostream& os, Actions_ActuatorOnly action) {
    os << toString(action);
    return os;
}

/**
 * @brief Compact state representation for MSR_Actuator_Only.
 *
 * Stores minimal information needed to reconstruct the full robot state:
 * - link_bits: Bitfield representation of all link configurations (2 bits per link)
 * - num_links: Number of links in the robot
 * - current_link: Index of the current link being actuated (replaces actuator position)
 * - current_position: Current position [x, y, z] after actuating current_link-1 links
 * - current_orientation: Current orientation [ox, oy, oz] (unit vector)
 *
 * Position and orientation enable incremental updates without full forward kinematics.
 * Note: We don't need actuator_oriented_right since BL/BR actions explicitly specify direction.
 */
struct CompactState_ActuatorOnly {
    std::vector<uint64_t> link_bits;  // 2 bits per link, 32 links per word
    uint8_t num_links = 0;
    int current_link = 0;  // Which link will be actuated next (0 to number_of_links)
    std::array<double, 3> current_position{{0.0, 0.0, 0.0}};    // Position after actuating links 0..current_link-1
    std::array<double, 3> current_orientation{{1.0, 0.0, 0.0}}; // Orientation (unit vector)

    CompactState_ActuatorOnly() = default;

    CompactState_ActuatorOnly(uint8_t n_links, int link,
                             const std::array<double, 3>& pos = {{0.0, 0.0, 0.0}},
                             const std::array<double, 3>& orient = {{1.0, 0.0, 0.0}})
        : link_bits((n_links + 31) / 32, 0ULL), num_links(n_links),
          current_link(link), current_position(pos), current_orientation(orient) {}

    // Bitfield accessors (same encoding as CompactState_MSR)
    inline void setLinkState(int idx, uint8_t state) {
        int word = idx / 32;
        int bit = (idx % 32) * 2;
        link_bits[word] = (link_bits[word] & ~(3ULL << bit)) | (static_cast<uint64_t>(state) << bit);
    }

    inline uint8_t getLinkState(int idx) const {
        int word = idx / 32;
        int bit = (idx % 32) * 2;
        return static_cast<uint8_t>((link_bits[word] >> bit) & 3ULL);
    }

    // String conversion
    std::string toLinkString() const;
    void fromLinkString(const std::string& str);

    bool operator==(const CompactState_ActuatorOnly& other) const {
        return link_bits == other.link_bits &&
               num_links == other.num_links &&
               current_link == other.current_link;
        // Note: We don't compare position/orientation as they are derived from link_states
    }

    struct Hash {
        std::size_t operator()(const CompactState_ActuatorOnly& state) const {
            std::size_t h = 0;
            for (auto word : state.link_bits) {
                h ^= std::hash<uint64_t>{}(word) + 0x9e3779b9 + (h << 6) + (h >> 2);
            }
            h ^= std::hash<int>{}(state.current_link) + 0x9e3779b9 + (h << 6) + (h >> 2);
            return h;
        }
    };
};

/**
 * @brief MSR Actuator-Only Robot Model.
 *
 * This class inherits from MSR_Kinematic_Model and reuses its:
 * - Link states (LinkState with E, BR, BL, C)
 * - Forward kinematics
 * - Collision detection geometry (via get_vertices)
 * - Static parameters (ldyn, lstat, rmax, rmin, bent_link_angle)
 *
 * The key differences from MSR_Kinematic_Model:
 * 1. No actuator movement (MF, MB, O actions)
 * 2. Actions are applied sequentially - current_link advances after each action
 * 3. BL and BR are separate actions (not B + orientation)
 * 4. C action has cost 0, other actions have cost according to the cost function
 * 5. All 4 actions (C, E, BL, BR) are always valid until all links are actuated
 */
class MSR_Actuator_Only : public MSR_Kinematic_Model {
public:
    // Type aliases for this robot model
    using StateType = CompactState_ActuatorOnly;
    using ActionType = Actions_ActuatorOnly;

    // Instance members for current end effector position and orientation
    // Updated incrementally as actions are applied - avoids forward kinematics
    std::array<double, 3> current_position;
    std::array<double, 3> current_orientation;

    /**
     * @brief Default constructor.
     */
    MSR_Actuator_Only();

    /**
     * @brief Constructor from config.
     */
    explicit MSR_Actuator_Only(const MotionPlannerConfig& config);

    /**
     * @brief Copy constructor.
     */
    MSR_Actuator_Only(const MSR_Actuator_Only& other);

    /**
     * @brief Copy assignment operator.
     */
    MSR_Actuator_Only& operator=(const MSR_Actuator_Only& other);

    /**
     * @brief Get the current link being actuated.
     * Note: This uses the actuator's current_link as our "cursor" position.
     */
    int get_current_link() const { return actuator.current_link; }

    /**
     * @brief Get current end effector position (cached, no FK needed).
     */
    const std::array<double, 3>& get_current_position() const { return current_position; }

    /**
     * @brief Get current end effector orientation (cached, no FK needed).
     */
    const std::array<double, 3>& get_current_orientation() const { return current_orientation; }

    /**
     * @brief Apply action incrementally to compact state without full reconstruction.
     * 
     * This is much faster than fromCompactState + do_action + toCompactState.
     * Updates position and orientation based on the action's geometric effect.
     * 
     * @param state Current compact state
     * @param action Action to apply
     * @return New compact state after applying action
     */
    static CompactState_ActuatorOnly apply_action_incremental(
        const CompactState_ActuatorOnly& state, Actions_ActuatorOnly action);

    /**
     * @brief Convert robot state to compact representation.
     */
    CompactState_ActuatorOnly toCompactState() const;

    /**
     * @brief Reconstruct robot from compact state representation.
     */
    static MSR_Actuator_Only fromCompactState(const CompactState_ActuatorOnly& compact);

    /**
     * @brief Perform an action on the robot.
     *
     * After the action is applied to the current link, current_link advances.
     *
     * @param action The action to perform (C, E, BL, or BR)
     * @return true if action was successful (always true if current_link < number_of_links)
     */
    bool do_action(Actions_ActuatorOnly action);

    /**
     * @brief Get all valid actions for the current configuration.
     *
     * All 4 actions (C, E, BL, BR) are valid unless:
     * - All links have been actuated (current_link >= number_of_links)
     *
     * @return Vector of valid actions
     */
    std::vector<Actions_ActuatorOnly> get_valid_actions() const;

    /**
     * @brief Equality operator.
     */
    bool operator==(const MSR_Actuator_Only& other) const;

    /**
     * @brief Hash operator.
     */
    struct Hash {
        std::size_t operator()(const MSR_Actuator_Only& robot) const;
    };

    /**
     * @brief Stream output operator.
     */
    friend std::ostream& operator<<(std::ostream& os, MSR_Actuator_Only& robot);
};

// Specialize std::hash
namespace std {
    template<>
    struct hash<MSR_Actuator_Only> {
        std::size_t operator()(const MSR_Actuator_Only& robot) const {
            return MSR_Actuator_Only::Hash()(robot);
        }
    };

    template<>
    struct hash<CompactState_ActuatorOnly> {
        std::size_t operator()(const CompactState_ActuatorOnly& state) const {
            return CompactState_ActuatorOnly::Hash()(state);
        }
    };
}
