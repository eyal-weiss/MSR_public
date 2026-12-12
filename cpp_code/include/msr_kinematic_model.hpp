#pragma once

#include <array>
#include <cstdint>
#include <vector>
#include <string>
#include <tuple>
#include <iostream>

// Forward declaration
struct MotionPlannerConfig;

/**
 * @brief Enumeration of all possible MSR robot actions.
 *
 * Actions:
 *   B: Bend current link in actuator's orientation direction
 *   E: Extend current link
 *   C: Contract current link
 *   O: Orient (flip actuator orientation)
 *   MF: Move actuator forward to next link
 *   MB: Move actuator backward to previous link
 */
enum class Actions_MSR {
    B = 1,   // Bend
    E = 2,   // Extend
    C = 3,   // Contract
    O = 4,   // Orient
    MF = 5,  // Move Forward
    MB = 6   // Move Backward
};

/**
 * @brief Convert Actions_MSR to string representation
 * Free function that can be called as toString(action)
 */
inline std::string toString(Actions_MSR action) {
    switch (action) {
        case Actions_MSR::B:  return "B";
        case Actions_MSR::E:  return "E";
        case Actions_MSR::C:  return "C";
        case Actions_MSR::O:  return "O";
        case Actions_MSR::MF: return "MF";
        case Actions_MSR::MB: return "MB";
        default: return "UNKNOWN";
    }
}

/**
 * @brief Macro action structure for MSR robot.
 *
 * Encodes composite actions as sequences of primitive Actions_MSR.
 * This allows planning with higher-level actions that expand to multiple primitives.
 *
 * Encoding scheme:
 * - has_orient: true if action starts with Orient (O)
 * - motion_type: MF (5) or MB (6) for move actions, or B/E/C (1/2/3) for direct actuation
 * - repetitions: number of times to repeat motion_type (i)
 * - final_action: Bend (1), Extend (2), or Contract (3)
 *
 * Examples:
 * - "MF 3 times then Bend": has_orient=false, motion_type=5, repetitions=3, final_action=1
 *   Expands to: [MF, MF, MF, B]
 * - "O then MB 2 times then Extend": has_orient=true, motion_type=6, repetitions=2, final_action=2
 *   Expands to: [O, MB, MB, E]
 * - "Just Bend": has_orient=false, motion_type=1, repetitions=0, final_action=1
 *   Expands to: [B]
 *
 * Numeric encoding: [4 if has_orient][motion_type][repetitions]
 *
 * Usage example:
 * @code
 *   // Create a macro action: MF 3 times then Bend
 *   MacroActionMSR macro(false, 5, 3, 1);
 *   std::cout << macro << std::endl;  // Prints: MF(3)->B
 *
 *   // Expand to primitive actions
 *   auto primitives = macro.expand();  // Returns: [MF, MF, MF, B]
 *
 *   // Execute on robot
 *   for (auto action : primitives) {
 *       robot.do_action(action);
 *   }
 *
 *   // Generate all macro actions with max 5 repetitions
 *   auto all_macros = MacroActionHelper::generateAllMacroActions(5);
 * @endcode
 *
 * Action categories:
 * 1. Direct actions (3 total): B, E, C
 * 2. MF-based (max_reps * 3): MF(i)->B/E/C for i in [1, max_reps]
 * 3. MB-based (max_reps * 3): MB(i)->B/E/C for i in [1, max_reps]
 * 4. Orient+MF (max_reps * 3): O->MF(i)->B/E/C for i in [1, max_reps]
 * 5. Orient+MB (max_reps * 3): O->MB(i)->B/E/C for i in [1, max_reps]
 *
 * Total macro actions = 3 + 4 * max_reps * 3 = 3 + 12 * max_reps
 */
struct MacroActionMSR {
    bool has_orient;          // Does action start with Orient?
    int motion_type;          // 5=MF, 6=MB, 1=B, 2=E, 3=C
    int repetitions;          // Number of times to repeat motion_type
    int final_action;         // Final action: 1=B, 2=E, 3=C

    MacroActionMSR()
        : has_orient(false), motion_type(0), repetitions(0), final_action(0) {}

    MacroActionMSR(bool orient, int motion, int reps, int final)
        : has_orient(orient), motion_type(motion), repetitions(reps), final_action(final) {}

    /**
     * @brief Expand macro action into sequence of primitive actions
     * @return Vector of Actions_MSR to execute in order
     */
    std::vector<Actions_MSR> expand() const {
        std::vector<Actions_MSR> actions;

        // Add orient if needed
        if (has_orient) {
            actions.push_back(Actions_MSR::O);
        }

        // Add motion repetitions (MF or MB)
        if (motion_type == 5 || motion_type == 6) {
            Actions_MSR motion = (motion_type == 5) ? Actions_MSR::MF : Actions_MSR::MB;
            for (int i = 0; i < repetitions; ++i) {
                actions.push_back(motion);
            }
        }

        // Add final action (B, E, or C)
        if (final_action == 1) {
            actions.push_back(Actions_MSR::B);
        } else if (final_action == 2) {
            actions.push_back(Actions_MSR::E);
        } else if (final_action == 3) {
            actions.push_back(Actions_MSR::C);
        }

        return actions;
    }

    /**
     * @brief Get the number of primitive actions in this macro action
     * @return Total number of primitive actions when expanded
     */
    int getActionCount() const {
        int count = 0;

        if (has_orient) {
            count += 1;  // Orient action
        }

        if (motion_type == 5 || motion_type == 6) {
            count += repetitions;  // MF or MB repetitions
        }

        count += 1;  // Final action (B, E, or C)

        return count;
    }

    /**
     * @brief Calculate cost of macro action using the original uniform cost model
     *
     * Uses the same cost model as the original MSR planner:
     * each primitive action costs 1.0
     *
     * @return Total cost of the macro action
     */
    double getCost() const {
        // Original cost function: uniform cost of 1.0 per action
        return static_cast<double>(getActionCount());
    }

    /**
     * @brief Calculate cost of macro action with relative actuator cost
     *
     * Applies relative_move_actuator_cost multiplier to actuator actions (O, MF, MB).
     * Final actions (B, E, C) use the base move_cost.
     *
     * @param move_cost Base cost per action (default: 1.0)
     * @param relative_move_actuator_cost Multiplier for O, MF, MB actions (default: 1.0)
     * @return Total cost of the macro action
     */
    double getCost(double move_cost, double relative_move_actuator_cost) const {
        double cost = 0.0;

        // Orient action (if present) uses relative cost
        if (has_orient) {
            cost += move_cost * relative_move_actuator_cost;
        }

        // MF or MB repetitions use relative cost
        if (motion_type == 5 || motion_type == 6) {
            cost += repetitions * move_cost * relative_move_actuator_cost;
        }

        // Final action (B, E, or C) uses base move_cost
        cost += move_cost;

        return cost;
    }

    /**
     * @brief Convert to string representation
     */
    std::string toString() const {
        std::string result;

        if (has_orient) {
            result += "O->";
        }

        if (motion_type == 5) {
            result += "MF(" + std::to_string(repetitions) + ")->";
        } else if (motion_type == 6) {
            result += "MB(" + std::to_string(repetitions) + ")->";
        }

        if (final_action == 1) {
            result += "B";
        } else if (final_action == 2) {
            result += "E";
        } else if (final_action == 3) {
            result += "C";
        }

        return result;
    }

    /**
     * @brief Get numeric encoding: [4 if has_orient][motion_type][repetitions]
     */
    int getNumericEncoding() const {
        int encoding = 0;

        if (has_orient) {
            encoding += 4000;  // Orient in thousands place
        }

        encoding += motion_type * 100;  // Motion type in hundreds place
        encoding += repetitions;         // Repetitions in ones/tens place

        return encoding;
    }

    /**
     * @brief Create macro action from numeric encoding
     */
    static MacroActionMSR fromNumericEncoding(int encoding, int final_action) {
        bool has_orient = (encoding >= 4000);
        if (has_orient) {
            encoding -= 4000;
        }

        int motion_type = encoding / 100;
        int repetitions = encoding % 100;

        return MacroActionMSR(has_orient, motion_type, repetitions, final_action);
    }

    bool operator==(const MacroActionMSR& other) const {
        return has_orient == other.has_orient &&
               motion_type == other.motion_type &&
               repetitions == other.repetitions &&
               final_action == other.final_action;
    }
};

// Stream output operator for MacroActionMSR
inline std::ostream& operator<<(std::ostream& os, const MacroActionMSR& action) {
    os << action.toString();
    return os;
}

/**
 * @brief Helper functions for generating macro actions
 */
namespace MacroActionHelper {
    /**
     * @brief Generate all possible macro actions for a given max repetition count
     *
     * @param max_repetitions Maximum number of MF/MB repetitions
     * @return Vector of all possible macro actions
     */
    inline std::vector<MacroActionMSR> generateAllMacroActions(int max_repetitions) {
        std::vector<MacroActionMSR> actions;

        // For each final action (B=1, E=2, C=3)
        for (int final_action = 1; final_action <= 3; ++final_action) {

            // Without Orient
            // 1. Direct actions: Just B/E/C
            actions.emplace_back(false, final_action, 0, final_action);

            // 2. MF i times then B/E/C
            for (int i = 1; i <= max_repetitions; ++i) {
                actions.emplace_back(false, 5, i, final_action);
            }

            // 3. MB i times then B/E/C
            for (int i = 1; i <= max_repetitions; ++i) {
                actions.emplace_back(false, 6, i, final_action);
            }

            // With Orient
            // 4. O then MF i times then B/E/C
            for (int i = 1; i <= max_repetitions; ++i) {
                actions.emplace_back(true, 5, i, final_action);
            }

            // 5. O then MB i times then B/E/C
            for (int i = 1; i <= max_repetitions; ++i) {
                actions.emplace_back(true, 6, i, final_action);
            }
        }

        return actions;
    }

    /**
     * @brief Generate macro actions without Orient for a given max repetition count
     */
    inline std::vector<MacroActionMSR> generateMacroActionsNoOrient(int max_repetitions) {
        std::vector<MacroActionMSR> actions;

        for (int final_action = 1; final_action <= 3; ++final_action) {
            // Direct actions
            actions.emplace_back(false, final_action, 0, final_action);

            // MF i times then B/E/C
            for (int i = 1; i <= max_repetitions; ++i) {
                actions.emplace_back(false, 5, i, final_action);
            }

            // MB i times then B/E/C
            for (int i = 1; i <= max_repetitions; ++i) {
                actions.emplace_back(false, 6, i, final_action);
            }
        }

        return actions;
    }

    /**
     * @brief Generate macro actions with Orient for a given max repetition count
     */
    inline std::vector<MacroActionMSR> generateMacroActionsWithOrient(int max_repetitions) {
        std::vector<MacroActionMSR> actions;

        for (int final_action = 1; final_action <= 3; ++final_action) {
            // O then MF i times then B/E/C
            for (int i = 1; i <= max_repetitions; ++i) {
                actions.emplace_back(true, 5, i, final_action);
            }

            // O then MB i times then B/E/C
            for (int i = 1; i <= max_repetitions; ++i) {
                actions.emplace_back(true, 6, i, final_action);
            }
        }

        return actions;
    }
}

// Namespace with helper functions for Actions_MSR (for backward compatibility)
namespace ActionsMSRHelper {
    /**
     * @brief Convert Actions_MSR to string representation
     */
    inline std::string toString(Actions_MSR action) {
        return ::toString(action);  // Call the free function
    }
}

// Stream output operator for Actions_MSR
inline std::ostream& operator<<(std::ostream& os, Actions_MSR action) {
    os << toString(action);
    return os;
}

/**
 * @brief Compact state representation for MSR_Kinematic_Model (with actuator).
 *
 * Stores minimal information needed to reconstruct the full robot state:
 * - link_bits: Bitfield representation of all link configurations (2 bits per link)
 * - num_links: Number of links in the robot
 * - actuator_link: Current link position of actuator
 * - actuator_oriented_right: Actuator orientation (true = right, false = left)
 */
struct CompactState_MSR {
    std::vector<uint64_t> link_bits;  // 2 bits per link, 32 links per word
    uint8_t num_links = 0;
    int actuator_link = 0;
    bool actuator_oriented_right = true;

    // Link state constants (2 bits each)
    static constexpr uint8_t LINK_C  = 0;  // Contracted
    static constexpr uint8_t LINK_E  = 1;  // Extended
    static constexpr uint8_t LINK_BR = 2;  // Bent Right
    static constexpr uint8_t LINK_BL = 3;  // Bent Left

    // Mutable FK cache fields (not part of hash/equality — purely cached data)
    mutable std::array<double, 3> cached_tip_position = {0, 0, 0};
    mutable std::array<double, 3> cached_tip_orientation = {0, 0, 0};
    mutable bool has_cached_tip = false;

    CompactState_MSR() = default;

    CompactState_MSR(uint8_t n_links, int link, bool oriented_right)
        : link_bits((n_links + 31) / 32, 0ULL), num_links(n_links),
          actuator_link(link), actuator_oriented_right(oriented_right) {}

    // Bitfield accessors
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

    // String conversion (for output, debugging, visualization)
    std::string toLinkString() const;             // → "C,E,BR,BL,..."
    void fromLinkString(const std::string& str);  // parse "C,E,BR,..." or "C:0:0,E:0:0,..."

    bool operator==(const CompactState_MSR& other) const {
        return link_bits == other.link_bits &&
               num_links == other.num_links &&
               actuator_link == other.actuator_link &&
               actuator_oriented_right == other.actuator_oriented_right;
    }

    struct Hash {
        std::size_t operator()(const CompactState_MSR& state) const {
            std::size_t h = 0;
            for (auto word : state.link_bits) {
                h ^= std::hash<uint64_t>{}(word) + 0x9e3779b9 + (h << 6) + (h >> 2);
            }
            h ^= std::hash<int>{}(state.actuator_link) + 0x9e3779b9 + (h << 6) + (h >> 2);
            h ^= std::hash<bool>{}(state.actuator_oriented_right) + 0x9e3779b9 + (h << 6) + (h >> 2);
            return h;
        }
    };
};

/**
 * @brief Represents the pose (position and orientation) of a link.
 *
 * This class encapsulates the geometric pose information for a link,
 * including its position in 3D space, orientation as a unit vector,
 * and the link identifier.
 */
class LinkPose {
public:
    std::array<double, 3> position;     // Position of link base [x, y, z]
    std::array<double, 3> orientation;  // Unit vector orientation [x, y, z]
    int link_id;

    LinkPose(int id = -1)
        : position({0.0, 0.0, 0.0}), orientation({1.0, 0.0, 0.0}), link_id(id) {}

    LinkPose(const std::array<double, 3>& pos, const std::array<double, 3>& orient, int id = -1)
        : position(pos), orientation(orient), link_id(id) {}

    /**
     * @brief Generate discretized poses with different orientations at a given position.
     *
     * Creates a vector of LinkPose objects at the specified position with orientations
     * discretized from 0 to 2π in steps of (max_bends * bent_link_angle).
     * Treats orientation as 2D (z-axis is 0).
     *
     * @param position The position for all generated poses
     * @param max_bends Maximum bend angle multiplier for discretization step (default: 2)
     * @param link_id The link identifier for all generated poses
     * @return Vector of LinkPose objects with discretized orientations
     */
    static std::vector<LinkPose> generate_discretized_orientations(
        const std::array<double, 3>& position, int max_bends = 2, int link_id = -1);

    bool operator==(const LinkPose& other) const {
        return position == other.position &&
               orientation == other.orientation &&
               link_id == other.link_id;
    }

    bool operator!=(const LinkPose& other) const {
        return !(*this == other);
    }
};

/**
 * @brief Enum representing the discrete state of a link.
 */
enum class LinkStateEnum {
    C,   // Contracted (default state)
    E,   // Extended
    BR,  // Bent Right
    BL   // Bent Left
};

// Helper functions for LinkStateEnum
inline std::string toString(LinkStateEnum state) {
    switch (state) {
        case LinkStateEnum::E:  return "E";
        case LinkStateEnum::BR: return "BR";
        case LinkStateEnum::BL: return "BL";
        case LinkStateEnum::C:  return "C";
        default: return "C";
    }
}

inline LinkStateEnum stringToLinkState(const std::string& state_str) {
    if (state_str == "E") return LinkStateEnum::E;
    else if (state_str == "BR") return LinkStateEnum::BR;
    else if (state_str == "BL") return LinkStateEnum::BL;
    else return LinkStateEnum::C;
}

// Stream output operator for LinkStateEnum
inline std::ostream& operator<<(std::ostream& os, LinkStateEnum state) {
    os << toString(state);
    return os;
}

/**
 * @brief Represents the state of a single link in the robot.
 *
 * Each link can be in one of four states:
 * - Extended (E): Link is at maximum length
 * - Bent Right (BR): Link is bent to the right
 * - Bent Left (BL): Link is bent to the left
 * - Contracted (C): Link is at minimum length
 */
class LinkState {
public:
    LinkStateEnum state;

    // Pose (position, orientation, and link_id)
    // Public for performance-critical direct access
    LinkPose pose;

    LinkState(LinkStateEnum s = LinkStateEnum::C, int id = -1)
        : state(s), pose(id) {}

    // Constructor for backward compatibility with boolean parameters
    LinkState(bool extended, bool bent_right, bool bent_left, int id)
        : pose(id) {
        if (extended) state = LinkStateEnum::E;
        else if (bent_right) state = LinkStateEnum::BR;
        else if (bent_left) state = LinkStateEnum::BL;
        else state = LinkStateEnum::C;
    }

    /**
     * @brief Copy constructor.
     */
    LinkState(const LinkState& other)
        : state(other.state), pose(other.pose) {}

    /**
     * @brief Copy assignment operator.
     */
    LinkState& operator=(const LinkState& other) {
        if (this != &other) {
            state = other.state;
            pose = other.pose;
        }
        return *this;
    }

    // Convenience getters for accessing pose components
    inline const std::array<double, 3>& get_position() const { return pose.position; }
    inline const std::array<double, 3>& get_orientation() const { return pose.orientation; }
    inline int get_link_id() const { return pose.link_id; }

    // Convenience setters for modifying pose components
    inline void set_position(const std::array<double, 3>& pos) { pose.position = pos; }
    inline void set_orientation(const std::array<double, 3>& orient) { pose.orientation = orient; }
    inline void set_pose(const LinkPose& p) { pose = p; }

    void bend_right() {
        state = LinkStateEnum::BR;
    }

    void bend_left() {
        state = LinkStateEnum::BL;
    }

    void contract() {
        state = LinkStateEnum::C;
    }

    void extend() {
        state = LinkStateEnum::E;
    }

    std::string get_state() const {
        return toString(state);
    }

    LinkStateEnum get_state_enum() const {
        return state;
    }

    /**
     * @brief Get vertices for the link frustum for visualization/collision detection.
     * Uses the position and orientation stored in the link (set during forward kinematics).
     *
     * @return Vector of vertex positions [x, y, z]
     */
    std::vector<std::array<double, 3>> get_vertices() const;

    /**
     * @brief Get the radius of the link (max distance from centroid to vertices).
     *
     * @return Maximum distance from centroid to any vertex
     */
    double get_radius() const;

    bool operator==(const LinkState& other) const {
        return state == other.state &&
               get_link_id() == other.get_link_id();
    }
};

/**
 * @brief Simple actuator for MSR robot.
 *
 * The actuator controls which link is being actuated and in which orientation
 * (left or right). It maintains its current position (link number) and orientation.
 */
class MSR_Kinematic_Model;  // Forward declaration
class SimpleActuator {
public:
    int current_link;
    bool is_oriented_right;
    bool is_oriented_left;

    SimpleActuator(int initial_link = 0)
        : current_link(initial_link), is_oriented_right(true), is_oriented_left(false) {}

    /**
     * @brief Copy constructor.
     */
    SimpleActuator(const SimpleActuator& other)
        : current_link(other.current_link), is_oriented_right(other.is_oriented_right),
          is_oriented_left(other.is_oriented_left) {}

    /**
     * @brief Copy assignment operator.
     */
    SimpleActuator& operator=(const SimpleActuator& other) {
        if (this != &other) {
            current_link = other.current_link;
            is_oriented_right = other.is_oriented_right;
            is_oriented_left = other.is_oriented_left;
        }
        return *this;
    }

    void set_actuator_orientation_right() {
        is_oriented_right = true;
        is_oriented_left = false;
    }

    void set_actuator_orientation_left() {
        is_oriented_right = false;
        is_oriented_left = true;
    }

    /**
     * @brief Execute an action on the robot.
     *
     * @param action The action to perform
     * @param robot Pointer to the robot to act upon
     * @return true if action was successful, false otherwise
     */
    bool do_action(Actions_MSR action, MSR_Kinematic_Model* robot);
};

/**
 * @brief Static parameters class for Multi-Stable Robot (MSR) configuration.
 *
 * This class stores all physical and operational parameters used across
 * the MSR system including link dimensions, actuator properties, and
 * kinematic constraints. All members are static and shared across all instances.
 */
class MSR_Kinematic_Model {
public:
    // Type aliases to connect state and action types to this robot model
    using StateType = CompactState_MSR;
    using ActionType = Actions_MSR;

    // Static class parameters - shared across all instances
    static std::array<double, 3> initial_base_position;
    static int number_of_links;
    static double bent_link_angle;

    // Length parameters
    static double ldyn;   // Dynamic length component
    static double lstat;  // Static length component
    static double rmax;   // Maximum radius
    static double rmin;   // Minimum radius
    static double scale;  // Geometric scale factor

    // Precomputed link radii (for kinematic model only)
    // These are computed once during initialization since geometry is fixed
    static double contracted_link_radius;  // Radius for contracted state (C)
    static double extended_link_radius;    // Radius for extended states (E, BR, BL)

    // Precomputed inverse values for heuristic calculations
    static double inv_length_of_extension;  // Inverse of (2 * ldyn) for efficiency
    static double inv_bend_angle;           // Inverse of bent_link_angle for efficiency

    // are msr_parameters initialized?
    bool is_initialized = false;
    // Initial base orientation (stored as 3D vector for generality)
    static std::array<double, 3> initial_base_orientation;

    // Instance members - specific to each robot instance
    std::vector<LinkState> links;  // Collection of link states
    SimpleActuator actuator;        // Actuator controlling the robot
    bool isUpdated;                 // Flag indicating if forward kinematics is up-to-date
    std::array<double, 3> cached_end_position;  // Cached end effector position

    /**
     * @brief Constructor for MSR_Kinematic_Model.
     *
     * @param num_links Number of links to initialize (defaults to static number_of_links)
     */
    MSR_Kinematic_Model() : isUpdated(false), cached_end_position({0.0, 0.0, 0.0}) {

        // Initialize links with default contracted state
        links.reserve(number_of_links);
        for (int i = 0; i < number_of_links; ++i) {
            links.emplace_back(false, false, false, i);
        }
        actuator = SimpleActuator(0);
    }

    /**
     * @brief Constructor that accepts a MotionPlannerConfig and initializes the MSR accordingly.
     *
     * This constructor calls initialize() with the robot parameters from the config,
     * then creates a robot instance with the specified number of links.
     *
     * Example usage:
     * @code
     *   auto config = MotionPlannerConfig::fromJsonFile("scenario.json");
     *   MSR_Kinematic_Model robot(config);
     * @endcode
     *
     * @param config Configuration containing robot parameters
     */
    explicit MSR_Kinematic_Model(const MotionPlannerConfig& config);

    /**
     * @brief Copy constructor.
     *
     * @param other The robot to copy from
     */
    MSR_Kinematic_Model(const MSR_Kinematic_Model& other)
        : links(other.links), actuator(other.actuator), isUpdated(other.isUpdated),
          cached_end_position(other.cached_end_position) {}

    /**
     * @brief Copy assignment operator.
     *
     * @param other The robot to copy from
     * @return Reference to this robot
     */
    MSR_Kinematic_Model& operator=(const MSR_Kinematic_Model& other) {
        if (this != &other) {
            links = other.links;
            actuator = other.actuator;
            isUpdated = other.isUpdated;
            cached_end_position = other.cached_end_position;
        }
        return *this;
    }

    /**
     * @brief Get the current link where actuator is positioned.
     */
    int current_link() const {
        return actuator.current_link;
    }

    /**
     * @brief Get the number of links in the robot.
     */
    int get_num_links() const {
        return static_cast<int>(links.size());
    }

    /**
     * @brief Set link states from vector of strings.
     *
     * @param link_states Vector of state strings ("E", "BR", "BL", "C")
     */
    void set_link_states(const std::vector<std::string>& link_states);

    /**
     * @brief Get link states as vector of strings.
     *
     * @return Vector of state strings ("E", "BR", "BL", "C")
     */
    std::vector<std::string> get_link_states() const;

    /**
     * @brief Get link states as cache strings (for collision cache).
     *
     * @return Vector of cache strings for all links
     */
    std::vector<std::string> get_link_states_cache_strings() const;

    /**
     * @brief Get configuration up to a specific link index.
     *
     * @param link_index Index up to which to get configuration (-1 for all links)
     * @return Vector of state strings up to link_index
     */
    std::vector<std::string> get_configuration(int link_index = -1) const;

    /**
     * @brief Get configuration as cache strings (for collision cache).
     *
     * @param link_index Index up to which to get configuration (-1 for all links)
     * @return Vector of cache strings up to link_index
     */
    std::vector<std::string> get_configuration_cache_strings(int link_index = -1) const;

    /**
     * @brief Convert robot state to compact representation (memory-efficient).
     *
     * Serializes link states, actuator position, and orientation into a compact struct.
     *
     * @return CompactState_MSR containing minimal state information
     */
    CompactState_MSR toCompactState() const;

    /**
     * @brief Reconstruct robot from compact state representation.
     *
     * Creates a new robot instance from serialized compact state.
     *
     * @param compact The compact state to deserialize
     * @return MSR_Kinematic_Model robot reconstructed from compact state
     */
    static MSR_Kinematic_Model fromCompactState(const CompactState_MSR& compact);

    /**
     * @brief Compute forward kinematics for the robot.
     *
     * @param link_number Link up to which to compute kinematics (-1 for all links)
     * @return Tuple of (end_position, transformation_matrix_4x4, all_link_positions)
     *         transformation_matrix_4x4 is a 4x4 homogeneous transformation matrix
     */
    std::tuple<std::array<double, 3>, std::vector<std::array<double, 4>>, std::vector<std::array<double, 3>>>
    forward_kinematics(int link_number = -1);

    /**
     * @brief Ensure forward kinematics is up-to-date.
     *
     * Calls forward_kinematics() only if isUpdated is false.
     */
    void ensure_updated() {
        if (!isUpdated) {
            forward_kinematics();
        }
    }

    /**
     * @brief Get the end effector position (ensures kinematics is up-to-date first).
     *
     * @return End effector position [x, y, z]
     */
    std::array<double, 3> get_end_position() {
        ensure_updated();
        return cached_end_position;
    }

    /**
     * @brief Get pose of a specific link from robot state.
     *
     * @param link_id Link ID to get pose for (-1 for end effector)
     * @return LinkPose of the specified link
     */
    LinkPose get_link_pose(int link_id = -1) const;

    /**
     * @brief Perform an action on the robot.
     *
     * @param action The action to perform
     * @return true if action was successful
     */
    bool do_action(Actions_MSR action) {
        return actuator.do_action(action, this);
    }

    /**
     * @brief Perform a macro action on the robot.
     *
     * Expands the macro action into primitive actions and executes them sequentially.
     * If any primitive action fails, the function stops and returns false.
     *
     * @param macro_action The macro action to perform
     * @return true if all primitive actions were successful, false otherwise
     */
    bool do_action(const MacroActionMSR& macro_action) {
        // Expand macro action into primitive actions
        auto primitive_actions = macro_action.expand();

        // Execute each primitive action sequentially
        for (const auto& action : primitive_actions) {
            if (!do_action(action)) {
                // If any action fails, return false
                return false;
            }
        }

        // All actions succeeded
        return true;
    }

    /**
     * @brief Get all valid actions for the current robot configuration.
     *
     * @return Vector of valid Actions_MSR that can be performed
     */
    std::vector<Actions_MSR> get_valid_actions() const;

    /**
     * @brief Equality operator for robot states.
     */
    bool operator==(const MSR_Kinematic_Model& other) const {
        if (links.size() != other.links.size()) return false;
        if (actuator.current_link != other.actuator.current_link) return false;
        if (actuator.is_oriented_right != other.actuator.is_oriented_right) return false;

        for (size_t i = 0; i < links.size(); ++i) {
            if (!(links[i] == other.links[i])) return false;
        }
        return true;
    }

    /**
     * @brief Hash operator for robot states.
     */
    struct Hash {
        std::size_t operator()(const MSR_Kinematic_Model& robot) const {
            std::size_t hash = 0;
            for (const auto& link : robot.links) {
                hash ^= std::hash<int>()(static_cast<int>(link.state)) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
            }
            hash ^= std::hash<int>()(robot.actuator.current_link) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
            hash ^= std::hash<bool>()(robot.actuator.is_oriented_right) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
            return hash;
        }
    };

    /**
     * @brief Initialize static MSR parameters with given configuration.
     *
     * @param num_links Total number of links in the robot
     * @param bent_angle Angle of bend in radians
     * @param l_dyn Dynamic length component
     * @param l_stat Static length component
     * @param r_max Maximum radius
     * @param r_min Minimum radius
     * @param init_base_orient Initial base orientation [x, y, z]
     * @param scale_factor Geometric scale factor applied to all dimensions
     */
    static void initialize(
        const std::array<double, 3>& init_base_pos = {0.0, 0.0, 0.0},
        int num_links = 30,
        double bent_angle = 0.174533,  // ~10 degrees in radians
        double l_dyn = 15.0,
        double l_stat = 25.0,
        double r_max = 10.0,
        double r_min = 5.0,
        const std::array<double, 3>& init_base_orient = {0.0, 0.0, 0.0},
        double scale_factor = 1.0
    );

    /**
     * @brief Stream output operator for printing robot state
     */
    friend std::ostream& operator<<(std::ostream& os, MSR_Kinematic_Model& robot);
};

// Specialize std::hash for MSR_Kinematic_Model and CompactState_MSR
namespace std {
    template<>
    struct hash<MSR_Kinematic_Model> {
        std::size_t operator()(const MSR_Kinematic_Model& robot) const {
            return MSR_Kinematic_Model::Hash()(robot);
        }
    };

    template<>
    struct hash<CompactState_MSR> {
        std::size_t operator()(const CompactState_MSR& state) const {
            return CompactState_MSR::Hash()(state);
        }
    };
}

