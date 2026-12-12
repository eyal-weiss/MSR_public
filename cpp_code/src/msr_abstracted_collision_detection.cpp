#include "msr_abstracted_collision_detection.hpp"
#include "msr_dynamic_model.hpp"
#include "collision_detection.hpp"  // For cache flags
#include <random>
#include <algorithm>

template<typename RobotType>
MSRAbstractedCollisionDetection<RobotType>::MSRAbstractedCollisionDetection(
    const ObstacleList& obstacles,
    const std::array<double, 4>& borders,
    double clearance,
    int num_links_to_check,
    bool check_end_effector,
    bool randomly_select_link,
    bool disable_link_selection_cache,
    bool enable_collision_cache,
    bool reselect_links_every_call,
    unsigned int random_seed)
    : MSRCollisionDetection<RobotType>(obstacles, borders, clearance, enable_collision_cache),
      num_links_to_check_(num_links_to_check),
      check_end_effector_(check_end_effector),
      randomly_select_link_(randomly_select_link),
      disable_link_selection_cache_(disable_link_selection_cache),
      reselect_links_every_call_(reselect_links_every_call),
      rng_(random_seed)  // Use provided seed instead of random_device
{
    // Mark as abstracted - can only cache collisions, not non-collisions
    this->set_is_abstracted(true);
}

template<typename RobotType>
MSRAbstractedCollisionDetection<RobotType>::MSRAbstractedCollisionDetection(
    const ObstacleGrid& obstacle_grid,
    int num_links_to_check,
    bool check_end_effector,
    bool randomly_select_link,
    bool disable_link_selection_cache,
    bool enable_collision_cache,
    bool reselect_links_every_call,
    unsigned int random_seed)
    : MSRCollisionDetection<RobotType>(obstacle_grid, enable_collision_cache),
      num_links_to_check_(num_links_to_check),
      check_end_effector_(check_end_effector),
      randomly_select_link_(randomly_select_link),
      disable_link_selection_cache_(disable_link_selection_cache),
      reselect_links_every_call_(reselect_links_every_call),
      rng_(random_seed)  // Use provided seed instead of random_device
{
    // Mark as abstracted - can only cache collisions, not non-collisions
    this->set_is_abstracted(true);
}

template<typename RobotType>
template<typename OtherRobotType>
MSRAbstractedCollisionDetection<RobotType>::MSRAbstractedCollisionDetection(
    const MSRCollisionDetection<OtherRobotType>& other,
    int num_links_to_check,
    bool check_end_effector,
    bool randomly_select_link,
    bool disable_link_selection_cache,
    bool enable_collision_cache,
    bool reselect_links_every_call,
    unsigned int random_seed)
    : MSRCollisionDetection<RobotType>(other, enable_collision_cache),
      num_links_to_check_(num_links_to_check),
      check_end_effector_(check_end_effector),
      randomly_select_link_(randomly_select_link),
      disable_link_selection_cache_(disable_link_selection_cache),
      reselect_links_every_call_(reselect_links_every_call),
      rng_(random_seed)  // Use provided seed instead of random_device
{
    // Mark as abstracted - can only cache collisions, not non-collisions
    this->set_is_abstracted(true);
}

template<typename RobotType>
void MSRAbstractedCollisionDetection<RobotType>::set_num_links_to_check(int num_links) {
    num_links_to_check_ = num_links;
    // Clear link selection cache when parameters change
    link_selection_cache_.clear();
}

template<typename RobotType>
void MSRAbstractedCollisionDetection<RobotType>::set_check_end_effector(bool check) {
    check_end_effector_ = check;
    // Clear link selection cache when parameters change
    link_selection_cache_.clear();
}

template<typename RobotType>
void MSRAbstractedCollisionDetection<RobotType>::set_randomly_select_link(bool random) {
    randomly_select_link_ = random;
    // Clear link selection cache when parameters change
    link_selection_cache_.clear();
}

template<typename RobotType>
size_t MSRAbstractedCollisionDetection<RobotType>::compute_state_hash(const RobotType& state) const {
    // Hash the link states to create a deterministic hash for the robot configuration
    size_t hash = 0;
    const auto& link_states = state.get_link_states();

    for (const auto& link_state : link_states) {
        // Combine link state string hash
        hash ^= std::hash<std::string>{}(link_state) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
    }

    return hash;
}

template<typename RobotType>
std::vector<int> MSRAbstractedCollisionDetection<RobotType>::select_links_to_check(const RobotType& state) {
    // If reselect_links_every_call is enabled, select new random links each time (efficiently)
    if (reselect_links_every_call_ && randomly_select_link_) {
        int total_links = state.get_num_links();
        
        // If checking all links, return all
        if (num_links_to_check_ <= 0 || num_links_to_check_ >= total_links) {
            std::vector<int> all_links;
            for (int i = 0; i < total_links; ++i) {
                all_links.push_back(i);
            }
            return all_links;
        }
        
        std::vector<int> selected_links;
        
        // Always include end effector if requested
        if (check_end_effector_) {
            selected_links.push_back(total_links - 1);
        }
        
        // Calculate how many additional links to select
        int additional_links = num_links_to_check_;
        if (check_end_effector_) {
            additional_links = std::max(0, num_links_to_check_ - 1);
        }
        
        // Build list of available links
        std::vector<int> available_links;
        for (int i = 0; i < total_links; ++i) {
            if (check_end_effector_ && i == total_links - 1) {
                continue;  // Skip end effector if already added
            }
            available_links.push_back(i);
        }
        
        // Efficiently select random links using partial shuffle (only shuffle what we need)
        int num_to_select = std::min(additional_links, static_cast<int>(available_links.size()));
        for (int i = 0; i < num_to_select; ++i) {
            std::uniform_int_distribution<int> dist(i, available_links.size() - 1);
            int j = dist(rng_);
            std::swap(available_links[i], available_links[j]);
            selected_links.push_back(available_links[i]);
        }
        
        std::sort(selected_links.begin(), selected_links.end());
        return selected_links;
    }
    
    // Original caching logic for non-reselect mode
    // If we're in a query and have already selected and cached links for this query, reuse them
    if (current_query_id_ > 0 && last_selected_query_id_ == current_query_id_ && !query_cached_links_.empty()) {
        return query_cached_links_;
    }

    int total_links = state.get_num_links();

    // If num_links_to_check is 0 or >= total links, check all links
    if (num_links_to_check_ <= 0 || num_links_to_check_ >= total_links) {
        std::vector<int> all_links;
        for (int i = 0; i < total_links; ++i) {
            all_links.push_back(i);
        }
        return all_links;
    }

    // Check link selection cache first (for deterministic selection) - only if caching is enabled
    size_t state_hash = 0;
    if (!disable_link_selection_cache_) {
        state_hash = compute_state_hash(state);
        auto cache_it = link_selection_cache_.find(state_hash);
        if (cache_it != link_selection_cache_.end()) {
            link_selection_hits_++;
            return cache_it->second;
        }
        link_selection_misses_++;
    }

    std::vector<int> selected_links;

    // Always include end effector if requested
    if (check_end_effector_) {
        selected_links.push_back(total_links - 1);
    }

    // Determine how many additional links to select
    int additional_links = num_links_to_check_;
    if (check_end_effector_) {
        additional_links = std::max(0, num_links_to_check_ - 1);
    }

    if (randomly_select_link_) {
        // Compute state hash if not already computed (needed for deterministic random selection)
        if (state_hash == 0) {
            state_hash = compute_state_hash(state);
        }
        
        // Use state hash as seed for deterministic random selection
        std::mt19937 gen(static_cast<unsigned int>(state_hash));

        // Randomly select links (deterministically based on state)
        std::vector<int> available_links;
        for (int i = 0; i < total_links; ++i) {
            // Skip end effector if already included
            if (check_end_effector_ && i == total_links - 1) {
                continue;
            }
            available_links.push_back(i);
        }

        // Shuffle and select first N links
        std::shuffle(available_links.begin(), available_links.end(), gen);

        for (int i = 0; i < std::min(additional_links, static_cast<int>(available_links.size())); ++i) {
            selected_links.push_back(available_links[i]);
        }
    } else {
        // Select evenly distributed links
        if (additional_links > 0) {
            int max_link = check_end_effector_ ? total_links - 2 : total_links - 1;
            int step = std::max(1, (max_link + 1) / additional_links);

            for (int i = 0; i < additional_links && i * step <= max_link; ++i) {
                selected_links.push_back(i * step);
            }
        }
    }

    // Sort for consistent ordering
    std::sort(selected_links.begin(), selected_links.end());

    // Debug output: show which links were selected
    static bool first_selection = true;
    if (first_selection) {
        std::cout << "[DEBUG] Link Selection (first call):" << std::endl;
        std::cout << "  Total robot links: " << total_links << std::endl;
        std::cout << "  Links to check: " << num_links_to_check_ << std::endl;
        std::cout << "  Selected links: [";
        for (size_t i = 0; i < selected_links.size(); ++i) {
            if (i > 0) std::cout << ", ";
            std::cout << selected_links[i];
        }
        std::cout << "]" << std::endl;
        std::cout << "  Selection strategy: " << (randomly_select_link_ ? "Random (deterministic)" : "Evenly distributed") << std::endl;
        if (check_end_effector_) {
            std::cout << "  End effector (link " << (total_links - 1) << ") always included" << std::endl;
        }
        first_selection = false;
    }

    // Cache the selection - only if caching is enabled
    if (!disable_link_selection_cache_) {
        // Compute state hash if not already computed
        if (state_hash == 0) {
            state_hash = compute_state_hash(state);
        }
        link_selection_cache_[state_hash] = selected_links;
    }

    // If we're in a query, cache these links for reuse throughout the query
    if (current_query_id_ > 0) {
        query_cached_links_ = selected_links;
        last_selected_query_id_ = current_query_id_;
    }

    return selected_links;
}

template<typename RobotType>
bool MSRAbstractedCollisionDetection<RobotType>::check_selected_links(
    RobotType& state,
    const std::vector<int>& link_indices) {

    // If checking all links, use parent's collision detection
    if (link_indices.size() >= static_cast<size_t>(state.get_num_links())) {
        return MSRCollisionDetection<RobotType>::is_state_in_collision(state);
    }

    // Debug output: show which links are being checked (only for first few checks)
    static int check_count = 0;
    if (check_count < 3) {
        std::cout << "[DEBUG] Checking collision for " << link_indices.size() << " links: [";
        for (size_t i = 0; i < link_indices.size(); ++i) {
            if (i > 0) std::cout << ", ";
            std::cout << link_indices[i];
        }
        std::cout << "]" << std::endl;
        check_count++;
    }

    // Check only selected links
    for (int link_idx : link_indices) {
        if (link_idx >= 0 && link_idx < static_cast<int>(state.links.size())) {
            const auto& link = state.links[link_idx];

            // Get vertices for this link's frustum
            auto vertices = link.get_vertices();

            // Check if this frustum collides with obstacles
            if (this->is_polygon_in_collision(vertices)) {
                return true;
            }
        }
    }

    return false;
}

template<typename RobotType>
bool MSRAbstractedCollisionDetection<RobotType>::collision_detection(
    RobotType& current_state,
    RobotType* prev_state) {
    
    // Just use is_state_in_collision which has caching
    return is_state_in_collision(current_state);
}

template<typename RobotType>
bool MSRAbstractedCollisionDetection<RobotType>::is_state_in_collision(RobotType& state) {
    // Ensure forward kinematics is up-to-date
    state.ensure_updated();
    
    // Check cache first (if enabled)
    if (this->cache_enabled_) {
        auto config = state.get_configuration_cache_strings();
        auto cache_result = this->cache_->check_state(config);
        if (cache_result.has_value()) {
            return cache_result.value();
        }
    }
    
    // Select which links to check - use reference to avoid copy if possible
    const auto& selected_links = (current_query_id_ > 0 && last_selected_query_id_ == current_query_id_ && !query_cached_links_.empty())
        ? query_cached_links_
        : select_links_to_check(state);

    // Debug output: show which links are being checked (only for first few collision checks)
    static int collision_check_count = 0;
    if (collision_check_count < 5) {
        std::cout << "[DEBUG] Collision check #" << collision_check_count << ": Checking " << selected_links.size() << " links: [";
        for (size_t i = 0; i < selected_links.size(); ++i) {
            if (i > 0) std::cout << ", ";
            std::cout << selected_links[i];
        }
        std::cout << "] (total robot links: " << state.get_num_links() << ")" << std::endl;
        collision_check_count++;
    }

    // Check collision for selected links - inline for performance
    bool in_collision = false;
    if (selected_links.size() >= static_cast<size_t>(state.get_num_links())) {
        // Checking all links - use parent's implementation
        in_collision = MSRCollisionDetection<RobotType>::is_state_in_collision(state);
    } else {
        // Check only selected links (assume indices are valid)
        for (size_t link_idx : selected_links) {
            const auto& link = state.links[link_idx];
            auto vertices = link.get_vertices();
            if (this->is_polygon_in_collision(vertices)) {
                in_collision = true;
                break;
            }
        }
    }
    
    // Cache the result
    if (this->cache_enabled_) {
        auto config = state.get_configuration_cache_strings();
        if (in_collision) {
            this->cache_->set_collision(config, true);
        } else if (!this->is_abstracted_) {
            this->cache_->set_collision(config, false);
        }
    }
    
    return in_collision;
}

template<typename RobotType>
bool MSRAbstractedCollisionDetection<RobotType>::check_edge_collision(
    RobotType& state1,
    RobotType& state2) {
    
    auto seq1 = state1.get_configuration_cache_strings();
    auto seq2 = state2.get_configuration_cache_strings();

    // Check cache first (if enabled)
    if (this->cache_enabled_) {
        auto edge_in_cache = this->cache_->check_edge(seq1, seq2);
        if (edge_in_cache.has_value()) {
            return edge_in_cache.value();
        }
    }

    // Check endpoint states first (uses caching internally)
    if (is_state_in_collision(state1) || is_state_in_collision(state2)) {
        if (this->cache_enabled_) {
            this->cache_->set_edge(seq1, seq2, true);
        }
        return true;
    }

    // Select which links to check (use state1 for selection)
    auto selected_links = select_links_to_check(state1);

    // If checking all links, use parent's edge collision
    if (selected_links.size() >= static_cast<size_t>(state1.get_num_links())) {
        return MSRCollisionDetection<RobotType>::check_edge_collision(state1, state2);
    }

    // Check each selected link
    for (int link_idx : selected_links) {
        if (link_idx >= 0 && link_idx < static_cast<int>(state1.links.size()) &&
            link_idx < static_cast<int>(state2.links.size())) {

            const auto& link1 = state1.links[link_idx];
            const auto& link2 = state2.links[link_idx];

            // Get vertices for each link
            auto vertices1 = link1.get_vertices();
            auto vertices2 = link2.get_vertices();

            // Check swept volume between the two frustum positions
            // For simplicity, check both endpoints
            if (this->is_polygon_in_collision(vertices1) ||
                this->is_polygon_in_collision(vertices2)) {
                if (this->cache_enabled_) {
                    this->cache_->set_edge(seq1, seq2, true);
                }
                return true;
            }
        }
    }

    // Only cache non-collision if not abstracted
    if (this->cache_enabled_ && !this->is_abstracted_) {
        this->cache_->set_edge(seq1, seq2, false);
    }
    return false;
}

template<typename RobotType>
typename MSRAbstractedCollisionDetection<RobotType>::LinkSelectionCacheStats
MSRAbstractedCollisionDetection<RobotType>::get_link_selection_cache_stats() const {
    return {link_selection_hits_, link_selection_misses_};
}

template<typename RobotType>
void MSRAbstractedCollisionDetection<RobotType>::reset_link_selection_cache_stats() {
    link_selection_hits_ = 0;
    link_selection_misses_ = 0;
}

template<typename RobotType>
void MSRAbstractedCollisionDetection<RobotType>::start_query() {
    // Increment query ID and clear any cached links from previous query
    current_query_id_++;
    query_cached_links_.clear();
    // Don't set last_selected_query_id_ here - let select_links_to_check set it when it caches links
}

template<typename RobotType>
void MSRAbstractedCollisionDetection<RobotType>::end_query() {
    // Clear cached links to free memory
    query_cached_links_.clear();
    last_selected_query_id_ = 0;
}

template<typename RobotType>
void MSRAbstractedCollisionDetection<RobotType>::initialize_links_for_query(const RobotType& state) {
    // Start a new query
    current_query_id_++;
    query_cached_links_.clear(); // Clear any cached links from previous query
    
    // Select links using the provided state
    // This will automatically cache them in query_cached_links_ and set last_selected_query_id_
    query_cached_links_ = select_links_to_check(state);
    
    // Print which links were selected
    std::cout << "  - Partial Abstraction: Testing " << query_cached_links_.size() << " links: [";
    for (size_t i = 0; i < query_cached_links_.size(); ++i) {
        if (i > 0) std::cout << ", ";
        std::cout << query_cached_links_[i];
    }
    std::cout << "]" << std::endl;
    
    if (randomly_select_link_) {
        std::cout << "  - Links were randomly selected (deterministic based on state hash)" << std::endl;
    }
}

// Explicit template instantiations
template class MSRAbstractedCollisionDetection<MSR_Kinematic_Model>;
template class MSRAbstractedCollisionDetection<MSR_Dynamic_Model>;

// Explicit instantiation of cross-type constructor (and same-type)
template MSRAbstractedCollisionDetection<MSR_Kinematic_Model>::MSRAbstractedCollisionDetection(
    const MSRCollisionDetection<MSR_Kinematic_Model>&, int, bool, bool, bool, bool, bool, unsigned int);
template MSRAbstractedCollisionDetection<MSR_Kinematic_Model>::MSRAbstractedCollisionDetection(
    const MSRCollisionDetection<MSR_Dynamic_Model>&, int, bool, bool, bool, bool, bool, unsigned int);
template MSRAbstractedCollisionDetection<MSR_Dynamic_Model>::MSRAbstractedCollisionDetection(
    const MSRCollisionDetection<MSR_Kinematic_Model>&, int, bool, bool, bool, bool, bool, unsigned int);
template MSRAbstractedCollisionDetection<MSR_Dynamic_Model>::MSRAbstractedCollisionDetection(
    const MSRCollisionDetection<MSR_Dynamic_Model>&, int, bool, bool, bool, bool, bool, unsigned int);
