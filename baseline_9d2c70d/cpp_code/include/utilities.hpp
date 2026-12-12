#ifndef UTILITIES_HPP
#define UTILITIES_HPP

#include <array>
#include <cmath>
#include <algorithm>
#include <vector>
#include <unordered_map>
#include <optional>
#include <mutex>

namespace MSR_Utils {

/**
 * @brief Calculate Euclidean distance between two 3D positions.
 *
 * @param pos1 First position [x, y, z]
 * @param pos2 Second position [x, y, z]
 * @return Euclidean distance
 */
inline double calc_dist(const std::array<double, 3>& pos1,
                        const std::array<double, 3>& pos2) {
    double dx = pos1[0] - pos2[0];
    double dy = pos1[1] - pos2[1];
    double dz = pos1[2] - pos2[2];
    return std::sqrt(dx*dx + dy*dy + dz*dz);
}

/**
 * @brief Calculate angular distance between two orientation vectors.
 *
 * Returns the angle (in radians) between two orientation vectors.
 * If either orientation has zero norm, returns 0.0.
 *
 * @param orient1 First orientation vector [x, y, z]
 * @param orient2 Second orientation vector [x, y, z]
 * @return Angular distance in radians
 */
inline double calc_angular_dist(const std::array<double, 3>& orient1,
                                const std::array<double, 3>& orient2) {
    // Compute magnitudes
    double mag1 = std::sqrt(orient1[0]*orient1[0] + orient1[1]*orient1[1] + orient1[2]*orient1[2]);
    double mag2 = std::sqrt(orient2[0]*orient2[0] + orient2[1]*orient2[1] + orient2[2]*orient2[2]);

    // If either orientation has zero norm, ignore angular distance
    if (mag1 < 1e-10 || mag2 < 1e-10) {
        return 0.0;
    }

    // Compute dot product
    double dot = orient1[0]*orient2[0] + orient1[1]*orient2[1] + orient1[2]*orient2[2];

    // Compute cosine and clamp to valid range
    double cos_angle = dot / (mag1 * mag2);
    cos_angle = std::max(-1.0, std::min(1.0, cos_angle));

    return std::acos(cos_angle);
}

/**
 * @brief Compress MSR action sequence by removing redundant MF/MB pairs.
 *
 * Removes sequential MF,MB and MB,MF pairs which cancel each other out.
 * Continues until no more such pairs exist.
 *
 * @param actions Vector of MSR actions to compress
 * @return Compressed vector of actions
 */
template<typename ActionType>
std::vector<ActionType> compress_actions(const std::vector<ActionType>& actions) {
    std::vector<ActionType> compressed = actions;
    bool changed = true;
    
    while (changed) {
        changed = false;
        std::vector<ActionType> temp;
        temp.reserve(compressed.size());
        
        size_t i = 0;
        while (i < compressed.size()) {
            // Check if current and next actions cancel each other
            if (i + 1 < compressed.size()) {
                bool is_canceling_pair = false;
                
                // Check for MF,MB pair
                if (compressed[i] == ActionType::MF && compressed[i + 1] == ActionType::MB) {
                    is_canceling_pair = true;
                }
                // Check for MB,MF pair
                else if (compressed[i] == ActionType::MB && compressed[i + 1] == ActionType::MF) {
                    is_canceling_pair = true;
                }
                
                if (is_canceling_pair) {
                    // Skip both actions
                    i += 2;
                    changed = true;
                    continue;
                }
            }
            
            // Keep current action
            temp.push_back(compressed[i]);
            i++;
        }
        
        compressed = std::move(temp);
    }
    
    return compressed;
}

} // namespace MSR_Utils

// ============================================================================
// Generic Value Cache Template
// ============================================================================

/**
 * @brief A simple thread-safe cache for key-value pairs.
 *
 * @tparam KeyType The type of the cache key (must be hashable)
 * @tparam ValueType The type of the cached value
 * @tparam HashType The hash function for the key type
 */
template<typename KeyType, typename ValueType, typename HashType = std::hash<KeyType>>
class ValueCache {
public:
    /**
     * @brief Cache statistics
     */
    struct CacheStats {
        size_t hits = 0;
        size_t misses = 0;
        size_t size = 0;

        double hit_rate() const {
            size_t total = hits + misses;
            return total > 0 ? static_cast<double>(hits) / total : 0.0;
        }
    };

    ValueCache() = default;

    /**
     * @brief Check if a value exists in the cache.
     * @param key The key to look up
     * @return The cached value if found, std::nullopt otherwise
     */
    std::optional<ValueType> get(const KeyType& key) const {
        auto it = cache_.find(key);
        if (it != cache_.end()) {
            ++stats_.hits;
            return it->second;
        }
        ++stats_.misses;
        return std::nullopt;
    }

    /**
     * @brief Store a value in the cache.
     * @param key The key to store under
     * @param value The value to store
     */
    void set(const KeyType& key, const ValueType& value) {
        auto result = cache_.insert_or_assign(key, value);
        if (result.second) {
            ++stats_.size;
        }
    }

    /**
     * @brief Get or compute a value, caching the result.
     * @param key The key to look up
     * @param compute_fn Function to compute the value if not cached
     * @return The cached or computed value
     */
    template<typename ComputeFn>
    ValueType get_or_compute(const KeyType& key, ComputeFn&& compute_fn) {
        auto cached = get(key);
        if (cached.has_value()) {
            return cached.value();
        }
        ValueType value = compute_fn();
        set(key, value);
        return value;
    }

    /**
     * @brief Clear the cache.
     */
    void clear() {
        cache_.clear();
        stats_.size = 0;
    }

    /**
     * @brief Get cache statistics.
     */
    CacheStats get_stats() const {
        stats_.size = cache_.size();
        return stats_;
    }

    /**
     * @brief Reset cache statistics (but keep cached values).
     */
    void reset_stats() {
        stats_.hits = 0;
        stats_.misses = 0;
    }

    /**
     * @brief Get the number of cached entries.
     */
    size_t size() const {
        return cache_.size();
    }

    /**
     * @brief Check if the cache is empty.
     */
    bool empty() const {
        return cache_.empty();
    }

private:
    std::unordered_map<KeyType, ValueType, HashType> cache_;
    mutable CacheStats stats_;
};

#endif // UTILITIES_HPP
