#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <set>
#include <stdexcept>
#include <vector>

namespace indoor_sensing {
struct PersistenceResult {
    std::vector<size_t> selected;
    size_t input = 0, active_voxels = 0, history_scans = 0;
    bool warmup = false;
};
/// @brief Sliding-window voxel persistence filter for suppressing transient dynamic points.
/// @details Pure observed-geometry filter in the caller's odometry gauge (never an oracle frame).
/// Passes through the first (minimum - 1) scans during warmup, then retains points whose voxel
/// has been observed at least @p minimum times within the last @p window scans.
class PersistenceFilter {
public:
    /// @brief Constructs a bounded persistence filter and validates parameter ranges.
    PersistenceFilter(double voxel = .10, size_t window = 5, size_t minimum = 3,
                      size_t capacity = 500000)
        : voxel_(voxel), window_(window), minimum_(minimum),
          capacity_(capacity) {
        if (!std::isfinite(voxel_) || voxel_ <= 0 || minimum_ == 0 ||
            window_ < minimum_ || !capacity_)
            throw std::invalid_argument("invalid persistence parameters");
    }
    /// @brief Processes one scan of odometry-frame XYZ points with strong exception safety on capacity overflow.
    PersistenceResult
    process(int64_t stamp, const std::vector<std::array<double, 3>>& points) {
        if (stamp < 0 || (frames_ && stamp <= last_stamp_))
            throw std::invalid_argument(
                "persistence time regression/duplicate");
        std::vector<Key> keys;
        keys.reserve(points.size());
        std::set<Key> unique;
        for (const auto& p : points) {
            Key key;
            for (size_t j = 0; j < 3; ++j) {
                const double cell = std::floor(p[j] / voxel_);
                if (!std::isfinite(cell) || std::abs(cell) > 9e15)
                    throw std::invalid_argument(
                        "nonfinite/out-of-range persistence point");
                key[j] = static_cast<int64_t>(cell);
            }
            keys.push_back(key);
            unique.insert(key);
            if (unique.size() > capacity_)
                throw std::runtime_error("persistence capacity exceeded");
        }
        const bool window_full = history_.size() == window_;
        if (unique.size() > capacity_ - counts_.size()) {
            size_t active = counts_.size();
            if (window_full)
                for (const auto& key : history_.front())
                    if (counts_.at(key) == 1 && !unique.count(key))
                        --active;
            for (const auto& key : unique)
                if (!counts_.count(key))
                    ++active;
            if (active > capacity_)
                throw std::runtime_error(
                    "persistence active capacity exceeded");
        }
        if (window_full) {
            for (const auto& key : history_.front()) {
                auto i = counts_.find(key);
                if (!--i->second)
                    counts_.erase(i);
            }
            history_.pop_front();
        }
        for (const auto& key : unique)
            ++counts_[key];
        history_.push_back(std::move(unique));
        last_stamp_ = stamp;
        ++frames_;
        PersistenceResult result;
        result.input = points.size();
        result.warmup = frames_ < minimum_;
        result.active_voxels = counts_.size();
        result.history_scans = history_.size();
        for (size_t i = 0; i < keys.size(); ++i)
            if (result.warmup || counts_.at(keys[i]) >= minimum_)
                result.selected.push_back(i);
        return result;
    }

private:
    using Key = std::array<int64_t, 3>;
    double voxel_;
    size_t window_, minimum_, capacity_, frames_ = 0;
    int64_t last_stamp_ = 0;
    std::deque<std::set<Key>> history_;
    std::map<Key, size_t> counts_;
};
} // namespace indoor_sensing
