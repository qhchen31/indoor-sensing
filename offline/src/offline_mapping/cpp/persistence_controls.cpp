#include "mapping/persistence.hpp"
#include <iostream>
#include <limits>
/// @brief Throws std::runtime_error if a persistence control invariant fails.
void check(bool v) {
    if (!v)
        throw std::runtime_error("control failed");
}
/// @brief Verifies that invoking @p action throws std::exception.
template <class F> void rejects(F action) {
    bool failed = false;
    try {
        action();
    } catch (const std::exception&) {
        failed = true;
    }
    check(failed);
}
/// @brief Analytic control suite for PersistenceFilter (warmup, sliding-window
/// expiry, negative voxel flooring, capacity rejection/retry, and NaN guards).
int main() {
    using Points = std::vector<std::array<double, 3>>;
    indoor_sensing::PersistenceFilter f;
    for (int i = 0; i < 8; ++i) {
        auto r = f.process(i, Points{{1.01, 0, 0}, {i * 1. + 10, 0, 0}});
        check(r.selected.size() == (i < 2 ? 2 : 1));
        check(r.selected.front() == 0 && r.warmup == (i < 2));
        check(r.history_scans <= 5 && r.active_voxels <= 6);
    }
    rejects([&] { f.process(7, {}); });
    indoor_sensing::PersistenceFilter duplicates;
    duplicates.process(1, {});
    duplicates.process(2, {});
    check(duplicates.process(3, Points(100, {1, 1, 1})).selected.empty());
    indoor_sensing::PersistenceFilter expiry;
    for (int i = 0; i < 3; ++i)
        expiry.process(i, Points{{1, 0, 0}});
    for (int i = 3; i < 8; ++i)
        expiry.process(i, {});
    check(expiry.process(8, Points{{1, 0, 0}}).selected.empty());
    // Negative cells must floor, not truncate toward zero.
    indoor_sensing::PersistenceFilter negative;
    negative.process(1, Points{{-.01, 0, 0}});
    negative.process(2, Points{{.01, 0, 0}});
    check(negative.process(3, Points{{.01, 0, 0}}).selected.empty());
    indoor_sensing::PersistenceFilter bounded(.1, 5, 3, 1);
    rejects([&] { bounded.process(1, Points{{1, 0, 0}, {2, 0, 0}}); });
    indoor_sensing::PersistenceFilter retry(.1, 2, 2, 1);
    retry.process(1, Points{{1, 0, 0}});
    retry.process(2, Points{{1, 0, 0}});
    rejects([&] { retry.process(3, Points{{2, 0, 0}}); });
    const auto repeated = retry.process(3, Points{{1, 0, 0}});
    check(repeated.selected.size() == 1 && repeated.history_scans == 2 &&
          repeated.active_voxels == 1);
    rejects([&] { indoor_sensing::PersistenceFilter invalid(0); });
    rejects([&] {
        indoor_sensing::PersistenceFilter invalid;
        invalid.process(
            1, Points{{std::numeric_limits<double>::quiet_NaN(), 0, 0}});
    });
    std::cout << "PASS development analytic controls only; not Q10/evaluator "
                 "verdict\n";
}
