#include "perception/frontend.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
/// @brief Throws std::runtime_error with @p reason when a frontend control assertion fails.
void require(bool ok, const char* reason) {
    if (!ok)
        throw std::runtime_error(reason);
}
const char* geometry = R"(
frame_tree:
  - {parent: base_link, child: lidar_link, translation: [0, 0, 0.4], quaternion_xyzw: [0, 0, 0, 1]}
  - {parent: lidar_link, child: lidar_imu_link, translation: [0.02, 0, 0], quaternion_xyzw: [0, 0, 0, 1]}
)";
const char* parameters = R"(
initialization_imu_samples: 200
gravity_mps2: 9.80665
registration_voxel_m: 0.12
submap_voxel_m: 0.08
submap_max_points: 250000
output_voxel_m: 0.04
max_correspondence_distance_m: 0.35
registration_max_iterations: 40
registration_fitness_failure_m2: 0.04
velocity_correction_gain: 0.25
maximum_imu_gap_ns: 15000000
)";
/// @brief Builds 201 synthetic stationary 200 Hz IMU samples with fixed gyro bias.
std::vector<indoor_sensing::Imu> stationary() {
    std::vector<indoor_sensing::Imu> imu;
    for (int i = 0; i <= 200; ++i)
        imu.push_back({int64_t(i) * 5000000, Eigen::Vector3d(.001, -.002, .003),
                       Eigen::Vector3d(0, 0, 9.80665)});
    return imu;
}
/// @brief Builds a synthetic 100-point planar LiDAR scan with 1 ms per-point offsets.
indoor_sensing::RawScan scan() {
    indoor_sensing::RawScan value;
    value.index = 0;
    value.start = 0;
    value.end = 100000000;
    for (int i = 0; i < 100; ++i) {
        value.xyz.emplace_back(1. + .1 * (i % 10), .1 * (i / 10), 2.);
        value.intensity.push_back(float(1 + i));
        value.offsets.push_back(i * 1000000);
    }
    return value;
}
} // namespace
/// @brief Analytic control suite for Frontend initialization, deskewing, and failure guards.
int main() {
    indoor_sensing::Frontend frontend(YAML::Load(geometry),
                                      YAML::Load(parameters), stationary());
    const auto raw = scan();
    const auto output = frontend.process(raw);
    require(output.valid, "stationary observation must track");
    require(output.points.size() == raw.xyz.size(),
            "representative loss in distinct voxels");
    for (size_t i = 0; i < raw.xyz.size(); ++i) {
        require(output.points[i].raw_index == i, "point source index changed");
        require((output.points[i].xyz - raw.xyz[i]).norm() < 1e-6,
                "stationary deskew changed coordinates");
        require(output.points[i].offset == raw.offsets[i],
                "point acquisition time changed");
    }
    require((output.base_pose.translation() - Eigen::Vector3d(-.02, 0, -.4))
                    .norm() < 1e-9,
            "IMU/base lever arm not transformed");
    require(
        output.base_pose.linear().isApprox(Eigen::Matrix3d::Identity(), 1e-10),
        "stationary attitude drift");
    require(output.linear_velocity.norm() < 1e-9, "stationary velocity drift");
    auto bad = raw;
    bad.start = 100000001;
    bad.end = 200000000;
    require(!frontend.process(bad).valid, "scan gap accepted");
    bad.start = 100000000;
    require(!frontend.process(bad).valid, "invalid tracking silently resumed");
    indoor_sensing::Frontend timing(YAML::Load(geometry),
                                    YAML::Load(parameters), stationary());
    bad = raw;
    bad.offsets[2] = 100000001;
    require(!timing.process(bad).valid, "out-of-window point time accepted");
    bool rejected = false;
    try {
        auto imu = stationary();
        imu[0].accel.x() = NAN;
        indoor_sensing::Frontend invalid(YAML::Load(geometry),
                                         YAML::Load(parameters), imu);
    } catch (const std::exception&) {
        rejected = true;
    }
    require(rejected, "nonfinite IMU accepted");
    std::cout << "C++ developer controls: stationary deskew, point "
                 "sources, lever arm, gap, halt, invalid time/IMU PASS\n";
    return 0;
}
