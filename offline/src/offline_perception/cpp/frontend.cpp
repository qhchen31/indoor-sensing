#include "perception/frontend.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <stdexcept>

extern "C" int indoor_gicp_align(const float*, int, const float*, int,
                                 const double*, double, int, double*,
                                 double*) noexcept;
namespace indoor_sensing {
namespace {
/// @brief Converts an IMU navigation state into an Eigen SE(3) isometry.
Eigen::Isometry3d pose(const State& state) {
    Eigen::Isometry3d value = Eigen::Isometry3d::Identity();
    value.linear() = state.rotation.toRotationMatrix();
    value.translation() = state.position;
    return value;
}
/// @brief Parses and validates a rigid SE(3) extrinsic transform from a YAML node.
Eigen::Isometry3d extrinsic(const YAML::Node& node) {
    Eigen::Isometry3d value = Eigen::Isometry3d::Identity();
    const auto t = node["translation"], q = node["quaternion_xyzw"];
    if (!t.IsSequence() || t.size() != 3 || !q.IsSequence() || q.size() != 4)
        throw std::runtime_error("missing rig extrinsic");
    value.translation() = Eigen::Vector3d(t[0].as<double>(), t[1].as<double>(),
                                          t[2].as<double>());
    Eigen::Quaterniond rotation(q[3].as<double>(), q[0].as<double>(),
                                q[1].as<double>(), q[2].as<double>());
    if (!rotation.coeffs().allFinite() ||
        std::abs(rotation.norm() - 1.) > 1e-6 ||
        !value.translation().allFinite())
        throw std::runtime_error("invalid rig extrinsic");
    value.linear() = rotation.toRotationMatrix();
    return value;
}
/// @brief Quantizes a 3D point into integer voxel coordinates of edge length @p size (m).
std::array<int64_t, 3> voxel(const Eigen::Vector3f& point, double size) {
    std::array<int64_t, 3> key;
    for (size_t axis = 0; axis < key.size(); ++axis) {
        const double cell = std::floor(point[axis] / size);
        if (!std::isfinite(cell) || cell < -0x1p63 || cell >= 0x1p63)
            throw std::runtime_error("frontend voxel index out of range");
        key[axis] = static_cast<int64_t>(cell);
    }
    return key;
}
/// @brief Packs a vector of 3D points into a flat float XYZ array for the GICP C ABI.
std::vector<float> packed(const std::vector<Eigen::Vector3f>& points) {
    std::vector<float> value;
    value.reserve(points.size() * 3);
    for (const auto& p : points)
        value.insert(value.end(), {p.x(), p.y(), p.z()});
    return value;
}
} // namespace

/// @brief Loads rig extrinsics and initializes gravity alignment and gyro bias from static IMU samples.
Frontend::Frontend(const YAML::Node& geometry, const YAML::Node& parameters,
                   std::vector<Imu> imu)
    : parameters_(parameters), imu_(std::move(imu)) {
    const size_t n = parameters_["initialization_imu_samples"].as<size_t>();
    if (n < 2 || n > 200 || imu_.size() < n)
        throw std::runtime_error("insufficient initialization IMU");
    for (const char* name :
         {"registration_voxel_m", "submap_voxel_m", "output_voxel_m",
          "max_correspondence_distance_m", "registration_fitness_failure_m2",
          "gravity_mps2"}) {
        const double value = parameters_[name].as<double>();
        if (!std::isfinite(value) || value <= 0)
            throw std::runtime_error("invalid positive frontend parameter");
    }
    if (parameters_["submap_max_points"].as<int64_t>() < 20 ||
        parameters_["registration_max_iterations"].as<int>() < 1 ||
        parameters_["maximum_imu_gap_ns"].as<int64_t>() <= 0)
        throw std::runtime_error(
            "invalid frontend working set or validity bound");
    const double velocity_gain =
        parameters_["velocity_correction_gain"].as<double>();
    if (!std::isfinite(velocity_gain) || velocity_gain < 0 || velocity_gain > 1)
        throw std::runtime_error("invalid velocity correction gain");
    for (size_t i = 0; i < imu_.size(); ++i) {
        if (imu_[i].stamp < 0 || !imu_[i].gyro.allFinite() ||
            !imu_[i].accel.allFinite() ||
            (i && imu_[i].stamp <= imu_[i - 1].stamp))
            throw std::runtime_error("invalid IMU series");
    }
    Eigen::Vector3d mean_accel = Eigen::Vector3d::Zero();
    gyro_bias_ = Eigen::Vector3d::Zero();
    for (size_t i = 0; i < n; ++i) {
        mean_accel += imu_[i].accel;
        gyro_bias_ += imu_[i].gyro;
    }
    mean_accel /= n;
    gyro_bias_ /= n;
    const double gravity = parameters_["gravity_mps2"].as<double>();
    if (std::abs(mean_accel.norm() - gravity) > .5 || gyro_bias_.norm() > .1)
        throw std::runtime_error("initialization is not stationary");
    bool have_lidar = false, have_imu = false;
    Eigen::Isometry3d base_from_lidar, lidar_from_imu;
    for (const auto& t : geometry["frame_tree"]) {
        if (t["parent"].as<std::string>() == "base_link" &&
            t["child"].as<std::string>() == "lidar_link") {
            base_from_lidar = extrinsic(t);
            have_lidar = true;
        }
        if (t["parent"].as<std::string>() == "lidar_link" &&
            t["child"].as<std::string>() == "lidar_imu_link") {
            lidar_from_imu = extrinsic(t);
            have_imu = true;
        }
    }
    if (!have_lidar || !have_imu)
        throw std::runtime_error("required IMU/LiDAR extrinsic absent");
    base_from_imu_ = base_from_lidar * lidar_from_imu;
    imu_from_lidar_ = lidar_from_imu.inverse();
    state_ = {imu_.front().stamp,
              Eigen::Quaterniond::FromTwoVectors(mean_accel,
                                                 Eigen::Vector3d::UnitZ()),
              Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
}

/// @brief Linearly interpolates the IMU sample at @p stamp (ns), rejecting gaps exceeding maximum_imu_gap_ns.
Imu Frontend::measurement(int64_t stamp) const {
    auto next =
        std::lower_bound(imu_.begin(), imu_.end(), stamp,
                         [](const Imu& a, int64_t b) { return a.stamp < b; });
    if (next == imu_.end() || stamp < imu_.front().stamp)
        throw std::runtime_error("IMU time outside coverage");
    if (next->stamp == stamp)
        return *next;
    const auto previous = next - 1;
    if (next->stamp - previous->stamp >
        parameters_["maximum_imu_gap_ns"].as<int64_t>())
        throw std::runtime_error("IMU gap exceeds declared validity bound");
    const double fraction =
        double(stamp - previous->stamp) / double(next->stamp - previous->stamp);
    return {stamp, (1. - fraction) * previous->gyro + fraction * next->gyro,
            (1. - fraction) * previous->accel + fraction * next->accel};
}

/// @brief Propagates rotation, velocity, and position via midpoint IMU integration up to @p end (ns).
std::vector<State> Frontend::propagate(int64_t end) {
    std::vector<State> states{state_};
    auto next =
        std::upper_bound(imu_.begin(), imu_.end(), state_.stamp,
                         [](int64_t a, const Imu& b) { return a < b.stamp; });
    while (states.back().stamp < end) {
        const int64_t stamp =
            next == imu_.end() ? end : std::min(end, next->stamp);
        State current = states.back();
        if (stamp - current.stamp >
            parameters_["maximum_imu_gap_ns"].as<int64_t>())
            throw std::runtime_error("IMU propagation gap");
        const Imu a = measurement(current.stamp), b = measurement(stamp);
        const double dt = double(stamp - current.stamp) * 1e-9;
        Eigen::Vector3d delta = (.5 * (a.gyro + b.gyro) - gyro_bias_) * dt;
        Eigen::Quaterniond rotation =
            delta.norm() < 1e-14 ? Eigen::Quaterniond::Identity()
                                 : Eigen::Quaterniond(Eigen::AngleAxisd(
                                       delta.norm(), delta.normalized()));
        Eigen::Quaterniond q = (current.rotation * rotation).normalized();
        Eigen::Vector3d acceleration =
            .5 * (current.rotation * a.accel + q * b.accel) -
            parameters_["gravity_mps2"].as<double>() * Eigen::Vector3d::UnitZ();
        current.position += current.velocity * dt + .5 * acceleration * dt * dt;
        current.velocity += acceleration * dt;
        current.rotation = q;
        current.stamp = stamp;
        states.push_back(current);
        if (next != imu_.end() && next->stamp == stamp)
            ++next;
    }
    return states;
}

/// @brief Motion-compensates each raw LiDAR point from its acquisition offset into the scan-end frame.
std::vector<ProcessedPoint>
Frontend::deskew(const RawScan& scan, const std::vector<State>& states) const {
    const Eigen::Isometry3d end_from_world =
        (pose(states.back()) * imu_from_lidar_).inverse();
    std::vector<ProcessedPoint> output;
    output.reserve(scan.xyz.size());
    size_t upper = 1;
    uint32_t last = 0;
    for (size_t i = 0; i < scan.xyz.size(); ++i) {
        if (!scan.xyz[i].allFinite() ||
            scan.xyz[i].cwiseAbs().maxCoeff() > 100000. ||
            !std::isfinite(scan.intensity[i]) ||
            scan.offsets[i] >= scan.end - scan.start ||
            (i && scan.offsets[i] < last))
            throw std::runtime_error("invalid raw point geometry/time");
        const int64_t stamp = scan.start + scan.offsets[i];
        last = scan.offsets[i];
        while (upper + 1 < states.size() && states[upper].stamp < stamp)
            ++upper;
        const State &a = states[upper - 1], &b = states[upper];
        const double fraction =
            double(stamp - a.stamp) / double(b.stamp - a.stamp);
        if (fraction < 0 || fraction > 1)
            throw std::runtime_error(
                "point time outside continuous trajectory");
        Eigen::Vector3d point =
            end_from_world *
            (a.rotation.slerp(fraction, b.rotation) *
                 (imu_from_lidar_ * scan.xyz[i].cast<double>()) +
             (1. - fraction) * a.position + fraction * b.position);
        output.push_back({point.cast<float>(), scan.intensity[i],
                          scan.offsets[i], static_cast<uint32_t>(i)});
    }
    return output;
}

/// @brief Selects one representative XYZ point per voxel of size @p voxel_m for GICP registration.
std::vector<Eigen::Vector3f>
Frontend::representatives(const std::vector<ProcessedPoint>& points,
                          double size) const {
    std::map<std::array<int64_t, 3>, Eigen::Vector3f> cells;
    for (const auto& p : points)
        cells.emplace(voxel(p.xyz, size), p.xyz);
    std::vector<Eigen::Vector3f> output;
    for (const auto& item : cells)
        output.push_back(item.second);
    return output;
}

/// @brief Transforms deskewed scan points into odom and maintains the bounded local GICP submap.
void Frontend::update_map(const std::vector<ProcessedPoint>& points,
                          const Eigen::Isometry3d& world_from_lidar) {
    const double size = parameters_["submap_voxel_m"].as<double>();
    std::map<std::array<int64_t, 3>, Eigen::Vector3f> cells;
    for (const auto& p : map_)
        cells.emplace(voxel(p, size), p);
    for (const auto& p : points) {
        Eigen::Vector3f global =
            (world_from_lidar * p.xyz.cast<double>()).cast<float>();
        cells.emplace(voxel(global, size), global);
    }
    map_.clear();
    for (const auto& item : cells)
        map_.push_back(item.second);
    const size_t maximum = parameters_["submap_max_points"].as<size_t>();
    if (map_.size() > maximum) {
        const Eigen::Vector3f center =
            world_from_lidar.translation().cast<float>();
        std::stable_sort(
            map_.begin(), map_.end(), [&center](const auto& a, const auto& b) {
                return (a - center).squaredNorm() < (b - center).squaredNorm();
            });
        map_.resize(maximum);
    }
}

/// @brief Converts an IMU-frame navigation state into the base_link SE(3) pose.
Eigen::Isometry3d Frontend::base_pose(const State& state) const {
    return pose(state) * base_from_imu_.inverse();
}

/// @brief Processes one raw LiDAR scan: IMU propagation, deskewing, GICP alignment, and submap update.
Result Frontend::process(const RawScan& scan) {
    Result result;
    result.base_pose = base_pose(state_);
    if (failed_) {
        result.reason = "halted after invalid tracking; new session required";
        return result;
    }
    try {
        if (scan.start != state_.stamp || scan.end <= scan.start ||
            scan.xyz.empty() || scan.xyz.size() != scan.offsets.size() ||
            scan.xyz.size() != scan.intensity.size())
            throw std::runtime_error(
                "noncontiguous scan epoch or invalid dimensions");
        auto states = propagate(scan.end);
        auto points = deskew(scan, states);
        Eigen::Isometry3d world_from_lidar =
            pose(states.back()) * imu_from_lidar_;
        if (!map_.empty()) {
            const auto source = packed(representatives(
                points, parameters_["registration_voxel_m"].as<double>()));
            const auto target = packed(map_);
            double initial[16], aligned[16];
            for (int r = 0; r < 4; ++r)
                for (int c = 0; c < 4; ++c)
                    initial[4 * r + c] = world_from_lidar.matrix()(r, c);
            int status = indoor_gicp_align(
                source.data(), source.size() / 3, target.data(),
                target.size() / 3, initial,
                parameters_["max_correspondence_distance_m"].as<double>(),
                parameters_["registration_max_iterations"].as<int>(), aligned,
                &result.fitness);
            if (status != 1 ||
                result.fitness >
                    parameters_["registration_fitness_failure_m2"].as<double>())
                throw std::runtime_error("GICP rejected tracking: status=" +
                                         std::to_string(status));
            Eigen::Isometry3d corrected = Eigen::Isometry3d::Identity();
            for (int r = 0; r < 4; ++r)
                for (int c = 0; c < 4; ++c)
                    corrected.matrix()(r, c) = aligned[4 * r + c];
            corrected.linear() = Eigen::Quaterniond(corrected.linear())
                                     .normalized()
                                     .toRotationMatrix();
            const Eigen::Isometry3d imu_corrected =
                corrected * imu_from_lidar_.inverse();
            Eigen::Quaterniond correction(
                imu_corrected.linear() *
                states.back().rotation.toRotationMatrix().transpose());
            const Eigen::Vector3d displacement =
                imu_corrected.translation() - states.back().position;
            const double velocity_gain =
                parameters_["velocity_correction_gain"].as<double>();
            for (auto& state : states) {
                const double fraction = double(state.stamp - scan.start) /
                                        double(scan.end - scan.start);
                state.rotation = (Eigen::Quaterniond::Identity().slerp(
                                      fraction, correction) *
                                  state.rotation)
                                     .normalized();
                state.position += fraction * displacement;
                state.velocity += velocity_gain * displacement /
                                  (double(scan.end - scan.start) * 1e-9);
            }
            points = deskew(scan, states);
            world_from_lidar = pose(states.back()) * imu_from_lidar_;
        }
        state_ = states.back();
        result.base_pose = base_pose(state_);
        std::map<std::array<int64_t, 3>, size_t> selected;
        const double output_voxel = parameters_["output_voxel_m"].as<double>();
        for (size_t i = 0; i < points.size(); ++i)
            selected.emplace(voxel(points[i].xyz, output_voxel), i);
        std::vector<size_t> indices;
        for (const auto& item : selected)
            indices.push_back(item.second);
        std::sort(indices.begin(), indices.end());
        result.points.reserve(indices.size());
        for (size_t i : indices)
            result.points.push_back(points[i]);
        update_map(result.points, world_from_lidar);
        const auto end_imu = measurement(scan.end);
        const Eigen::Vector3d omega_world =
            state_.rotation * (end_imu.gyro - gyro_bias_);
        result.angular_velocity =
            result.base_pose.linear().transpose() * omega_world;
        result.linear_velocity =
            result.base_pose.linear().transpose() *
            (state_.velocity - omega_world.cross(result.base_pose.linear() *
                                                 base_from_imu_.translation()));
        result.continuous_imu_states = std::move(states);
        result.valid = true;
    } catch (const std::exception& error) {
        failed_ = true;
        result.reason = error.what();
    }
    return result;
}
} // namespace indoor_sensing
