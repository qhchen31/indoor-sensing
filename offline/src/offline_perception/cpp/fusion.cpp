#include "perception/fusion.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace indoor_sensing {
namespace {
/// @brief Validates that @p t is a finite, proper rigid SE(3) transform (det(R) = +1).
void valid_transform(const Eigen::Isometry3d& t) {
    if (!t.matrix().allFinite() ||
        !(t.linear().transpose() * t.linear())
             .isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
        std::abs(t.linear().determinant() - 1.) > 1e-6 ||
        !t.matrix().row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), 1e-9))
        throw std::runtime_error("invalid SE3; no identity fallback");
}
/// @brief Projects a 3D optical-frame point into pixel coordinates (@p u, @p v) and linear @p pixel index.
bool project(const Eigen::Vector3d& point, const CameraFrame& c, double& u,
             double& v, size_t& pixel) {
    if (!point.allFinite() || point.z() <= 0)
        return false;
    u = c.fx * point.x() / point.z() + c.cx;
    v = c.fy * point.y() / point.z() + c.cy;
    if (u < 0 || v < 0 || u > c.width - 1. || v > c.height - 1.)
        return false;
    const auto x = static_cast<uint32_t>(std::llround(u)),
               y = static_cast<uint32_t>(std::llround(v));
    if (x >= c.width || y >= c.height)
        return false;
    pixel = size_t(y) * c.width + x;
    return true;
}
} // namespace

/// @brief Validates strictly increasing timestamps and rigid SE(3) poses for trajectory interpolation.
Trajectory::Trajectory(std::vector<TimedPose> poses)
    : poses_(std::move(poses)) {
    if (poses_.empty())
        throw std::runtime_error("empty trajectory");
    for (size_t i = 0; i < poses_.size(); ++i) {
        if (poses_[i].stamp < 0)
            throw std::runtime_error("negative trajectory timestamp");
        if (i && poses_[i].stamp <= poses_[i - 1].stamp)
            throw std::runtime_error("trajectory epoch/order conflict");
        if (poses_[i].valid)
            valid_transform(poses_[i].odom_from_base);
    }
}

/// @brief Interpolates odom_from_base at @p stamp (ns) via linear translation and quaternion SLERP.
Eigen::Isometry3d Trajectory::at(int64_t stamp) const {
    auto next =
        std::lower_bound(poses_.begin(), poses_.end(), stamp,
                         [](const auto& a, int64_t b) { return a.stamp < b; });
    if (next == poses_.end() || stamp < poses_.front().stamp || !next->valid)
        throw std::runtime_error("pose outside valid temporal coverage");
    if (next->stamp == stamp)
        return next->odom_from_base;
    const auto previous = next - 1;
    if (!previous->valid)
        throw std::runtime_error("cannot interpolate across invalid tracking");
    const double fraction =
        double(stamp - previous->stamp) / double(next->stamp - previous->stamp);
    Eigen::Isometry3d value = Eigen::Isometry3d::Identity();
    value.translation() =
        (1. - fraction) * previous->odom_from_base.translation() +
        fraction * next->odom_from_base.translation();
    value.linear() =
        Eigen::Quaterniond(previous->odom_from_base.linear())
            .slerp(fraction, Eigen::Quaterniond(next->odom_from_base.linear()))
            .toRotationMatrix();
    return value;
}

/// @brief Projects a scan-end LiDAR cloud into RGB and depth exposure frames with z-buffer and depth occlusion checks.
FusionResult fuse(const std::vector<FusedPoint>& input, int64_t scan_end,
                  const CameraFrame* camera, const Trajectory& trajectory,
                  const Eigen::Isometry3d& base_from_lidar,
                  const Eigen::Isometry3d& base_from_camera,
                  int64_t maximum_pair_delta_ns, double tolerance) {
    FusionResult result;
    result.points = input;
    for (auto& p : result.points) {
        p.rgba = 0;
        p.color_valid = false;
    }
    if (!camera) {
        result.failure_reason = "camera absent; geometry preserved";
        return result;
    }
    const auto& c = *camera;
    try {
        if (scan_end < 0 || c.rgb_stamp < 0 || c.depth_stamp < 0 || !c.width ||
            !c.height || c.rgb.size() != size_t(c.width) * c.height * 3 ||
            c.depth.size() != size_t(c.width) * c.height ||
            !std::isfinite(c.fx) || !std::isfinite(c.fy) ||
            !std::isfinite(c.cx) || !std::isfinite(c.cy) || c.fx <= 0 ||
            c.fy <= 0 || maximum_pair_delta_ns < 0 ||
            !std::isfinite(tolerance) || tolerance < 0)
            throw std::runtime_error(
                "invalid camera geometry/payload or matching policy");
        if (std::max(std::abs(c.rgb_stamp - scan_end),
                     std::abs(c.depth_stamp - scan_end)) >
            maximum_pair_delta_ns)
            throw std::runtime_error(
                "camera pair outside acquisition-time bound; no stale reuse");
        result.paired = true;
        valid_transform(base_from_lidar);
        valid_transform(base_from_camera);
        const auto world_from_lidar = trajectory.at(scan_end) * base_from_lidar;
        const auto rgb_from_lidar = base_from_camera.inverse() *
                                    trajectory.at(c.rgb_stamp).inverse() *
                                    world_from_lidar;
        const auto depth_from_lidar = base_from_camera.inverse() *
                                      trajectory.at(c.depth_stamp).inverse() *
                                      world_from_lidar;
        result.tf_valid = true;
        const size_t pixel_count = size_t(c.width) * c.height;
        std::vector<double> z_buffer(pixel_count,
                                     std::numeric_limits<double>::infinity());
        std::vector<size_t> pixels(input.size(), pixel_count);
        std::vector<double> rgb_z(input.size());
        for (size_t i = 0; i < input.size(); ++i) {
            const Eigen::Vector3d point =
                rgb_from_lidar * input[i].xyz.cast<double>();
            size_t pixel;
            if (project(point, c, result.points[i].u, result.points[i].v,
                        pixel)) {
                pixels[i] = pixel;
                rgb_z[i] = point.z();
                z_buffer[pixel] = std::min(z_buffer[pixel], point.z());
            }
        }
        for (size_t i = 0; i < input.size(); ++i) {
            if (pixels[i] == pixel_count ||
                rgb_z[i] > z_buffer[pixels[i]] + tolerance)
                continue;
            const Eigen::Vector3d depth_point =
                depth_from_lidar * input[i].xyz.cast<double>();
            double u, v;
            size_t depth_pixel;
            if (!project(depth_point, c, u, v, depth_pixel))
                continue;
            const float measured = c.depth[depth_pixel];
            if (!std::isfinite(measured) || measured <= 0 ||
                std::abs(depth_point.z() - measured) > tolerance)
                continue;
            const size_t offset = pixels[i] * 3;
            result.points[i].rgba = 0xff000000u |
                                    (uint32_t(c.rgb[offset]) << 16) |
                                    (uint32_t(c.rgb[offset + 1]) << 8) |
                                    uint32_t(c.rgb[offset + 2]);
            result.points[i].color_valid = true;
            ++result.colored_points;
        }
    } catch (const std::exception& error) {
        result.failure_reason = error.what();
    }
    return result;
}
} // namespace indoor_sensing
