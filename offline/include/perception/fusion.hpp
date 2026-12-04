#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <string>
#include <vector>

namespace indoor_sensing {
struct TimedPose {
    int64_t stamp;
    Eigen::Isometry3d odom_from_base;
    bool valid;
};
/// @brief Time-ordered SE(3) trajectory supporting linear translation / SLERP rotation interpolation.
class Trajectory {
public:
    /// @brief Constructs a validated, strictly increasing trajectory from timed poses.
    explicit Trajectory(std::vector<TimedPose> poses);
    /// @brief Evaluates the SE(3) pose odom_from_base at @p stamp (ns) without extrapolating or crossing invalid states.
    Eigen::Isometry3d at(int64_t stamp) const;

private:
    std::vector<TimedPose> poses_;
};
struct CameraFrame {
    int64_t rgb_stamp, depth_stamp;
    uint32_t width, height;
    double fx, fy, cx, cy;
    std::vector<uint8_t> rgb; // packed rgb8, no row padding in this private API
    std::vector<float> depth; // optical z metres, NaN remains invalid
};
struct FusedPoint {
    Eigen::Vector3f xyz;
    float intensity;
    uint32_t time_offset_ns;
    uint16_t source_id;
    uint32_t rgba = 0;
    bool color_valid = false;
    double u = 0,
           v = 0; // diagnostic analytic projection, never rounded geometry
};
struct FusionResult {
    std::vector<FusedPoint> points;
    bool paired = false, tf_valid = false;
    uint32_t colored_points = 0;
    std::string failure_reason;
};
/// @brief Projects a deskewed scan-end LiDAR cloud into RGB and depth camera exposure frames.
/// @details Preserves exact input XYZ geometry for all points; unoccluded in-view points
/// passing the optical-z depth consistency check receive 0xAARRGGBB color (color_valid = true).
FusionResult fuse(const std::vector<FusedPoint>& input, int64_t scan_end,
                  const CameraFrame* camera, const Trajectory& trajectory,
                  const Eigen::Isometry3d& base_from_lidar,
                  const Eigen::Isometry3d& base_from_camera,
                  int64_t maximum_pair_delta_ns = 33000000,
                  double occlusion_tolerance_m = .03);
} // namespace indoor_sensing
