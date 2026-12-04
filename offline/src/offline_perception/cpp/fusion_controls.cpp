#include "perception/fusion.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
/// @brief Throws std::runtime_error with @p reason when a fusion control assertion fails.
void require(bool value, const char* reason) {
    if (!value)
        throw std::runtime_error(reason);
}
/// @brief Builds a minimal 3x3 synthetic RGB-D CameraFrame at the specified exposure timestamps.
indoor_sensing::CameraFrame camera(int64_t rgb = 10000000,
                                   int64_t depth = 10000000) {
    indoor_sensing::CameraFrame c;
    c.rgb_stamp = rgb;
    c.depth_stamp = depth;
    c.width = c.height = 3;
    c.fx = c.fy = 1;
    c.cx = c.cy = 1;
    c.rgb.resize(27);
    c.depth.assign(9, 2.f);
    for (size_t i = 0; i < 9; ++i) {
        c.rgb[i * 3] = uint8_t(10 + i);
        c.rgb[i * 3 + 1] = 20;
        c.rgb[i * 3 + 2] = 30;
    }
    return c;
}
/// @brief Constructs a synthetic FusedPoint with fixed metadata at (@p x, @p y, @p z).
indoor_sensing::FusedPoint point(float x = 0, float y = 0, float z = 2) {
    indoor_sensing::FusedPoint p;
    p.xyz = Eigen::Vector3f(x, y, z);
    p.intensity = 123;
    p.time_offset_ns = 123456;
    p.source_id = 7;
    return p;
}
} // namespace
/// @brief Analytic control suite for exposure-time projection, occlusion, and geometry preservation.
int main() {
    const auto identity = Eigen::Isometry3d::Identity();
    indoor_sensing::Trajectory stationary(
        {{0, identity, true}, {10000000, identity, true}});
    auto c = camera();
    const auto input = point();
    auto result = indoor_sensing::fuse({input}, 10000000, &c, stationary,
                                       identity, identity);
    require(result.paired && result.tf_valid && result.colored_points == 1,
            "static visible point uncolored");
    require(result.points[0].rgba == 0xff0e141eu, "RGBA channel packing wrong");
    require(result.points[0].xyz == input.xyz &&
                result.points[0].time_offset_ns == input.time_offset_ns &&
                result.points[0].source_id == 7 &&
                result.points[0].intensity == 123,
            "input geometry/provenance changed");
    result = indoor_sensing::fuse({point(1, 0, 2)}, 10000000, &c, stationary,
                                  identity, identity);
    require(result.colored_points == 1,
            "optical z confused with Euclidean range");
    c.depth[4] = std::numeric_limits<float>::quiet_NaN();
    result = indoor_sensing::fuse({input}, 10000000, &c, stationary, identity,
                                  identity);
    require(result.colored_points == 0 && result.points.size() == 1 &&
                result.points[0].rgba == 0,
            "NaN manufactured color or removed geometry");
    c = camera();
    c.depth.assign(9, 1.f);
    result = indoor_sensing::fuse({point(0, 0, 1), point(0, 0, 2)}, 10000000,
                                  &c, stationary, identity, identity);
    require(result.colored_points == 1 && result.points[0].color_valid &&
                !result.points[1].color_valid,
            "occluded far point colored");
    result = indoor_sensing::fuse({input}, 10000000, nullptr, stationary,
                                  identity, identity);
    require(!result.paired && !result.tf_valid &&
                !result.failure_reason.empty() && result.points.size() == 1,
            "camera absent did not preserve geometry/failure");
    auto moving = identity;
    moving.translation().x() = 1.;
    indoor_sensing::Trajectory translated(
        {{0, identity, true}, {10000000, moving, true}});
    c = camera(0, 5000000);
    result = indoor_sensing::fuse({input}, 10000000, &c, translated, identity,
                                  identity);
    require(result.colored_points == 1 &&
                std::abs(result.points[0].u - 1.5) < 1e-12,
            "RGB-time motion compensation wrong");
    require(result.points[0].rgba == 0xff0f141eu,
            "color sampled at scan-end instead of RGB time");
    indoor_sensing::Trajectory invalid({{0, identity, true},
                                        {5000000, identity, false},
                                        {10000000, identity, true}});
    bool rejected = false;
    try {
        invalid.at(2500000);
    } catch (const std::exception&) {
        rejected = true;
    }
    require(rejected, "interpolated across invalid pose");
    c = camera(-1, 0);
    result = indoor_sensing::fuse({input}, 10000000, &c, translated, identity,
                                  identity);
    require(!result.tf_valid && result.colored_points == 0,
            "extrapolated missing temporal pose");
    std::cout << "C++ fusion controls: projection, async motion, depth-z, "
                 "occlusion, NaN, geometry and invalid trajectory PASS\n";
    return 0;
}
