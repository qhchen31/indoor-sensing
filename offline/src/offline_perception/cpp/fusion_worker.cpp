// Offline binary input wrapper. Projection, visibility and color logic are C++.
#include "perception/fusion.hpp"
#include <iostream>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace {
/// @brief Reads a little-endian scalar from the binary IFU1 stdin stream.
template <class T> T read() {
    T value;
    if (!std::cin.read(reinterpret_cast<char*>(&value), sizeof(T)))
        throw std::runtime_error("truncated fusion packet");
    return value;
}
/// @brief Writes a little-endian scalar to stdout.
template <class T> void write(T value) {
    std::cout.write(reinterpret_cast<const char*>(&value), sizeof(T));
}
/// @brief Reads a length-prefixed YAML/string payload (max 1 MiB) from stdin.
std::string text() {
    auto n = read<uint32_t>();
    if (n > 1048576)
        throw std::runtime_error("oversize fusion metadata");
    std::string value(n, '\0');
    if (!std::cin.read(value.data(), n))
        throw std::runtime_error("truncated fusion metadata");
    return value;
}
/// @brief Parses and validates a rigid SE(3) extrinsic transform from a YAML node.
Eigen::Isometry3d transform(const YAML::Node& node) {
    auto t = node["translation"], q = node["quaternion_xyzw"];
    if (t.size() != 3 || q.size() != 4)
        throw std::runtime_error("missing fusion extrinsic");
    Eigen::Isometry3d value = Eigen::Isometry3d::Identity();
    value.translation() = Eigen::Vector3d(t[0].as<double>(), t[1].as<double>(),
                                          t[2].as<double>());
    Eigen::Quaterniond rotation(q[3].as<double>(), q[0].as<double>(),
                                q[1].as<double>(), q[2].as<double>());
    if (!value.translation().allFinite() || !rotation.coeffs().allFinite() ||
        std::abs(rotation.norm() - 1.) > 1e-6)
        throw std::runtime_error("invalid fusion extrinsic");
    value.linear() = rotation.toRotationMatrix();
    return value;
}
} // namespace

/// @brief Sandboxed stdin/stdout worker executing LiDAR-RGB-D fusion over the IFU1 pipe protocol.
int main() {
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    try {
        if (read<uint32_t>() != 0x31554649)
            throw std::runtime_error("bad IFU1 fusion magic");
        const auto config = YAML::Load(text());
        Eigen::Isometry3d base_from_lidar, base_from_camera;
        bool have_lidar = false, have_camera = false;
        for (const auto& t : config["frame_tree"]) {
            if (t["parent"].as<std::string>() != "base_link")
                continue;
            if (t["child"].as<std::string>() == "lidar_link") {
                base_from_lidar = transform(t);
                have_lidar = true;
            }
            if (t["child"].as<std::string>() == "camera_color_optical_frame") {
                base_from_camera = transform(t);
                have_camera = true;
            }
        }
        if (!have_lidar || !have_camera)
            throw std::runtime_error("fusion rig extrinsic absent");
        const auto pose_count = read<uint32_t>();
        if (!pose_count || pose_count > 1000000)
            throw std::runtime_error("fusion trajectory bound");
        std::vector<indoor_sensing::TimedPose> poses;
        poses.reserve(pose_count);
        for (uint32_t i = 0; i < pose_count; ++i) {
            indoor_sensing::TimedPose p;
            p.stamp = read<int64_t>();
            p.valid = read<uint8_t>();
            for (int r = 0; r < 4; ++r)
                for (int c = 0; c < 4; ++c)
                    p.odom_from_base.matrix()(r, c) = read<double>();
            poses.push_back(p);
        }
        const indoor_sensing::Trajectory trajectory(std::move(poses));
        write<uint32_t>(0x314b4f49);
        std::cout.flush();
        for (;;) {
            const auto tag = read<uint8_t>();
            if (tag == 'E')
                break;
            if (tag != 'S')
                throw std::runtime_error("unknown fusion tag");
            const auto sequence = read<uint32_t>();
            const auto end = read<int64_t>();
            const auto count = read<uint32_t>();
            if (count > 1000000)
                throw std::runtime_error("fusion cloud bound");
            std::vector<indoor_sensing::FusedPoint> points(count);
            for (auto& p : points) {
                for (int j = 0; j < 3; ++j)
                    p.xyz[j] = read<float>();
                p.intensity = read<float>();
                p.time_offset_ns = read<uint32_t>();
                p.source_id = read<uint16_t>();
                if (read<uint16_t>() != 0)
                    throw std::runtime_error("nonzero input point padding");
            }
            const bool paired = read<uint8_t>();
            indoor_sensing::CameraFrame camera;
            if (paired) {
                camera.rgb_stamp = read<int64_t>();
                camera.depth_stamp = read<int64_t>();
                camera.width = read<uint32_t>();
                camera.height = read<uint32_t>();
                camera.fx = read<double>();
                camera.fy = read<double>();
                camera.cx = read<double>();
                camera.cy = read<double>();
                const uint64_t pixels = uint64_t(camera.width) * camera.height;
                if (!pixels || pixels > 16000000)
                    throw std::runtime_error("fusion image bound");
                camera.rgb.resize(pixels * 3);
                camera.depth.resize(pixels);
                if (!std::cin.read(reinterpret_cast<char*>(camera.rgb.data()),
                                   camera.rgb.size()))
                    throw std::runtime_error("truncated fusion rgb");
                if (!std::cin.read(reinterpret_cast<char*>(camera.depth.data()),
                                   camera.depth.size() * sizeof(float)))
                    throw std::runtime_error("truncated fusion depth");
            }
            const auto result = indoor_sensing::fuse(
                points, end, paired ? &camera : nullptr, trajectory,
                base_from_lidar, base_from_camera,
                config["maximum_pair_delta_ns"].as<int64_t>(),
                config["occlusion_tolerance_m"].as<double>());
            write<uint8_t>('R');
            write<uint32_t>(sequence);
            write<uint8_t>(result.paired);
            write<uint8_t>(result.tf_valid);
            write<uint32_t>(result.colored_points);
            write<uint32_t>(result.failure_reason.size());
            std::cout.write(result.failure_reason.data(),
                            result.failure_reason.size());
            write<uint32_t>(result.points.size());
            for (const auto& p : result.points) {
                for (int j = 0; j < 3; ++j)
                    write<float>(p.xyz[j]);
                write<float>(p.intensity);
                write<uint32_t>(p.time_offset_ns);
                write<uint16_t>(p.source_id);
                write<uint16_t>(0);
                write<uint32_t>(p.rgba);
                write<uint8_t>(p.color_valid);
                write<uint8_t>(0);
                write<uint16_t>(0);
            }
            for (const auto& p : result.points) {
                write<double>(p.u);
                write<double>(p.v);
            }
            std::cout.flush();
        }
        if (!std::cout)
            throw std::runtime_error("fusion output write failed");
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "fusion_worker: " << error.what() << '\n';
        return 2;
    }
}
