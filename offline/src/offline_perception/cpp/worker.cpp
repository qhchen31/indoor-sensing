// Offline pipe wrapper around the C++ core; no dataset paths or truth readers.
#include "perception/frontend.hpp"
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <type_traits>

namespace {
/// @brief Reads a trivially copyable little-endian scalar from stdin.
template <class T> T read() {
    static_assert(std::is_trivially_copyable<T>::value, "wire scalar");
    T value;
    if (!std::cin.read(reinterpret_cast<char*>(&value), sizeof(T)))
        throw std::runtime_error("truncated input packet");
    return value;
}
/// @brief Writes a little-endian scalar value to stdout.
template <class T> void write(T value) {
    std::cout.write(reinterpret_cast<const char*>(&value), sizeof(T));
}
/// @brief Reads a length-prefixed UTF-8/YAML metadata string (max 1 MiB) from stdin.
std::string read_text() {
    const auto size = read<uint32_t>();
    if (size > 1024 * 1024)
        throw std::runtime_error("oversize metadata");
    std::string value(size, '\0');
    if (!std::cin.read(value.data(), size))
        throw std::runtime_error("truncated metadata");
    return value;
}
/// @brief Writes a length-prefixed string to stdout.
void text(const std::string& value) {
    write<uint32_t>(value.size());
    std::cout.write(value.data(), value.size());
}
/// @brief Serializes a 4x4 SE(3) pose matrix in row-major double order to stdout.
void pose(const Eigen::Isometry3d& value) {
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            write<double>(value.matrix()(r, c));
}
} // namespace

/// @brief Sandboxed stdin/stdout worker driving Frontend over the binary IEW1 pipe protocol.
int main() {
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    try {
        const uint16_t endian = 1;
        if (*reinterpret_cast<const uint8_t*>(&endian) != 1)
            throw std::runtime_error("little-endian wire required");
        if (read<uint32_t>() != 0x314d4549)
            throw std::runtime_error("bad IEM1 protocol magic");
        const auto config = YAML::Load(read_text());
        const auto count = read<uint32_t>();
        if (count > 1000000)
            throw std::runtime_error("IMU working set bound exceeded");
        std::vector<indoor_sensing::Imu> imu;
        imu.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            indoor_sensing::Imu sample;
            sample.stamp = read<int64_t>();
            for (int j = 0; j < 3; ++j)
                sample.gyro[j] = read<double>();
            for (int j = 0; j < 3; ++j)
                sample.accel[j] = read<double>();
            imu.push_back(sample);
        }
        indoor_sensing::Frontend frontend(config["geometry"],
                                          config["parameters"], std::move(imu));
        write<uint32_t>(0x314b4f49); // IOK1, initialization completed.
        std::cout.flush();
        for (;;) {
            const auto tag = read<uint8_t>();
            if (tag == 'E')
                break;
            if (tag != 'S')
                throw std::runtime_error("unknown packet tag");
            indoor_sensing::RawScan scan;
            scan.index = read<uint32_t>();
            scan.start = read<int64_t>();
            scan.end = read<int64_t>();
            const auto n = read<uint32_t>();
            if (n > 1000000)
                throw std::runtime_error(
                    "scan point working set bound exceeded");
            scan.xyz.resize(n);
            scan.intensity.resize(n);
            scan.offsets.resize(n);
            for (auto& xyz : scan.xyz)
                for (int j = 0; j < 3; ++j)
                    xyz[j] = read<float>();
            for (auto& intensity : scan.intensity)
                intensity = read<float>();
            for (auto& offset : scan.offsets)
                offset = read<uint32_t>();
            const auto result = frontend.process(scan);
            write<uint8_t>('R');
            write<uint32_t>(scan.index);
            write<uint8_t>(result.valid);
            text(result.reason);
            write<double>(result.fitness);
            pose(result.base_pose);
            for (int i = 0; i < 3; ++i)
                write<double>(result.linear_velocity[i]);
            for (int i = 0; i < 3; ++i)
                write<double>(result.angular_velocity[i]);
            write<uint32_t>(result.points.size());
            for (const auto& p : result.points) {
                for (int i = 0; i < 3; ++i)
                    write<float>(p.xyz[i]);
                write<float>(p.intensity);
                write<uint32_t>(p.offset);
                write<uint16_t>(1);
                write<uint16_t>(0);
            }
            for (const auto& p : result.points)
                write<uint32_t>(p.raw_index);
            write<uint32_t>(result.continuous_imu_states.size());
            for (const auto& state : result.continuous_imu_states) {
                write<int64_t>(state.stamp);
                pose(frontend.base_pose(state));
            }
            std::cout.flush();
            std::cerr << "scan=" << scan.index << " valid=" << result.valid
                      << " points=" << result.points.size()
                      << " fitness=" << result.fitness
                      << " reason=" << result.reason << '\n';
        }
        if (!std::cout)
            throw std::runtime_error("output write failed");
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "estimate_worker: " << error.what() << '\n';
        return 2;
    }
}
