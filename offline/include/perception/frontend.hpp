#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace indoor_sensing {
struct Imu {
    int64_t stamp;
    Eigen::Vector3d gyro, accel;
};
struct State {
    int64_t stamp;
    Eigen::Quaterniond rotation;
    Eigen::Vector3d position, velocity;
};
struct RawScan {
    uint32_t index;
    int64_t start, end;
    std::vector<Eigen::Vector3f> xyz;
    std::vector<float> intensity;
    std::vector<uint32_t> offsets;
};
struct ProcessedPoint {
    Eigen::Vector3f xyz;
    float intensity;
    uint32_t offset, raw_index;
};
struct Result {
    bool valid = false;
    std::string reason;
    double fitness = 0.;
    Eigen::Isometry3d base_pose = Eigen::Isometry3d::Identity();
    Eigen::Vector3d linear_velocity = Eigen::Vector3d::Zero();
    Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
    std::vector<ProcessedPoint> points;
    std::vector<State> continuous_imu_states;
};

class Frontend {
public:
    Frontend(const YAML::Node& geometry, const YAML::Node& parameters,
             std::vector<Imu> imu);
    Result process(const RawScan& scan);
    Eigen::Isometry3d base_pose(const State& state) const;

private:
    Imu measurement(int64_t stamp) const;
    std::vector<State> propagate(int64_t end);
    std::vector<ProcessedPoint> deskew(const RawScan&,
                                       const std::vector<State>&) const;
    std::vector<Eigen::Vector3f>
    representatives(const std::vector<ProcessedPoint>&, double) const;
    void update_map(const std::vector<ProcessedPoint>&,
                    const Eigen::Isometry3d&);
    YAML::Node parameters_;
    std::vector<Imu> imu_;
    Eigen::Vector3d gyro_bias_;
    Eigen::Isometry3d base_from_imu_, imu_from_lidar_;
    State state_;
    std::vector<Eigen::Vector3f> map_;
    bool failed_ = false;
};
} // namespace indoor_sensing
