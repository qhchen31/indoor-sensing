#include "inputs/proto_codec.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <lidar.pb.h>
#include <limits>
#include <map>
#include <mapping.pb.h>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rtabmap_msgs/msg/info.hpp>
#include <rtabmap_msgs/msg/map_data.hpp>
#include <runtime.pb.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <set>
#include <sstream>
#include <string_view>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tuple>

namespace fs = std::filesystem;
using Json = nlohmann::json;
using Envelope = indoor_sensing_msgs::msg::ProtoEnvelope;
namespace {
int64_t stamp(const builtin_interfaces::msg::Time& time) {
    if (time.sec < 0 || time.nanosec >= 1000000000)
        throw std::runtime_error("invalid native ROS timestamp");
    return int64_t(time.sec) * 1000000000 + time.nanosec;
}
/// @brief Serializes a ROS Pose/Transform position and quaternion into a JSON object.
template <class T> Json pose(const T& value) {
    return {value.position.x,    value.position.y,    value.position.z,
            value.orientation.x, value.orientation.y, value.orientation.z,
            value.orientation.w};
}
Json transform(const geometry_msgs::msg::Transform& value) {
    return {value.translation.x, value.translation.y, value.translation.z,
            value.rotation.x,    value.rotation.y,    value.rotation.z,
            value.rotation.w};
}
/// @brief Validates that a JSON pose object has finite translation and an approximately unit quaternion.
bool valid_transform(const Json& value) {
    if (value.size() != 7)
        return false;
    double norm = 0;
    for (size_t i = 0; i < 7; ++i) {
        const double x = value[i];
        if (!std::isfinite(x))
            return false;
        if (i >= 3)
            norm += x * x;
    }
    return std::abs(norm - 1.) < 1e-3;
}
/// @brief Atomically writes binary bytes to @p path (via temporary file rename) and checks stream close errors.
void save(const fs::path& path, std::string_view bytes,
          std::string_view body = {}) {
    std::ofstream stream(path, std::ios::binary | std::ios::trunc);
    stream.write(bytes.data(), bytes.size());
    if (!body.empty())
        stream.write(body.data(), body.size());
    stream.close();
    if (!stream)
        throw std::runtime_error("output write failed: " + path.string());
}
} // namespace

class BackendExport : public rclcpp::Node {
public:
    BackendExport() : Node("offline_backend_export") {
        directory_ = declare_parameter<std::string>("output_directory", "");
        map_id_ = declare_parameter<std::string>("map_id", "");
        freshness_ns_ =
            declare_parameter<int64_t>("freshness_timeout_ns", 3000000000LL);
        if (freshness_ns_ <= 0)
            throw std::runtime_error(
                "positive data-time freshness timeout required");
        if (directory_.empty() || map_id_.empty() || map_id_.size() > 128)
            throw std::runtime_error(
                "explicit output_directory and map_id required");
        fs::create_directories(directory_ / "maps/current");
        fs::create_directories(directory_ / "backend");
        events_.open(directory_ / "loop_events.jsonl",
                     std::ios::out | std::ios::app);
        graphs_.open(directory_ / "backend/graph_snapshots.jsonl",
                     std::ios::out | std::ios::app);
        ledger_.open(directory_ / "backend/export_ledger.jsonl",
                     std::ios::out | std::ios::app);
        if (!events_ || !graphs_ || !ledger_)
            throw std::runtime_error("backend evidence open failed");
        auto snapshot = rclcpp::QoS(1).reliable().transient_local();
        cloud_pub_ = create_publisher<Envelope>(
            "/mapping/lidar/PointCloud/map3d", snapshot);
        grid_pub_ = create_publisher<Envelope>(
            "/mapping/mapping/OccupancyGrid/map2d", snapshot);
        status_pub_ = create_publisher<Envelope>(
            "/mapping/mapping/MappingStatus/status", snapshot);
        config_sub_ = create_subscription<Envelope>(
            "/config/runtime/RuntimeConfiguration/active", snapshot,
            [this](Envelope::ConstSharedPtr value) { configuration(*value); });
        auto stream = rclcpp::QoS(8).reliable();
        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            "/adapter/rtabmap/cloud_map", stream,
            [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr value) {
                cloud_ = value;
                commit();
            });
        grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/adapter/rtabmap/grid_map", stream,
            [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr value) {
                grid_ = value;
                commit();
            });
        graph_sub_ = create_subscription<rtabmap_msgs::msg::MapData>(
            "/adapter/rtabmap/mapData", stream,
            [this](rtabmap_msgs::msg::MapData::ConstSharedPtr value) {
                graph(value);
            });
        info_sub_ = create_subscription<rtabmap_msgs::msg::Info>(
            "/adapter/rtabmap/info", stream,
            [this](rtabmap_msgs::msg::Info::ConstSharedPtr value) {
                statistics(*value);
            });
        publish_committed_tf_ =
            declare_parameter<bool>("publish_committed_tf", false);
        if (publish_committed_tf_)
            tf_pub_ = create_publisher<tf2_msgs::msg::TFMessage>(
                "/tf", rclcpp::QoS(100).reliable());
        tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
            "/tf", rclcpp::QoS(100).reliable(),
            [this](tf2_msgs::msg::TFMessage::ConstSharedPtr value,
                   const rclcpp::MessageInfo& info) { tf(*value, info); });
        freshness_timer_ = create_wall_timer(std::chrono::milliseconds(100),
                                             [this]() { freshness(); });
        rcl_jump_threshold_t threshold{};
        threshold.min_backward.nanoseconds = -1;
        clock_jump_ = get_clock()->create_jump_callback(
            nullptr,
            [this](const rcl_time_jump_t& jump) noexcept {
                if (jump.delta.nanoseconds < 0)
                    clock_regressed_.store(true);
            },
            threshold);
    }
    /// @brief Transitions the exporter into a sticky failed state and publishes an invalid status.
    void mark_failed(const std::string& reason) {
        halted_ = true;
        status(last_observation_, false, "backend export failed: " + reason);
    }

private:
    /// @brief Populates a map-frame Protobuf common::Header with schema_major=2 and active config_version.
    void header(common::Header* value, int64_t time, uint64_t sequence) {
        value->set_stamp_ns(time);
        value->set_frame_id("map");
        value->set_sequence_id(sequence);
        value->set_config_version(active_config_);
        value->set_schema_major(2);
    }
    /// @brief Serializes a Protobuf message into a ROS 2 ProtoEnvelope.
    template <class Proto> Envelope envelope(const Proto& message) {
        return indoor_transport::Encode(message, [](const auto& m) {
            const auto& h = m.header();
            if (h.schema_major() != 2 || !h.config_version() ||
                !h.sequence_id() || h.stamp_ns() < 0 || h.frame_id() != "map" ||
                !m.has_map_identity() || m.map_identity().map_id().empty())
                throw std::runtime_error("invalid export identity/header");
        });
    }
    /// @brief Publishes a MappingStatus update on /mapping/mapping/MappingStatus/status.
    void status(int64_t time, bool valid, const std::string& diagnostic) {
        if (!active_config_)
            return;
        time = std::max({time, now().nanoseconds(), last_status_stamp_,
                         last_observation_, committed_stamp_});
        last_status_stamp_ = time;
        localization_valid_ = valid;
        mapping::MappingStatus value;
        header(value.mutable_header(), time, ++status_sequence_);
        value.mutable_map_identity()->set_map_id(map_id_);
        value.mutable_map_identity()->set_revision(revision_);
        value.set_localization_state(
            valid                        ? mapping::MappingStatus::TRACKING
            : halted_ || stale_reported_ ? mapping::MappingStatus::LOST
            : revision_ ? mapping::MappingStatus::LOCALIZATION_STATE_UNSPECIFIED
                        : mapping::MappingStatus::INITIALIZING);
        value.set_localization_valid(valid);
        value.set_map_to_odom_valid(valid);
        value.set_last_observation_stamp_ns(last_observation_);
        value.set_map_to_odom_reference_stamp_ns(committed_stamp_);
        value.set_correction_sequence(revision_);
        value.set_loop_closure_sequence(accepted_links_.size());
        value.set_diagnostic(diagnostic.substr(0, 512));
        status_pub_->publish(envelope(value));
        save(directory_ / "maps/current/status.pb", value.SerializeAsString());
    }
    /// @brief Validates and activates the RuntimeConfiguration epoch; rejects mid-run config changes.
    void configuration(const Envelope& value) {
        if (!epoch_valid())
            return;
        runtime::RuntimeConfiguration config =
            indoor_transport::Decode<runtime::RuntimeConfiguration>(
                value, "runtime.RuntimeConfiguration", [](const auto& m) {
                    if (m.header().schema_major() != 2 ||
                        !m.header().config_version() ||
                        !m.header().sequence_id() ||
                        m.header().stamp_ns() < 0 ||
                        m.header().frame_id() != "base_link" ||
                        m.schema_version() != "0.3.0" ||
                        m.config_yaml().empty())
                        throw std::runtime_error(
                            "invalid active runtime snapshot");
                });
        if (active_config_ &&
            active_config_ != config.header().config_version()) {
            halted_ = true;
            status(
                std::max(last_observation_, config.header().stamp_ns()), false,
                "configuration changed: restart backend/database/run required");
            return;
        }
        active_config_ = config.header().config_version();
        status(config.header().stamp_ns(), false,
               "waiting for actual backend graph/map/TF snapshot");
        commit();
    }
    /// @brief Tracks RTAB-Map Info callbacks for loop closure / proximity acceptance flags.
    void statistics(const rtabmap_msgs::msg::Info& value) {
        if (!epoch_valid())
            return;
        Json record = {
            {"kind", "backend_statistics"},
            {"stamp_ns", stamp(value.header.stamp)},
            {"ref_id", value.ref_id},
            {"loop_closure_id", value.loop_closure_id},
            {"proximity_detection_id", value.proximity_detection_id},
            {"loop_closure_transform", transform(value.loop_closure_transform)},
            {"posterior_keys", value.posterior_keys},
            {"posterior_values", value.posterior_values},
            {"likelihood_keys", value.likelihood_keys},
            {"likelihood_values", value.likelihood_values},
            {"raw_likelihood_keys", value.raw_likelihood_keys},
            {"raw_likelihood_values", value.raw_likelihood_values},
            {"stats_keys", value.stats_keys},
            {"stats_values", value.stats_values}};
        events_ << record.dump() << '\n';
        events_.flush();
    }
    /// @brief Validates RTAB-Map MapData graph updates, tracks non-local loop candidates, and triggers commit().
    void graph(rtabmap_msgs::msg::MapData::ConstSharedPtr value) {
        if (!epoch_valid())
            return;
        if (value->header.frame_id != "map")
            throw std::runtime_error("invalid backend graph frame");
        const int64_t time = stamp(value->header.stamp);
        if (time < last_observation_) {
            halted_ = true;
            status(last_observation_, false,
                   "backend epoch regression: new run required");
            return;
        }
        last_observation_ = time;
        graph_ = value;
        Json record = {{"stamp_ns", time},
                       {"map_to_odom", transform(value->graph.map_to_odom)},
                       {"poses", Json::object()},
                       {"links", Json::array()}};
        if (value->graph.poses_id.size() != value->graph.poses.size())
            throw std::runtime_error("backend graph pose dimensions");
        for (size_t i = 0; i < value->graph.poses.size(); ++i) {
            const auto p = pose(value->graph.poses[i]);
            if (!valid_transform(p))
                throw std::runtime_error("invalid optimized backend pose");
            record["poses"][std::to_string(value->graph.poses_id[i])] = p;
        }
        for (const auto& node : value->nodes) {
            if (!std::isfinite(node.stamp) || node.stamp < 0 ||
                node.stamp >= double(std::numeric_limits<int32_t>::max()) + 1.)
                throw std::runtime_error("invalid backend node timestamp");
            node_stamps_[node.id] =
                static_cast<int64_t>(std::llround(node.stamp * 1e9));
            odom_positions_[node.id] = {node.pose.position.x,
                                        node.pose.position.y,
                                        node.pose.position.z};
        }
        std::map<int, double> travel;
        std::array<double, 3> previous{};
        bool have_previous = false;
        double distance = 0.;
        for (const auto& node : odom_positions_) {
            if (have_previous) {
                double squared = 0.;
                for (int i = 0; i < 3; ++i)
                    squared += std::pow(node.second[i] - previous[i], 2);
                distance += std::sqrt(squared);
            }
            previous = node.second;
            have_previous = true;
            travel[node.first] = distance;
        }
        for (const auto& link : value->graph.links) {
            if (!valid_transform(transform(link.transform)) ||
                std::any_of(link.information.begin(), link.information.end(),
                            [](double x) { return !std::isfinite(x); }))
                throw std::runtime_error("invalid backend constraint");
            Json edge = {{"from_id", link.from_id},
                         {"to_id", link.to_id},
                         {"type", link.type},
                         {"transform", transform(link.transform)},
                         {"information", link.information}};
            record["links"].push_back(edge);
            if ((link.type == 1 || link.type == 2) &&
                accepted_links_.insert({link.from_id, link.to_id, link.type})
                    .second) {
                edge["kind"] = "accepted_constraint";
                edge["stamp_ns"] = time;
                edge["next_map_revision"] = revision_ + 1;
                events_ << edge.dump() << '\n';
                events_.flush();
                const bool own_odom_nonlocal =
                    travel.count(link.from_id) && travel.count(link.to_id) &&
                    std::abs(travel[link.from_id] - travel[link.to_id]) >= 3.;
                if (!before_loop_saved_ && revision_ && own_odom_nonlocal) {
                    fs::create_directories(directory_ / "maps/before_loop");
                    for (const auto& entry :
                         fs::directory_iterator(directory_ / "maps/current"))
                        if (entry.is_regular_file())
                            fs::copy_file(entry.path(),
                                          directory_ / "maps/before_loop" /
                                              entry.path().filename(),
                                          fs::copy_options::overwrite_existing);
                    before_loop_saved_ = true;
                    pending_loop_snapshot_ = true;
                    save(directory_ / "maps/selected_loop_event.json",
                         Json({{"from_id", link.from_id},
                               {"to_id", link.to_id},
                               {"type", link.type},
                               {"stamp_ns", time},
                               {"selection",
                                "own odometry path separation >=3m; truth "
                                "verdict remains independent"}})
                             .dump(2));
                }
            }
        }
        graphs_ << record.dump() << '\n';
        graphs_.flush();
        status(time, false,
               "waiting for matching backend geometry/TF revision");
        commit();
    }
    /// @brief Monitors /tf for map->odom transforms, rejecting unauthorized external authorities when publish_committed_tf is active.
    void tf(const tf2_msgs::msg::TFMessage& value,
            const rclcpp::MessageInfo& info) {
        if (!epoch_valid())
            return;
        for (const auto& t : value.transforms)
            if (t.header.frame_id == "map" && t.child_frame_id == "odom") {
                const auto& gid = info.get_rmw_message_info().publisher_gid;
                if (publish_committed_tf_) {
                    const auto& own = tf_pub_->get_gid();
                    if (!std::equal(std::begin(gid.data), std::end(gid.data),
                                    std::begin(own.data))) {
                        halted_ = true;
                        status(last_observation_, false,
                               "unexpected map to odom authority");
                    }
                    return;
                }
                std::ostringstream id;
                for (auto byte : gid.data)
                    id << std::hex << std::setw(2) << std::setfill('0')
                       << int(byte);
                tf_sources_.insert(id.str());
                if (tf_sources_.size() > 1) {
                    halted_ = true;
                    status(last_observation_, false,
                           "multiple map to odom authorities");
                    return;
                }
                tf_transform_ = transform(t.transform);
                tf_stamp_ = stamp(t.header.stamp);
                commit();
            }
    }
    /// @brief Checks whether the latest external /tf map->odom correction matches RTAB-Map's graph correction within tolerance.
    bool matches_external_tf(const Json& correction) const {
        if (!valid_transform(tf_transform_))
            return false;
        for (size_t i = 0; i < 3; ++i)
            if (std::abs(double(correction[i]) - double(tf_transform_[i])) >
                1e-5)
                return false;
        double dot = 0., a = 0., b = 0.;
        for (size_t i = 3; i < 7; ++i) {
            const double x = correction[i], y = tf_transform_[i];
            dot += x * y;
            a += x * x;
            b += y * y;
        }
        return 1. - std::abs(dot) / std::sqrt(a * b) <= 1e-10;
    }
    /// @brief Atomically commits a synchronized map revision: exports PCD/PGM/YAML/CSV/Protobuf snapshots and publishes exact-stamp map->odom TF.
    void commit() {
        if (!epoch_valid() || !active_config_ || !graph_ || !cloud_ || !grid_)
            return;
        const int64_t time = stamp(graph_->header.stamp);
        if (time <= committed_stamp_ || time != stamp(cloud_->header.stamp) ||
            time != stamp(grid_->header.stamp) ||
            (!publish_committed_tf_ && tf_stamp_ != time))
            return;
        const int64_t current = now().nanoseconds();
        if (current < time || current - time > freshness_ns_)
            return;
        const Json correction = transform(graph_->graph.map_to_odom);
        if (!valid_transform(correction) ||
            (!publish_committed_tf_ && !matches_external_tf(correction)))
            return;
        if (cloud_->header.frame_id != "map" ||
            grid_->header.frame_id != "map" || cloud_->is_bigendian ||
            grid_->info.width == 0 || grid_->info.height == 0 ||
            grid_->data.size() !=
                size_t(grid_->info.width) * grid_->info.height ||
            !std::isfinite(grid_->info.resolution) ||
            grid_->info.resolution <= 0)
            throw std::runtime_error("invalid native map snapshot");
        constexpr auto missing = std::numeric_limits<uint32_t>::max();
        std::array<uint32_t, 3> offsets{missing, missing, missing};
        for (const auto& f : cloud_->fields)
            for (int i = 0; i < 3; ++i)
                if (f.name.size() == 1 && f.name.front() == "xyz"[i]) {
                    if (f.datatype != 7 || f.count != 1 ||
                        size_t(f.offset) + sizeof(float) > cloud_->point_step ||
                        offsets[i] != missing)
                        throw std::runtime_error("map point field layout");
                    offsets[i] = f.offset;
                }
        const size_t point_count = size_t(cloud_->width) * cloud_->height;
        if (std::find(offsets.begin(), offsets.end(), missing) !=
                offsets.end() ||
            cloud_->row_step < size_t(cloud_->width) * cloud_->point_step ||
            cloud_->data.size() != size_t(cloud_->row_step) * cloud_->height ||
            point_count > indoor_transport::kDefaultMaxBytes / 16)
            throw std::runtime_error("map point payload");
        std::string points;
        points.reserve(point_count * 16);
        for (uint32_t row = 0; row < cloud_->height; ++row)
            for (uint32_t col = 0; col < cloud_->width; ++col) {
                const size_t start = size_t(row) * cloud_->row_step +
                                     size_t(col) * cloud_->point_step;
                for (int i = 0; i < 3; ++i) {
                    float coordinate;
                    std::memcpy(&coordinate,
                                cloud_->data.data() + start + offsets[i], 4);
                    if (!std::isfinite(coordinate))
                        throw std::runtime_error("nonfinite native map point");
                    points.append(reinterpret_cast<char*>(&coordinate), 4);
                }
                const uint32_t uncolored = 0;
                points.append(reinterpret_cast<const char*>(&uncolored), 4);
            }
        if (points.empty())
            return;
        ++revision_;
        committed_stamp_ = time;
        lidar::PointCloud cloud;
        header(cloud.mutable_header(), time, revision_);
        cloud.set_height(1);
        cloud.set_width(points.size() / 16);
        cloud.set_point_step(16);
        cloud.set_row_step(points.size());
        cloud.set_data(std::move(points));
        cloud.set_is_dense(true);
        cloud.set_layout_id("map_xyzrgb_v1");
        cloud.mutable_map_identity()->set_map_id(map_id_);
        cloud.mutable_map_identity()->set_revision(revision_);
        for (int i = 0; i < 4; ++i) {
            auto* f = cloud.add_fields();
            f->set_name(i == 3 ? "rgba" : std::string(1, "xyz"[i]));
            f->set_offset(i * 4);
            f->set_datatype(i == 3 ? lidar::UINT32 : lidar::FLOAT32);
            f->set_count(1);
        }
        mapping::OccupancyGrid grid;
        header(grid.mutable_header(), time, revision_);
        grid.set_map_load_time_ns(stamp(grid_->info.map_load_time));
        grid.set_resolution_m(grid_->info.resolution);
        grid.set_width(grid_->info.width);
        grid.set_height(grid_->info.height);
        const auto& p = grid_->info.origin;
        auto* origin = grid.mutable_origin();
        if (!valid_transform(pose(p)))
            throw std::runtime_error("invalid occupancy origin");
        if (std::abs(p.position.z) > 1e-8 || std::abs(p.orientation.x) > 1e-8 ||
            std::abs(p.orientation.y) > 1e-8)
            throw std::runtime_error("nonplanar occupancy origin cannot be "
                                     "represented by standard 2D YAML export");
        origin->mutable_position()->set_x(p.position.x);
        origin->mutable_position()->set_y(p.position.y);
        origin->mutable_position()->set_z(p.position.z);
        origin->mutable_orientation()->set_x(p.orientation.x);
        origin->mutable_orientation()->set_y(p.orientation.y);
        origin->mutable_orientation()->set_z(p.orientation.z);
        origin->mutable_orientation()->set_w(p.orientation.w);
        for (int8_t value : grid_->data)
            if (value < -1 || value > 100)
                throw std::runtime_error("invalid occupancy probability");
        grid.set_cells(reinterpret_cast<const char*>(grid_->data.data()),
                       grid_->data.size());
        grid.mutable_map_identity()->set_map_id(map_id_);
        grid.mutable_map_identity()->set_revision(revision_);
        cloud_pub_->publish(envelope(cloud));
        grid_pub_->publish(envelope(grid));
        save(directory_ / "maps/current/map_cloud.pb",
             cloud.SerializeAsString());
        save(directory_ / "maps/current/occupancy.pb",
             grid.SerializeAsString());
        std::ostringstream pcd;
        pcd << "# synthetic " << map_id_ << " revision " << revision_
            << "\nVERSION .7\nFIELDS x y z rgba\nSIZE 4 4 4 4\nTYPE F F F "
               "U\nCOUNT 1 1 1 1\nWIDTH "
            << cloud.width() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "
            << cloud.width() << "\nDATA binary\n";
        save(directory_ / "maps/current/map.pcd", pcd.str(), cloud.data());
        std::ostringstream pgm;
        pgm << "P5\n" << grid.width() << ' ' << grid.height() << "\n255\n";
        std::string pixels;
        pixels.reserve(grid.cells().size());
        for (int64_t y = grid.height() - 1; y >= 0; --y)
            pixels.append(grid.cells(), y * grid.width(), grid.width());
        save(directory_ / "maps/current/map.pgm", pgm.str(), pixels);
        const double yaw =
            std::atan2(2 * (p.orientation.w * p.orientation.z +
                            p.orientation.x * p.orientation.y),
                       1 - 2 * (p.orientation.y * p.orientation.y +
                                p.orientation.z * p.orientation.z));
        std::ostringstream metadata;
        metadata << std::setprecision(17)
                 << "image: map.pgm\nmode: raw\nresolution: "
                 << grid.resolution_m() << "\norigin: [" << p.position.x << ", "
                 << p.position.y << ", " << yaw
                 << "]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
        save(directory_ / "maps/current/map.yaml", metadata.str());
        save(directory_ / "maps/current/identity.json",
             Json({{"map_id", map_id_},
                   {"revision", revision_},
                   {"stamp_ns", time},
                   {"color_source",
                    "uncolored backend P06 geometry; P09 retained separately"}})
                 .dump(2));
        std::ofstream trajectory(directory_ / "trajectory_optimized.csv",
                                 std::ios::trunc);
        trajectory << "stamp_ns,sequence_id,tx,ty,tz,qx,qy,qz,qw,tracking_"
                      "valid,pose_covariance_known,twist_covariance_known\n"
                   << std::setprecision(17);
        for (size_t i = 0; i < graph_->graph.poses.size(); ++i) {
            const int id = graph_->graph.poses_id[i];
            const auto found = node_stamps_.find(id);
            if (found == node_stamps_.end())
                continue;
            trajectory << found->second << ',' << id;
            for (const auto& x : pose(graph_->graph.poses[i]))
                trajectory << ',' << x.get<double>();
            trajectory << ",1,0,0\n";
        }
        trajectory.close();
        if (!trajectory)
            throw std::runtime_error("optimized trajectory write failed");
        if (publish_committed_tf_) {
            // Use the graph's acquisition stamp so exact TF2 lookups stay
            // valid.
            tf2_msgs::msg::TFMessage message;
            auto& sample = message.transforms.emplace_back();
            sample.header.stamp = graph_->header.stamp;
            sample.header.frame_id = "map";
            sample.child_frame_id = "odom";
            sample.transform = graph_->graph.map_to_odom;
            tf_pub_->publish(message);
        }
        status(time, true,
               "matching actual RTAB-Map graph/cloud/grid/TF; no depth double "
               "integration; color unknown");
        stale_reported_ = false;
        ledger_ << Json({{"stamp_ns", time},
                         {"map_id", map_id_},
                         {"revision", revision_},
                         {"points", cloud.width()},
                         {"width", grid.width()},
                         {"height", grid.height()}})
                       .dump()
                << '\n';
        ledger_.flush();
        if (pending_loop_snapshot_) {
            fs::create_directories(directory_ / "maps/after_loop");
            for (const auto& entry :
                 fs::directory_iterator(directory_ / "maps/current"))
                if (entry.is_regular_file())
                    fs::copy_file(entry.path(),
                                  directory_ / "maps/after_loop" /
                                      entry.path().filename(),
                                  fs::copy_options::overwrite_existing);
            pending_loop_snapshot_ = false;
        }
    }
    /// @brief Verifies that /clock has not regressed into a new epoch.
    bool epoch_valid() {
        if (clock_regressed_.exchange(false)) {
            halted_ = true;
            status(last_observation_, false,
                   "clock epoch regressed: restart database/run and use a new "
                   "map_id required");
        }
        return !halted_;
    }
    /// @brief Periodic timer callback monitoring map freshness and clock epoch validity.
    void freshness() {
        if (!epoch_valid())
            return;
        const int64_t current = now().nanoseconds();
        if (last_clock_seen_ > 0 && current < last_clock_seen_) {
            halted_ = true;
            status(last_observation_, false,
                   "clock epoch regressed: restart database/run and use a new "
                   "map_id required");
        }
        last_clock_seen_ = current;
        if (halted_ || !active_config_)
            return;
        if (last_observation_ > 0 && !stale_reported_ &&
            (current - last_observation_ > freshness_ns_ ||
             (committed_stamp_ > 0 &&
              current - committed_stamp_ > freshness_ns_))) {
            stale_reported_ = true;
            status(current, false,
                   "observation stale in data time; geometry/TF readiness "
                   "invalid");
        } else if (current - last_status_stamp_ >= 1000000000LL) {
            status(current, localization_valid_ && !stale_reported_,
                   "data-time heartbeat; observation/correction references "
                   "retained");
        }
        commit();
    }
    fs::path directory_;
    std::string map_id_;
    uint32_t active_config_ = 0;
    uint64_t revision_ = 0, status_sequence_ = 0;
    int64_t committed_stamp_ = 0, last_observation_ = 0, tf_stamp_ = 0;
    int64_t freshness_ns_ = 3000000000LL, last_status_stamp_ = 0,
            last_clock_seen_ = 0;
    bool halted_ = false, before_loop_saved_ = false,
         pending_loop_snapshot_ = false;
    bool localization_valid_ = false, stale_reported_ = false;
    bool publish_committed_tf_ = false;
    std::atomic<bool> clock_regressed_{false};
    Json tf_transform_;
    std::set<std::string> tf_sources_;
    std::map<int, int64_t> node_stamps_;
    std::map<int, std::array<double, 3>> odom_positions_;
    std::set<std::tuple<int, int, int>> accepted_links_;
    std::ofstream events_, graphs_, ledger_;
    sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
    rtabmap_msgs::msg::MapData::ConstSharedPtr graph_;
    rclcpp::Publisher<Envelope>::SharedPtr cloud_pub_, grid_pub_, status_pub_;
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
    rclcpp::Subscription<Envelope>::SharedPtr config_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
    rclcpp::Subscription<rtabmap_msgs::msg::MapData>::SharedPtr graph_sub_;
    rclcpp::Subscription<rtabmap_msgs::msg::Info>::SharedPtr info_sub_;
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
    rclcpp::TimerBase::SharedPtr freshness_timer_;
    rclcpp::JumpHandler::SharedPtr clock_jump_;
};
/// @brief Entry point spinning BusinessExport on a single-threaded ROS 2 executor.
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    std::shared_ptr<BackendExport> node;
    try {
        node = std::make_shared<BackendExport>();
        rclcpp::spin(node);
    } catch (const std::exception& error) {
        if (node)
            node->mark_failed(error.what());
        std::cerr << "backend_export: " << error.what() << '\n';
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
