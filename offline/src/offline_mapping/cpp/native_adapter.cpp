// Runtime adapter: no dataset/filesystem/clock publishing and no source
// republish.
#include "inputs/proto_codec.hpp"
#include "mapping/acquisition.hpp"
#include "mapping/persistence.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <common.pb.h>
#include <cstring>
#include <deque>
#include <functional>
#include <iostream>
#include <lidar.pb.h>
#include <limits>
#include <map>
#include <memory>
#include <motion.pb.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nlohmann/json.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <runtime.pb.h>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <set>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visual.pb.h>

using Envelope = indoor_transport::Envelope;
namespace {
/// @brief Throws std::runtime_error with @p reason when an adapter invariant fails.
void require(bool ok, const char* reason) {
    if (!ok)
        throw std::runtime_error(reason);
}
/// @brief Validates that all three components of a Protobuf Vector3 are finite.
void vector(const common::Vector3& v) {
    require(std::isfinite(v.x()) && std::isfinite(v.y()) &&
                std::isfinite(v.z()),
            "nonfinite vector");
}
/// @brief Validates that a Protobuf Quaternion is finite and approximately unit-length.
void quaternion(const common::Quaternion& q) {
    const double n =
        q.x() * q.x() + q.y() * q.y() + q.z() * q.z() + q.w() * q.w();
    require(std::isfinite(n) && std::abs(n - 1.) <= 1e-3, "invalid quaternion");
}
/// @brief Copies a validated Protobuf Vector3 into a ROS geometry message point/vector.
template <class T> void xyz(T& out, const common::Vector3& in) {
    vector(in);
    out.x = in.x();
    out.y = in.y();
    out.z = in.z();
}
/// @brief Copies a validated Protobuf Quaternion into a ROS geometry quaternion.
template <class T> void rotation(T& out, const common::Quaternion& in) {
    quaternion(in);
    out.x = in.x();
    out.y = in.y();
    out.z = in.z();
    out.w = in.w();
}
/// @brief Converts a Protobuf common::Header into a ROS std_msgs::msg::Header.
std_msgs::msg::Header header(const common::Header& h) {
    std_msgs::msg::Header out;
    out.frame_id = h.frame_id();
    require(h.stamp_ns() / 1000000000 <= std::numeric_limits<int32_t>::max(),
            "native ROS timestamp overflow");
    out.stamp.sec = h.stamp_ns() / 1000000000;
    out.stamp.nanosec = h.stamp_ns() % 1000000000;
    return out;
}
} // namespace

/// @brief ROS 2 node translating ProtoEnvelope topics into native RTAB-Map inputs,
/// private RGB-D acquisition containers, and optional persistence-filtered clouds.
class NativeAdapter : public rclcpp::Node {
public:
    /// @brief Declares adapter parameters and binds all ProtoEnvelope subscriptions and native publishers.
    NativeAdapter() : Node("offline_native_adapter") {
        const bool acquisition_enabled =
            declare_parameter("acquisition_enabled", false);
        persistence_enabled_ = declare_parameter("persistence_enabled", false);
        persistence_voxel_ = declare_parameter("persistence_voxel_m", .10);
        const auto window =
            declare_parameter<int64_t>("persistence_window_scans", 5);
        const auto minimum =
            declare_parameter<int64_t>("persistence_minimum_observations", 3);
        const auto capacity =
            declare_parameter<int64_t>("persistence_maximum_voxels", 500000);
        require(window > 0 && window <= 64 && minimum > 0 && capacity > 0 &&
                    capacity <= 500000,
                "invalid bounded persistence parameters");
        persistence_window_ = window;
        persistence_minimum_ = minimum;
        persistence_capacity_ = capacity;
        reset_persistence();
        const auto stream = rclcpp::QoS(8).reliable();
        const auto snapshot = rclcpp::QoS(1).reliable().transient_local();
        if (acquisition_enabled) {
            rgbd_ = create_publisher<rtabmap_msgs::msg::RGBDImage>(
                "/adapter/rtabmap/acquisition_rgbd", stream);
            bootstrap_ready_ = create_publisher<std_msgs::msg::String>(
                "/adapter/rtabmap/trajectory_bootstrap_ready", stream);
            acquisition_ = std::make_unique<indoor_sensing::Acquisition>(
                [this](const auto& value) { rgbd_->publish(value); });
            bind<motion::Odometry>("/adapter/rtabmap/trajectory_bootstrap",
                                   stream, true,
                                   [this](const auto& m) { bootstrap(m); });
            bind<visual::FrameMetadata>(
                "/vision/visual/FrameMetadata/rgbd", stream, true,
                [this](const auto& m) { acquisition_->camera(m); });
            bind<fusion::FrameMetadata>(
                "/fusion/fusion/FrameMetadata/result", stream, true,
                [this](const auto& m) { acquisition_->fusion(m); });
        }
        for (const auto& key : {"rgb", "depth"}) {
            images_[key] = create_publisher<sensor_msgs::msg::Image>(
                std::string("/adapter/rtabmap/") + key, stream);
            bind<visual::ImageFrame>(
                std::string("/vision/visual/ImageFrame/") + key, stream, true,
                [this, key](const auto& m) { image(m, key); });
        }
        for (const auto& key : {"rgb", "depth"}) {
            infos_[key] = create_publisher<sensor_msgs::msg::CameraInfo>(
                std::string("/adapter/rtabmap/") + key + "_info", stream);
            bind<visual::CameraInfo>(
                std::string("/vision/visual/CameraInfo/") + key, stream, true,
                [this, key](const auto& m) { camera(m, key); });
        }
        cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/adapter/rtabmap/lidar_points", stream);
        odom_ = create_publisher<nav_msgs::msg::Odometry>(
            "/adapter/rtabmap/odom", stream);
        tf_ = create_publisher<tf2_msgs::msg::TFMessage>(
            "/tf", rclcpp::QoS(100).reliable());
        static_tf_ =
            create_publisher<tf2_msgs::msg::TFMessage>("/tf_static", snapshot);
        if (persistence_enabled_) {
            diagnostics_ = create_publisher<std_msgs::msg::String>(
                "/adapter/rtabmap/geometry_filter", stream);
            completion_subscription_ =
                create_subscription<std_msgs::msg::String>(
                    "/adapter/rtabmap/geometry_input_complete", stream,
                    [this](std_msgs::msg::String::ConstSharedPtr message,
                           const rclcpp::MessageInfo& info) {
                        const auto& gid =
                            info.get_rmw_message_info().publisher_gid;
                        const std::string source(
                            reinterpret_cast<const char*>(gid.data),
                            sizeof(gid.data));
                        require(completion_authority_.empty() ||
                                    completion_authority_ == source,
                                "multiple geometry completion authorities");
                        completion_authority_ = source;
                        require(message->data.size() <= 1024,
                                "oversized geometry completion");
                        const auto value = nlohmann::json::parse(message->data);
                        require(value.at("complete_through_stamp_ns")
                                        .get<int64_t>() >=
                                    geometry_complete_through_,
                                "geometry completion watermark regression");
                        completion_ = value;
                        complete_geometry();
                    });
        }
        bind<runtime::RuntimeConfiguration>(
            "/config/runtime/RuntimeConfiguration/active", snapshot, false,
            [this](const auto& m) {
                require(m.header().frame_id() == "base_link" &&
                            m.schema_version() == "0.3.0" &&
                            !m.config_yaml().empty(),
                        "invalid runtime configuration");
                require(
                    !config_ || config_ == m.header().config_version(),
                    "configuration epoch changed: new adapter/run required");
                config_ = m.header().config_version();
                if (tree_config_) {
                    require(tree_config_ == config_,
                            "rig configuration mismatch");
                    static_tf_->publish(tree_);
                }
                drain();
            });
        bind<common::TransformTree>("/calibration/common/TransformTree/static",
                                    snapshot, false,
                                    [this](const auto& m) { tree(m); });
        bind<lidar::PointCloud>("/lidar/lidar/PointCloud/processed", stream,
                                true, [this](const auto& m) { cloud(m); });
        bind<motion::Odometry>("/lidar/motion/Odometry/rig", stream, true,
                               [this](const auto& m) { odometry(m); });
    }

private:
    /// @brief Subscribes to a ProtoEnvelope topic, enforces single-authority monotonic delivery, and queues until config/TF context arrives.
    template <class Proto, class Callback>
    void bind(const std::string& topic, const rclcpp::QoS& qos,
              bool needs_context, Callback callback) {
        subscriptions_.push_back(create_subscription<Envelope>(
            topic, qos,
            [this, topic, needs_context, callback](
                Envelope::ConstSharedPtr e, const rclcpp::MessageInfo& info) {
                const auto& gid = info.get_rmw_message_info().publisher_gid;
                std::string source(reinterpret_cast<const char*>(gid.data),
                                   sizeof(gid.data));
                const auto found = authorities_.find(topic);
                require(found == authorities_.end() || found->second == source,
                        "multiple source authorities: new run required");
                authorities_[topic] = source;
                Proto m = indoor_transport::Decode<Proto>(
                    *e, Proto().GetTypeName(),
                    [this, &topic](const auto& value) {
                        const auto& h = value.header();
                        require(h.schema_major() == 2 &&
                                    h.config_version() > 0 &&
                                    h.sequence_id() > 0 && h.stamp_ns() >= 0 &&
                                    !h.frame_id().empty(),
                                "invalid source header");
                        auto& previous = streams_[topic];
                        require(!previous.first ||
                                    (h.sequence_id() > previous.first &&
                                     h.stamp_ns() >= previous.second),
                                "source sequence/epoch regression");
                        previous = {h.sequence_id(), h.stamp_ns()};
                    });
                if (!needs_context) {
                    callback(m);
                    complete_geometry();
                    return;
                }
                auto action = [this, m = std::move(m), callback]() {
                    require(m.header().config_version() == config_,
                            "observation configuration mismatch");
                    callback(m);
                };
                if (config_ && tree_config_ == config_)
                    action();
                else {
                    pending_bytes_ += e->payload.size();
                    require(
                        pending_.size() < 32 &&
                            pending_bytes_ <= 128u * 1024u * 1024u,
                        "context unavailable: bounded adapter queue exhausted");
                    pending_.push_back(std::move(action));
                }
                complete_geometry();
            }));
    }
    /// @brief Flushes queued callbacks once matching configuration and static transform tree are active.
    void drain() {
        if (!config_ || tree_config_ != config_)
            return;
        while (!pending_.empty()) {
            auto action = std::move(pending_.front());
            pending_.pop_front();
            action();
        }
        pending_bytes_ = 0;
    }
    /// @brief Validates and latches the static rig TransformTree onto /tf_static and caches base_from_lidar.
    void tree(const common::TransformTree& m) {
        require(m.is_static() && m.header().frame_id() == "base_link" &&
                    m.transforms_size() == 4,
                "invalid static rig tree");
        require(!config_ || config_ == m.header().config_version(),
                "rig config mismatch");
        require(!tree_config_, "rig changed: restart adapter/run required");
        std::map<std::string, std::string> parents;
        tf2_msgs::msg::TFMessage out;
        for (const auto& t : m.transforms()) {
            require(
                !t.child_frame().empty() && t.child_frame() != "base_link" &&
                    !t.parent_frame().empty() &&
                    parents.emplace(t.child_frame(), t.parent_frame()).second,
                "duplicate/invalid rig child");
            geometry_msgs::msg::TransformStamped v;
            v.header = header(m.header());
            v.header.frame_id = t.parent_frame();
            v.child_frame_id = t.child_frame();
            xyz(v.transform.translation, t.translation());
            rotation(v.transform.rotation, t.rotation());
            out.transforms.push_back(v);
        }
        for (const auto& child :
             {"lidar_link", "lidar_imu_link", "camera_imu_link",
              "camera_color_optical_frame"}) {
            std::string current = child;
            std::set<std::string> visited;
            while (current != "base_link") {
                require(visited.insert(current).second &&
                            parents.count(current),
                        "disconnected/cyclic rig");
                current = parents.at(current);
            }
        }
        tree_config_ = m.header().config_version();
        // A tree that arrived before configuration is retained until its
        // matching configuration arrives; never publish mismatched context.
        tree_ = std::move(out);
        base_from_lidar_.setIdentity();
        std::string child = "lidar_link";
        for (size_t depth = 0; child != "base_link" && depth < 4; ++depth) {
            auto edge = std::find_if(
                tree_.transforms.begin(), tree_.transforms.end(),
                [&child](const auto& t) { return t.child_frame_id == child; });
            require(edge != tree_.transforms.end(), "lidar rig chain missing");
            const auto& t = edge->transform;
            Eigen::Matrix4d local = Eigen::Matrix4d::Identity();
            local.block<3, 3>(0, 0) =
                Eigen::Quaterniond(t.rotation.w, t.rotation.x, t.rotation.y,
                                   t.rotation.z)
                    .normalized()
                    .toRotationMatrix();
            local.block<3, 1>(0, 3) = Eigen::Vector3d(
                t.translation.x, t.translation.y, t.translation.z);
            base_from_lidar_ = local * base_from_lidar_;
            child = edge->header.frame_id;
        }
        require(child == "base_link", "lidar rig chain exceeds bound");
        if (config_)
            static_tf_->publish(tree_);
        drain();
    }
    /// @brief Converts a Protobuf RGB or depth ImageFrame into sensor_msgs::Image and feeds Acquisition.
    void image(const visual::ImageFrame& m, const std::string& key) {
        const uint32_t channels = key == "rgb" ? 3 : 4;
        require(m.header().frame_id() == "camera_color_optical_frame" &&
                    m.width() > 0 && m.height() > 0 && !m.is_bigendian() &&
                    m.encoding() == (key == "rgb" ? "rgb8" : "32FC1") &&
                    uint64_t(m.step()) >= uint64_t(m.width()) * channels &&
                    m.data().size() == uint64_t(m.step()) * m.height(),
                "invalid image layout");
        sensor_msgs::msg::Image out;
        out.header = header(m.header());
        out.width = m.width();
        out.height = m.height();
        out.encoding = m.encoding();
        out.step = m.step();
        out.is_bigendian = false;
        out.data.assign(m.data().begin(), m.data().end());
        images_.at(key)->publish(out);
        if (acquisition_)
            acquisition_->image(key, out);
    }
    /// @brief Converts a Protobuf CameraInfo into sensor_msgs::CameraInfo and feeds Acquisition.
    void camera(const visual::CameraInfo& m, const std::string& key) {
        require(m.header().frame_id() == "camera_color_optical_frame" &&
                    m.width() > 0 && m.height() > 0 && m.k_size() == 9 &&
                    m.r_size() == 9 && m.p_size() == 12 && m.k(0) > 0 &&
                    m.k(4) > 0 && m.p(0) > 0 && m.p(5) > 0,
                "invalid camera calibration dimensions");
        sensor_msgs::msg::CameraInfo out;
        out.header = header(m.header());
        out.width = m.width();
        out.height = m.height();
        out.distortion_model = m.distortion_model();
        auto copy = [](const auto& from, auto& to) {
            for (double v : from)
                require(std::isfinite(v), "nonfinite camera matrix");
            std::copy(from.begin(), from.end(), to.begin());
        };
        out.d.resize(m.d_size());
        copy(m.d(), out.d);
        copy(m.k(), out.k);
        copy(m.r(), out.r);
        copy(m.p(), out.p);
        out.binning_x = m.binning_x();
        out.binning_y = m.binning_y();
        out.roi.x_offset = m.roi().x_offset();
        out.roi.y_offset = m.roi().y_offset();
        out.roi.width = m.roi().width();
        out.roi.height = m.roi().height();
        out.roi.do_rectify = m.roi().do_rectify();
        infos_.at(key)->publish(out);
        if (acquisition_)
            acquisition_->info(key, out);
    }
    /// @brief Validates a processed 24-byte LiDAR cloud and either publishes directly or queues for persistence filtering.
    void cloud(const lidar::PointCloud& m) {
        require(m.header().frame_id() == "lidar_link" &&
                    m.layout_id() == "processed_lidar" && m.height() == 1 &&
                    m.point_step() == 24 && !m.is_bigendian() &&
                    uint64_t(m.row_step()) == uint64_t(m.width()) * 24 &&
                    m.data().size() == m.row_step() && m.fields_size() == 6 &&
                    m.scan_start_ns() >= 0 &&
                    m.scan_end_ns() > m.scan_start_ns() &&
                    m.header().stamp_ns() == m.scan_end_ns(),
                "invalid processed cloud layout/time");
        if (!scan_seen_ && bootstrap_stamp_ >= 0)
            require(bootstrap_stamp_ <= m.scan_start_ns(),
                    "bootstrap is later than the first scan-start state");
        scan_seen_ = true;
        const std::array<std::string, 6> names{
            "x", "y", "z", "intensity", "time_offset_ns", "source_id"};
        const std::array<int, 6> offsets{0, 4, 8, 12, 16, 20},
            types{7, 7, 7, 7, 6, 4};
        sensor_msgs::msg::PointCloud2 out;
        for (int i = 0; i < 6; ++i) {
            const auto& f = m.fields(i);
            require(f.name() == names[i] && f.offset() == offsets[i] &&
                        f.datatype() == types[i] && f.count() == 1,
                    "invalid processed point fields");
            sensor_msgs::msg::PointField v;
            v.name = f.name();
            v.offset = f.offset();
            v.datatype = f.datatype();
            v.count = 1;
            out.fields.push_back(v);
        }
        if (!m.tracking_valid() || !m.deskewed()) {
            if (acquisition_)
                acquisition_->scan(m.header().stamp_ns(),
                                   m.header().sequence_id(), false);
            if (persistence_enabled_) {
                auto& pair = pairing_[m.header().stamp_ns()];
                require(!pair.has_scan, "duplicate scan pairing");
                pair.has_scan = true;
                pair.sequence = m.header().sequence_id();
                pair.input = m.width();
                pair.rejection = "invalid_scan_tracking_or_deskew";
                drain_geometry();
            }
            RCLCPP_WARN(get_logger(),
                        "Invalid scan excluded from backend integration");
            return;
        }
        require(m.width() > 0, "valid cloud is empty");
        for (size_t i = 0; i < m.data().size(); i += 24) {
            for (int j = 0; j < 4; ++j) {
                float v;
                std::memcpy(&v, m.data().data() + i + j * 4, 4);
                require(std::isfinite(v), "nonfinite processed point");
            }
            uint32_t offset;
            uint16_t source, padding;
            std::memcpy(&offset, m.data().data() + i + 16, 4);
            std::memcpy(&source, m.data().data() + i + 20, 2);
            std::memcpy(&padding, m.data().data() + i + 22, 2);
            require(offset < uint64_t(m.scan_end_ns() - m.scan_start_ns()) &&
                        source == 1 && padding == 0,
                    "invalid point time/source/padding");
        }
        out.header = header(m.header());
        out.height = 1;
        out.width = m.width();
        out.point_step = 24;
        out.row_step = m.row_step();
        out.is_bigendian = false;
        out.is_dense = m.is_dense();
        out.data.assign(m.data().begin(), m.data().end());
        if (acquisition_)
            acquisition_->scan(m.header().stamp_ns(), m.header().sequence_id(),
                               true);
        if (!persistence_enabled_)
            cloud_->publish(out);
        else {
            auto& pair = pairing_[m.header().stamp_ns()];
            require(!pair.has_scan, "duplicate scan pairing");
            pair.has_scan = true;
            pair.sequence = m.header().sequence_id();
            pair.input = m.width();
            pair.cloud = std::move(out);
            drain_geometry();
        }
    }
    /// @brief Converts Protobuf rig Odometry into nav_msgs::Odometry and /tf (odom -> base_link), advancing Acquisition and persistence pairing.
    void odometry(const motion::Odometry& m) {
        require(m.header().frame_id() == "odom" &&
                    m.child_frame_id() == "base_link",
                "invalid odometry frames");
        require(bootstrap_stamp_ < 0 ||
                    m.header().stamp_ns() > bootstrap_stamp_,
                "public odometry overlaps/regresses bootstrap support");
        public_odom_seen_ = true;
        nav_msgs::msg::Odometry out;
        out.header = header(m.header());
        out.child_frame_id = m.child_frame_id();
        xyz(out.pose.pose.position, m.pose().position());
        rotation(out.pose.pose.orientation, m.pose().orientation());
        xyz(out.twist.twist.linear, m.linear_velocity());
        xyz(out.twist.twist.angular, m.angular_velocity());
        auto covariance = [](bool known, const auto& from, auto& to) {
            require(known ? from.size() == 36 : from.empty(),
                    "invalid covariance presence");
            to.fill(std::numeric_limits<double>::quiet_NaN());
            if (known) {
                for (double v : from)
                    require(std::isfinite(v), "nonfinite known covariance");
                std::copy(from.begin(), from.end(), to.begin());
            }
        };
        covariance(m.pose_covariance_known(), m.pose_covariance(),
                   out.pose.covariance);
        covariance(m.twist_covariance_known(), m.twist_covariance(),
                   out.twist.covariance);
        if (!m.tracking_valid()) {
            if (acquisition_)
                acquisition_->odometry(m.header().stamp_ns(), false);
            if (persistence_enabled_) {
                latest_geometry_odom_stamp_ = m.header().stamp_ns();
                auto& pair = pairing_[m.header().stamp_ns()];
                require(!pair.pose, "conflicting odometry pairing");
                pair.rejection = "invalid_odometry_tracking";
                drain_geometry();
            }
            RCLCPP_WARN(get_logger(),
                        "Invalid odometry excluded; no TF fabricated");
            return;
        }
        odom_->publish(out);
        tf2_msgs::msg::TFMessage message;
        geometry_msgs::msg::TransformStamped t;
        t.header = out.header;
        t.child_frame_id = "base_link";
        xyz(t.transform.translation, m.pose().position());
        rotation(t.transform.rotation, m.pose().orientation());
        message.transforms.push_back(t);
        tf_->publish(message);
        if (acquisition_)
            acquisition_->odometry(m.header().stamp_ns(), true);
        if (persistence_enabled_) {
            latest_geometry_odom_stamp_ = m.header().stamp_ns();
            auto& pair = pairing_[m.header().stamp_ns()];
            require(!pair.pose && pair.rejection != "invalid_odometry_tracking",
                    "duplicate/conflicting odometry pairing");
            Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
            const auto& p = m.pose();
            pose.block<3, 3>(0, 0) =
                Eigen::Quaterniond(p.orientation().w(), p.orientation().x(),
                                   p.orientation().y(), p.orientation().z())
                    .normalized()
                    .toRotationMatrix();
            pose.block<3, 1>(0, 3) = Eigen::Vector3d(
                p.position().x(), p.position().y(), p.position().z());
            pair.pose = pose;
            drain_geometry();
        }
    }
    struct GeometryPair {
        bool has_scan = false;
        uint64_t sequence = 0;
        size_t input = 0;
        std::string rejection;
        std::optional<sensor_msgs::msg::PointCloud2> cloud;
        std::optional<Eigen::Matrix4d> pose;
    };
    /// @brief Accepts the private initial IMU support pose before public odometry and emits a readiness ACK.
    void bootstrap(const motion::Odometry& m) {
        require(acquisition_ && bootstrap_stamp_ < 0 && !public_odom_seen_ &&
                    !scan_seen_,
                "bootstrap must occur once before public odometry/geometry");
        require(m.header().frame_id() == "odom" &&
                    m.child_frame_id() == "base_link" && m.tracking_valid() &&
                    !m.pose_covariance_known() && !m.twist_covariance_known(),
                "invalid bootstrap pose/frame/validity");
        tf2_msgs::msg::TFMessage message;
        geometry_msgs::msg::TransformStamped t;
        t.header = header(m.header());
        t.child_frame_id = "base_link";
        xyz(t.transform.translation, m.pose().position());
        rotation(t.transform.rotation, m.pose().orientation());
        bootstrap_stamp_ = m.header().stamp_ns();
        acquisition_->bootstrap(bootstrap_stamp_);
        message.transforms.push_back(t);
        tf_->publish(message);
        std_msgs::msg::String ready;
        ready.data = nlohmann::json({{"stamp_ns", bootstrap_stamp_},
                                     {"sequence_id", m.header().sequence_id()},
                                     {"config_version", config_}})
                         .dump();
        bootstrap_ready_->publish(ready);
    }
    /// @brief Resets the sliding-window PersistenceFilter instance with configured parameters.
    void reset_persistence() {
        persistence_ = std::make_unique<indoor_sensing::PersistenceFilter>(
            persistence_voxel_, persistence_window_, persistence_minimum_,
            persistence_capacity_);
    }
    /// @brief Finalizes any unpaired tail scans once the EOF completion watermark is received.
    void complete_geometry() {
        if (!completion_ || !config_ || tree_config_ != config_ ||
            !pending_.empty())
            return;
        const auto& value = *completion_;
        require(value.at("config_version").get<uint32_t>() == config_,
                "completion configuration mismatch");
        auto sequence = [this](const std::string& topic) {
            const auto found = streams_.find(topic);
            return found == streams_.end() ? uint64_t(0) : found->second.first;
        };
        // A separate DDS topic may arrive first. Only honor completion after
        // every declared source callback has run, never before a real pose.
        if (sequence("/lidar/lidar/PointCloud/processed") <
                value.at("last_p06_sequence_id").get<uint64_t>() ||
            sequence("/lidar/motion/Odometry/rig") <
                value.at("last_p08_sequence_id").get<uint64_t>())
            return;
        geometry_complete_through_ =
            value.at("complete_through_stamp_ns").get<int64_t>();
        completion_.reset();
        drain_geometry();
    }
    /// @brief Publishes a JSON persistence-filter disposition record for one scan.
    void geometry_diagnostic(int64_t stamp, const GeometryPair& pair,
                             const indoor_sensing::PersistenceResult& result,
                             const std::string& reason) {
        nlohmann::json data = {{"format_version", 1},
                               {"filter", "observed_persistence_v1"},
                               {"stamp_ns", stamp},
                               {"sequence_id", pair.sequence},
                               {"input_points", pair.input},
                               {"kept_points", result.selected.size()},
                               {"selected_point_indices", result.selected},
                               {"warmup_passthrough", result.warmup},
                               {"history_scans", result.history_scans},
                               {"active_voxels", result.active_voxels},
                               {"reason", reason}};
        std_msgs::msg::String message;
        message.data = data.dump();
        diagnostics_->publish(message);
    }
    /// @brief Pairs buffered scans with exact-stamp odometry, runs PersistenceFilter, compacts points in place, and publishes.
    void drain_geometry() {
        size_t bytes = 0, clouds = 0;
        for (const auto& p : pairing_)
            if (p.second.cloud) {
                bytes += p.second.cloud->data.size();
                ++clouds;
            }
        require(pairing_.size() <= 64 && clouds <= 8 &&
                    bytes <= 128u * 1024u * 1024u,
                "bounded geometry pairing queue exhausted");
        for (;;) {
            auto current =
                std::find_if(pairing_.begin(), pairing_.end(),
                             [](const auto& p) { return p.second.has_scan; });
            if (current == pairing_.end())
                return;
            auto& pair = current->second;
            const auto stamp = current->first;
            require(stamp > last_geometry_stamp_,
                    "geometry scan epoch regression");
            for (auto old = pairing_.begin(); old != current;) {
                // A loss marker can exist without a P06 (missing geometry).
                // Clear history before any later scan, without inventing cloud.
                if (!old->second.rejection.empty())
                    reset_persistence();
                old = pairing_.erase(old);
            }
            if (pair.rejection.empty() && !pair.pose) {
                // The odometry stream is monotonic. Once its watermark has
                // passed this acquisition, an exact sample cannot arrive later.
                if (latest_geometry_odom_stamp_ > stamp ||
                    geometry_complete_through_ >= stamp)
                    pair.rejection = "missing_same_stamp_odometry";
                else
                    return;
            }
            if (!pair.rejection.empty()) {
                reset_persistence();
                geometry_diagnostic(stamp, pair, {}, pair.rejection);
            } else {
                require(bool(pair.cloud), "valid geometry pair missing cloud");
                auto& input = *pair.cloud;
                const Eigen::Matrix4d world_from_lidar =
                    *pair.pose * base_from_lidar_;
                std::vector<std::array<double, 3>> points;
                points.reserve(input.width);
                for (size_t i = 0; i < input.width; ++i) {
                    float xyz[3];
                    std::memcpy(xyz, input.data.data() + i * 24, 12);
                    const auto p = (world_from_lidar *
                                    Eigen::Vector4d(xyz[0], xyz[1], xyz[2], 1.))
                                       .eval();
                    points.push_back({p[0], p[1], p[2]});
                }
                const auto result = persistence_->process(stamp, points);
                if (!result.selected.empty()) {
                    // Selected indices are ordered, so compact without copying
                    // the original cloud or overwriting a later source point.
                    for (size_t i = 0; i < result.selected.size(); ++i)
                        if (result.selected[i] != i)
                            std::memmove(input.data.data() + i * 24,
                                         input.data.data() +
                                             result.selected[i] * 24,
                                         24);
                    input.width = result.selected.size();
                    input.row_step = input.width * 24;
                    input.data.resize(input.row_step);
                    cloud_->publish(input);
                }
                geometry_diagnostic(stamp, pair, result,
                                    result.selected.empty()
                                        ? "no_persistent_geometry"
                                        : "selected_byte_subset");
            }
            last_geometry_stamp_ = stamp;
            pairing_.erase(current);
            for (auto old = pairing_.begin();
                 old != pairing_.end() && old->first < stamp;)
                old = pairing_.erase(old);
        }
    }
    uint32_t config_ = 0, tree_config_ = 0;
    size_t pending_bytes_ = 0;
    std::deque<std::function<void()>> pending_;
    std::map<std::string, std::pair<uint64_t, int64_t>> streams_;
    std::map<std::string, std::string> authorities_;
    std::vector<rclcpp::Subscription<Envelope>::SharedPtr> subscriptions_;
    std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr>
        images_;
    std::map<std::string,
             rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr>
        infos_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_, static_tf_;
    tf2_msgs::msg::TFMessage tree_;
    bool persistence_enabled_ = false;
    double persistence_voxel_ = .1;
    size_t persistence_window_ = 5, persistence_minimum_ = 3,
           persistence_capacity_ = 500000;
    int64_t last_geometry_stamp_ = -1;
    int64_t latest_geometry_odom_stamp_ = -1;
    int64_t geometry_complete_through_ = -1;
    std::string completion_authority_;
    std::optional<nlohmann::json> completion_;
    Eigen::Matrix4d base_from_lidar_ = Eigen::Matrix4d::Identity();
    std::unique_ptr<indoor_sensing::PersistenceFilter> persistence_;
    std::map<int64_t, GeometryPair> pairing_;
    std::unique_ptr<indoor_sensing::Acquisition> acquisition_;
    rclcpp::Publisher<rtabmap_msgs::msg::RGBDImage>::SharedPtr rgbd_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr bootstrap_ready_;
    int64_t bootstrap_stamp_ = -1;
    bool public_odom_seen_ = false, scan_seen_ = false;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr
        completion_subscription_;
};

/// @brief Entry point spinning NativeAdapter on a single-threaded ROS 2 executor.
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<NativeAdapter>());
    } catch (const std::exception& e) {
        std::cerr << "native_adapter stopped: " << e.what() << '\n';
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
