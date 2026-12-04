#pragma once
// Private acquisition container: association time is distinct from exposure
// time. Original native observations remain published independently and
// unmodified.
#include <algorithm>
#include <cstdint>
#include <functional>
#include <fusion.pb.h>
#include <map>
#include <rtabmap_msgs/msg/rgbd_image.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <visual.pb.h>

namespace indoor_sensing {
/// @brief Associates fusion-declared RGB-D pairs with LiDAR scan timestamps for RTAB-Map.
/// @details Packages unmodified RGB/depth images and CameraInfo into a private RGBDImage
/// stamped at the scan association time while verifying odometry bracketing without extrapolation.
class Acquisition {
public:
    using Image = sensor_msgs::msg::Image;
    using Info = sensor_msgs::msg::CameraInfo;
    using RGBD = rtabmap_msgs::msg::RGBDImage;
    /// @brief Constructs the associator with a callback invoked when a complete RGBDImage is ready.
    explicit Acquisition(std::function<void(const RGBD&)> publish)
        : publish_(std::move(publish)) {}
    /// @brief Caches a native RGB or depth image under bounded byte capacity and attempts emission.
    void image(const std::string& key, const Image& value) {
        retain(images_[key], stamp(value.header), value);
        check_bytes();
        drain();
    }
    /// @brief Caches a native RGB or depth CameraInfo message and attempts emission.
    void info(const std::string& key, const Info& value) {
        retain(infos_[key], stamp(value.header), value);
        drain();
    }
    /// @brief Records validated camera frame metadata (P01) and attempts emission.
    void camera(const visual::FrameMetadata& value) {
        check(value.header().frame_id() == "camera_color_optical_frame" &&
                  value.depth_stamp_ns() >= 0 && value.capture_id() > 0,
              "invalid camera acquisition metadata");
        retain(cameras_, value.header().stamp_ns(), value);
        drain();
    }
    /// @brief Records fusion pairing metadata (P10), enforcing the 33 ms exposure bound.
    void fusion(const fusion::FrameMetadata& value) {
        check(value.header().frame_id() == "lidar_link" &&
                  value.lidar_capture_id() > 0,
              "invalid fusion acquisition identity");
        if (value.paired()) {
            check(value.camera_capture_id() > 0 && value.rgb_stamp_ns() >= 0 &&
                      value.depth_stamp_ns() >= 0 &&
                      distance(value.rgb_stamp_ns(),
                               value.header().stamp_ns()) <= 33000000 &&
                      distance(value.depth_stamp_ns(),
                               value.header().stamp_ns()) <= 33000000,
                  "fusion acquisition exceeds fixed 33ms bound");
        }
        retain(fusions_, value.header().stamp_ns(), value);
        drain();
    }
    /// @brief Registers a valid processed LiDAR scan timestamp and sequence ID in monotonic order.
    void scan(int64_t time, uint64_t sequence, bool valid) {
        if (!valid)
            return;
        check(time > last_scan_ && scans_.emplace(time, sequence).second,
              "duplicate/regressing acquisition scan");
        check(scans_.size() <= 8, "bounded acquisition scan queue exhausted");
        drain();
    }
    /// @brief Records public odometry validity at @p time (ns) to advance the bracketing watermark.
    void odometry(int64_t time, bool valid) {
        check(odometry_.emplace(time, valid).second,
              "duplicate acquisition odometry");
        while (odometry_.size() > 64)
            odometry_.erase(odometry_.begin());
        span_[time] = valid;
        while (span_.size() > 64)
            span_.erase(span_.begin());
        last_odometry_ = time;
        drain();
    }
    /// @brief Seeds the lower odometry bracket with an initial bootstrap pose prior to public odometry.
    void bootstrap(int64_t time) {
        check(odometry_.empty() && span_.empty(),
              "bootstrap must precede public odometry");
        span_.emplace(time, true);
    }

private:
    static void check(bool condition, const char* reason) {
        if (!condition)
            throw std::runtime_error(reason);
    }
    static uint64_t distance(int64_t a, int64_t b) {
        return a >= b ? uint64_t(a - b) : uint64_t(b - a);
    }
    static int64_t stamp(const std_msgs::msg::Header& h) {
        return int64_t(h.stamp.sec) * 1000000000 + h.stamp.nanosec;
    }
    template <class T>
    static void retain(std::map<int64_t, T>& cache, int64_t time,
                       const T& value) {
        check(cache.emplace(time, value).second,
              "duplicate acquisition cache key");
        while (cache.size() > 8)
            cache.erase(cache.begin());
    }
    void check_bytes() const {
        size_t bytes = 0;
        for (const auto& stream : images_)
            for (const auto& item : stream.second)
                bytes += item.second.data.size();
        check(bytes <= 128u * 1024u * 1024u,
              "bounded acquisition image bytes exhausted");
    }
    void drain() {
        while (!scans_.empty()) {
            const auto time = scans_.begin()->first;
            const auto exact = odometry_.find(time);
            if ((exact != odometry_.end() && !exact->second) ||
                (last_odometry_ > time && exact == odometry_.end())) {
                // Integration eligibility always requires an actual valid P08
                // at this scan. A TF bracket cannot replace that observation.
                last_scan_ = time;
                scans_.erase(scans_.begin());
                fusions_.erase(time);
                continue;
            }
            if (exact == odometry_.end())
                return;
            const auto found = fusions_.find(time);
            if (found == fusions_.end() || !found->second.paired())
                return;
            const auto& pair = found->second;
            check(pair.lidar_capture_id() == scans_.begin()->second,
                  "fusion/P06 acquisition identity mismatch");
            const auto rgb = pair.rgb_stamp_ns(), depth = pair.depth_stamp_ns();
            const auto camera = cameras_.find(rgb);
            if (camera == cameras_.end() || !images_["rgb"].count(rgb) ||
                !images_["depth"].count(depth) || !infos_["rgb"].count(rgb) ||
                !infos_["depth"].count(depth) ||
                last_odometry_ < std::max({time, rgb, depth}))
                return;
            check(camera->second.rgb_valid() && camera->second.depth_valid() &&
                      camera->second.capture_id() == pair.camera_capture_id() &&
                      camera->second.depth_stamp_ns() == depth,
                  "P01/P10 acquisition pair mismatch");
            const auto lower = std::min({time, rgb, depth}),
                       upper = std::max({time, rgb, depth});
            auto first = span_.lower_bound(lower);
            check(first != span_.end(),
                  "camera acquisition has no odometry lower bracket");
            if (first->first != lower) {
                check(first != span_.begin(),
                      "camera acquisition requires odometry extrapolation");
                --first;
            }
            const auto last = span_.lower_bound(upper);
            check(last != span_.end(),
                  "camera acquisition has no odometry upper bracket");
            for (auto sample = first;; ++sample) {
                check(sample->second,
                      "camera acquisition crosses invalid odometry");
                if (sample == last)
                    break;
            }
            RGBD out;
            out.rgb = images_["rgb"].at(rgb);
            out.depth = images_["depth"].at(depth);
            out.rgb_camera_info = infos_["rgb"].at(rgb);
            out.depth_camera_info = infos_["depth"].at(depth);
            check(out.rgb.width == out.rgb_camera_info.width &&
                      out.rgb.height == out.rgb_camera_info.height &&
                      out.depth.width == out.depth_camera_info.width &&
                      out.depth.height == out.depth_camera_info.height,
                  "acquisition image/calibration dimensions mismatch");
            out.header = out.rgb.header;
            // Only this newly derived container has scan association time.
            // Nested headers, calibration, image encoding and bytes are exact
            // copies.
            out.header.stamp.sec = time / 1000000000;
            out.header.stamp.nanosec = time % 1000000000;
            publish_(out);
            last_scan_ = time;
            scans_.erase(scans_.begin());
            fusions_.erase(found);
        }
    }
    int64_t last_scan_ = -1, last_odometry_ = -1;
    std::function<void(const RGBD&)> publish_;
    std::map<std::string, std::map<int64_t, Image>> images_;
    std::map<std::string, std::map<int64_t, Info>> infos_;
    std::map<int64_t, visual::FrameMetadata> cameras_;
    std::map<int64_t, fusion::FrameMetadata> fusions_;
    std::map<int64_t, uint64_t> scans_;
    std::map<int64_t, bool> odometry_;
    std::map<int64_t, bool> span_;
};
} // namespace indoor_sensing
