#include "mapping/acquisition.hpp"
#include <iostream>
#include <vector>

namespace {
void check(bool ok, const char* reason) {
    if (!ok)
        throw std::runtime_error(reason);
}
std_msgs::msg::Header header(int64_t time) {
    std_msgs::msg::Header h;
    h.frame_id = "camera_color_optical_frame";
    h.stamp.sec = time / 1000000000;
    h.stamp.nanosec = time % 1000000000;
    return h;
}
void camera(indoor_sensing::Acquisition& a, int64_t rgb, int64_t depth,
            uint64_t capture) {
    visual::FrameMetadata m;
    m.mutable_header()->set_stamp_ns(rgb);
    m.mutable_header()->set_frame_id("camera_color_optical_frame");
    m.set_capture_id(capture);
    m.set_depth_stamp_ns(depth);
    m.set_rgb_valid(true);
    m.set_depth_valid(true);
    a.camera(m);
    for (const auto& key : {"rgb", "depth"}) {
        sensor_msgs::msg::Image image;
        image.header = header(std::string(key) == "rgb" ? rgb : depth);
        image.width = 1;
        image.height = 1;
        image.step = std::string(key) == "rgb" ? 3 : 4;
        image.encoding = std::string(key) == "rgb" ? "rgb8" : "32FC1";
        image.data = std::string(key) == "rgb"
                         ? std::vector<uint8_t>{3, 5, 7}
                         : std::vector<uint8_t>{0, 0, 128, 63};
        sensor_msgs::msg::CameraInfo info;
        info.header = image.header;
        info.width = 1;
        info.height = 1;
        info.k = {10, 0, 1, 0, 10, 1, 0, 0, 1};
        // Deliberately reverse calibration/image callback order across streams.
        if (std::string(key) == "rgb") {
            a.image(key, image);
            a.info(key, info);
        } else {
            a.info(key, info);
            a.image(key, image);
        }
    }
}
void pair(indoor_sensing::Acquisition& a, int64_t time, int64_t rgb, int64_t depth,
          uint64_t seq) {
    fusion::FrameMetadata p;
    p.mutable_header()->set_stamp_ns(time);
    p.mutable_header()->set_frame_id("lidar_link");
    p.set_lidar_capture_id(seq);
    p.set_camera_capture_id(seq);
    p.set_rgb_stamp_ns(rgb);
    p.set_depth_stamp_ns(depth);
    p.set_paired(true);
    a.fusion(p);
}
template <class F> void rejected(F f, const char* reason) {
    bool failed = false;
    try {
        f();
    } catch (const std::runtime_error&) {
        failed = true;
    }
    check(failed, reason);
}
} // namespace
int main() {
    std::vector<indoor_sensing::Acquisition::RGBD> out;
        indoor_sensing::Acquisition a([&](const auto& m) { out.push_back(m); });
        a.odometry(1000000000, true);
        for (uint64_t n = 1; n <= 3; ++n) {
            const int64_t scan = 1000000000 + n * 100000000;
            const auto rgb = scan - (n == 1 ? 0 : 16000000),
                       depth = scan - (n == 1 ? 0 : 8000000);
            pair(a, scan, rgb, depth, n);
            a.scan(scan, n, true);
            camera(a, rgb, depth, n);
            check(out.size() == n - 1,
                  "emitted before actual odometry watermark");
            a.odometry(scan, true);
            check(out.size() == n,
                  "complete acquisition withheld until future input");
            const auto& m = out.back();
            check(m.header == header(scan), "incorrect association header");
            check(m.rgb.header == header(rgb) &&
                      m.depth.header == header(depth) &&
                      m.rgb_camera_info.header == header(rgb) &&
                      m.depth_camera_info.header == header(depth),
                  "changed original nested acquisition header");
            check(m.rgb.data == std::vector<uint8_t>({3, 5, 7}) &&
                      m.depth.data == std::vector<uint8_t>({0, 0, 128, 63}),
                  "changed original image bytes");
            check(m.key_points.empty() && m.points.empty() &&
                      m.descriptors.empty() &&
                      m.global_descriptor.data.empty() &&
                      m.rgb_compressed.data.empty() &&
                      m.depth_compressed.data.empty(),
                  "injected derived features or compressed observations");
        }
        check(out.size() == 3, "last complete acquisition missing at EOF");
        rejected([&] { a.scan(1300000000, 3, true); },
                 "duplicate scan accepted");
        size_t future = 0;
        indoor_sensing::Acquisition b([&](const auto&) { ++future; });
        b.odometry(1000000000, true);
        b.odometry(1100000000, true);
        b.scan(1100000000, 1, true);
        pair(b, 1100000000, 1116000000, 1108000000, 1);
        camera(b, 1116000000, 1108000000, 1);
        check(future == 0, "future exposure extrapolated");
        b.odometry(1200000000, true);
        check(future == 1,
              "actual future odometry bracket did not release acquisition");
        rejected(
            [] {
                indoor_sensing::Acquisition c([](const auto&) {});
                c.odometry(1100000000, true);
                c.scan(1100000000, 1, true);
                pair(c, 1100000000, 1084000000, 1092000000, 1);
                camera(c, 1084000000, 1092000000, 1);
            },
            "past exposure extrapolation accepted");
        rejected(
            [] {
                indoor_sensing::Acquisition c([](const auto&) {});
                c.odometry(1000000000, true);
                c.odometry(1090000000, false);
                c.odometry(1100000000, true);
                c.scan(1100000000, 1, true);
                pair(c, 1100000000, 1084000000, 1092000000, 1);
                camera(c, 1084000000, 1092000000, 1);
            },
            "invalid odometry interval bridged");
        rejected(
            [] {
                indoor_sensing::Acquisition c([](const auto&) {});
                pair(c, 1100000000, 1066000000, 1100000000, 1);
            },
            "out-of-bound fusion pair accepted");
        rejected(
            [] {
                indoor_sensing::Acquisition c([](const auto&) {});
                c.odometry(1000000000, true);
                c.odometry(1100000000, true);
                c.scan(1100000000, 1, true);
                pair(c, 1100000000, 1100000000, 1100000000, 1);
                camera(c, 1100000000, 1100000000, 2);
            },
            "P01/P10 capture identity mismatch accepted");
        rejected(
            [] {
                indoor_sensing::Acquisition c([](const auto&) {});
                for (int n = 1; n <= 9; ++n)
                    c.scan(n, n, true);
            },
            "unbounded pending scan cache accepted");
        size_t continued = 0;
        indoor_sensing::Acquisition d([&](const auto&) { ++continued; });
        d.bootstrap(1000000000);
        for (uint64_t n = 1; n <= 3; ++n) {
            const int64_t t = 1000000000 + n * 100000000;
            d.odometry(t, n != 2);
            d.scan(t, n, true);
            pair(d, t, t, t, n);
            camera(d, t, t, n);
        }
        check(continued == 2,
              "invalid exact odometry stopped later valid acquisition");
        rejected(
            [] {
                indoor_sensing::Acquisition c([](const auto&) {});
                visual::FrameMetadata m;
                m.mutable_header()->set_frame_id("wrong_frame");
                m.set_capture_id(1);
                c.camera(m);
            },
            "wrong metadata frame accepted");
        rejected(
            [] {
                indoor_sensing::Acquisition c([](const auto&) {});
                c.odometry(1100000000, true);
                c.bootstrap(1000000000);
            },
            "late bootstrap accepted");
        size_t initial = 0;
        indoor_sensing::Acquisition e([&](const auto&) { ++initial; });
        e.bootstrap(1000000000);
        e.odometry(1100000000, true);
        e.scan(1100000000, 1, true);
        pair(e, 1100000000, 1084000000, 1092000000, 1);
        camera(e, 1084000000, 1092000000, 1);
        check(initial == 1,
              "actual initial support did not bracket first camera");
    std::cout << "PASS: past/exact/future association, real brackets, EOF, "
                 "original nested bytes, identity and bounds\n";
    return 0;
}
