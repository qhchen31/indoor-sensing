#include "inputs/proto_codec.hpp"
#include "visual.pb.h"
#include <cmath>
#include <iostream>
#include <stdexcept>

/// @brief Validates an rgb8 ImageFrame against schema_major=2 layout invariants.
/// Small working example; production validators also check topic-specific
/// profile, active config version, acquisition time, and matching CameraInfo.
void ValidateRgb(const visual::ImageFrame& frame) {
    if (!frame.has_header() || frame.header().schema_major() != 2 ||
        frame.header().config_version() == 0 ||
        frame.header().sequence_id() == 0 ||
        frame.header().frame_id().empty() || frame.encoding() != "rgb8" ||
        frame.is_bigendian() || frame.width() == 0 || frame.height() == 0 ||
        static_cast<uint64_t>(frame.step()) <
            static_cast<uint64_t>(frame.width()) * 3 ||
        frame.data().size() !=
            static_cast<uint64_t>(frame.step()) * frame.height()) {
        throw std::runtime_error("invalid RGB frame");
    }
}

/// @brief Entry point: verifies ProtoEnvelope encode/decode round-trip fidelity.
int main() {
    visual::ImageFrame source;
    auto* header = source.mutable_header();
    header->set_schema_major(2);
    header->set_config_version(1);
    header->set_sequence_id(1);
    header->set_stamp_ns(1'000'000'000);
    header->set_frame_id("camera_color_optical_frame");
    source.set_width(2);
    source.set_height(1);
    source.set_encoding("rgb8");
    source.set_step(6);
    source.set_data(std::string("\xff\x00\x00\x00\xff\x00", 6));
    const auto envelope = indoor_transport::Encode(source, ValidateRgb);
    const auto decoded = indoor_transport::Decode<visual::ImageFrame>(
        envelope, "visual.ImageFrame", ValidateRgb);
    if (decoded.data() != source.data())
        return 1;
    std::cout << "Protobuf envelope roundtrip passed\n";
}
