#pragma once
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include "indoor_sensing_msgs/msg/proto_envelope.hpp"

namespace indoor_transport {
using Envelope = indoor_sensing_msgs::msg::ProtoEnvelope;
// Example cap, not a hardware guarantee. Topic-specific cap comes from YAML.
constexpr std::size_t kDefaultMaxBytes = 64u * 1024u * 1024u;

/// @brief Validates and serializes a Protobuf message into a ROS 2 ProtoEnvelope.
/// @details Validate is mandatory: parsing success alone does not prove valid
/// geometry, schema_major, config_version, dimensions, timestamps, or tracking.
template<class Proto, class Validate>
Envelope Encode(const Proto& message, Validate validate,
                std::size_t max_bytes = kDefaultMaxBytes) {
  validate(message);
  const auto size = message.ByteSizeLong();
  if (size == 0 || size > max_bytes ||
      size > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    throw std::runtime_error("protobuf payload size rejected");
  }
  Envelope envelope;
  envelope.proto_type = message.GetTypeName();
  envelope.payload.resize(size);
  if (!message.SerializeToArray(envelope.payload.data(), static_cast<int>(size))) {
    throw std::runtime_error("protobuf serialization failed");
  }
  return envelope;
}

/// @brief Deserializes and validates a Protobuf message from a ProtoEnvelope,
/// verifying exact type-name match and payload size bounds.
template<class Proto, class Validate>
Proto Decode(const Envelope& envelope, const std::string& configured_type,
             Validate validate, std::size_t max_bytes = kDefaultMaxBytes) {
  Proto message;
  if (envelope.proto_type != configured_type ||
      envelope.proto_type != message.GetTypeName()) {
    throw std::runtime_error("topic/envelope/protobuf type mismatch");
  }
  const auto size = envelope.payload.size();
  if (size == 0 || size > max_bytes ||
      size > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
    throw std::runtime_error("protobuf payload size rejected");
  }
  if (!message.ParseFromArray(envelope.payload.data(), static_cast<int>(size))) {
    throw std::runtime_error("protobuf parsing failed");
  }
  validate(message);
  return message;
}
}  // namespace indoor_transport
