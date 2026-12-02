# Transparent ROS carrier. All business fields live in the protobuf payload.
# Must match the configured topic's full protobuf message name.
string proto_type
# Exactly one serialized protobuf message; no custom length prefix or JSON.
uint8[] payload
