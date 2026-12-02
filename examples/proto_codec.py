"""Runnable protobuf payload codec. Envelope is a Python stand-in, not ROS CDR.
Requires protobuf >= 4.25; reads the compiled FileDescriptorSet in schema/.
"""
from dataclasses import dataclass
import math
from pathlib import Path

from google.protobuf import descriptor_pb2, descriptor_pool, message_factory
from google.protobuf.message import DecodeError


@dataclass(frozen=True)
class Envelope:
    proto_type: str
    payload: bytes


class Registry:
    def __init__(self, descriptor_file):
        descriptor_set = descriptor_pb2.FileDescriptorSet.FromString(Path(descriptor_file).read_bytes())
        self.pool = descriptor_pool.DescriptorPool()
        pending = list(descriptor_set.file)
        while pending:
            progress = False
            for file in pending[:]:
                try:
                    self.pool.Add(file)
                except TypeError:
                    continue
                pending.remove(file)
                progress = True
            if not progress:
                raise ValueError("unresolvable descriptor imports")

    def new(self, full_name):
        descriptor = self.pool.FindMessageTypeByName(full_name)
        return message_factory.GetMessageClass(descriptor)()


def validate_map_identity(identity, *, allow_zero_revision=False):
    if (not identity.map_id or len(identity.map_id.encode("utf-8")) > 128
            or (not allow_zero_revision and identity.revision == 0)):
        raise ValueError("invalid map identity/revision")


def validate(message, config_version=None, *, require_map_identity=False):
    if not message.HasField("header"):
        raise ValueError("missing header")
    header = message.header
    if (header.schema_major != 2 or not header.config_version or not header.sequence_id
            or not header.frame_id or header.stamp_ns < 0):
        raise ValueError("invalid header/schema")
    if config_version is not None and header.config_version != config_version:
        raise ValueError("inactive configuration")
    kind = message.DESCRIPTOR.full_name
    if kind == "visual.ImageFrame":
        bpp = {"rgb8": 3, "32FC1": 4}.get(message.encoding)
        if (not bpp or not message.width or not message.height or message.is_bigendian
                or message.step < message.width * bpp or len(message.data) != message.step * message.height):
            raise ValueError("invalid image dimensions/encoding/payload")
    elif kind == "visual.CameraInfo":
        if (not message.width or not message.height or len(message.k) != 9
                or len(message.r) != 9 or len(message.p) != 12
                or not all(math.isfinite(x) for x in list(message.k) + list(message.r) + list(message.p))):
            raise ValueError("invalid camera matrices")
    elif kind == "lidar.PointCloud":
        expected_steps = {"processed_lidar": 24, "fused_lidar": 32, "map_xyzrgb_v1": 16}
        if (message.height != 1 or message.is_bigendian or not message.point_step
                or expected_steps.get(message.layout_id) != message.point_step
                or message.row_step != message.width * message.point_step
                or len(message.data) != message.row_step * message.height or not message.fields):
            raise ValueError("invalid cloud dimensions/payload")
        used, names = set(), set()
        sizes = {1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8}
        for field in message.fields:
            length = sizes.get(field.datatype, 0) * field.count
            end = field.offset + length
            if (not field.name or field.name in names or not length or
                    end > message.point_step):
                raise ValueError("invalid/overlapping cloud field")
            region = set(range(field.offset, end))
            if region & used:
                raise ValueError("invalid/overlapping cloud field")
            names.add(field.name)
            used |= region
        if message.layout_id in {"processed_lidar", "fused_lidar"}:
            if message.HasField("map_identity"):
                raise ValueError("map identity on non-map cloud")
            if (message.scan_start_ns > message.scan_end_ns or message.header.stamp_ns != message.scan_end_ns
                    or not message.deskewed or message.header.frame_id != "lidar_link"):
                raise ValueError("invalid scan reference/deskew")
        elif message.layout_id != "map_xyzrgb_v1" or message.header.frame_id != "map":
            raise ValueError("unknown cloud layout")
        else:
            if message.HasField("map_identity"):
                validate_map_identity(message.map_identity)
            elif require_map_identity:
                raise ValueError("new map publication requires identity")
    elif kind == "motion.Odometry":
        if header.frame_id != "odom" or message.child_frame_id != "base_link" or not message.HasField("pose"):
            raise ValueError("invalid odometry frames/pose")
        for known, values in [(message.pose_covariance_known, message.pose_covariance),
                              (message.twist_covariance_known, message.twist_covariance)]:
            if len(values) != (36 if known else 0) or not all(math.isfinite(x) for x in values):
                raise ValueError("invalid covariance representation")
        p, q = message.pose.position, message.pose.orientation
        if not all(math.isfinite(x) for x in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            raise ValueError("nonfinite odometry pose")
        if abs(sum(x*x for x in (q.x, q.y, q.z, q.w)) - 1.0) > 1e-3:
            raise ValueError("invalid odometry quaternion")
    elif kind == "mapping.OccupancyGrid":
        if (header.frame_id != "map" or not math.isfinite(message.resolution_m) or message.resolution_m <= 0
                or not message.width or not message.height or len(message.cells) != message.width * message.height
                or any(x > 100 and x != 255 for x in message.cells)):
            raise ValueError("invalid occupancy grid")
        if message.HasField("map_identity"):
            validate_map_identity(message.map_identity)
        elif require_map_identity:
            raise ValueError("new map publication requires identity")
    elif kind == "mapping.MappingStatus":
        if header.frame_id != "map" or not message.HasField("map_identity"):
            raise ValueError("missing mapping status identity/frame")
        validate_map_identity(message.map_identity, allow_zero_revision=True)
        if (message.localization_state not in range(5)
                or len(message.diagnostic.encode("utf-8")) > 512
                or not 0 <= message.last_observation_stamp_ns <= header.stamp_ns
                or not 0 <= message.map_to_odom_reference_stamp_ns <= header.stamp_ns):
            raise ValueError("invalid mapping status state/timestamp/diagnostic")
        if message.localization_valid and (message.localization_state != 2 or not message.map_to_odom_valid):
            raise ValueError("inconsistent localization validity")
        if message.map_to_odom_valid and (message.map_identity.revision == 0 or message.correction_sequence == 0):
            raise ValueError("valid correction requires committed map and sequence")
    elif kind == "common.TransformTree":
        children = set()
        if not message.is_static or not message.transforms:
            raise ValueError("expected static rig tree")
        for transform in message.transforms:
            q = transform.rotation
            if (not transform.parent_frame or not transform.child_frame or
                    transform.child_frame == transform.parent_frame or transform.child_frame in children or
                    not all(math.isfinite(x) for x in (q.x, q.y, q.z, q.w)) or
                    abs(sum(x*x for x in (q.x, q.y, q.z, q.w)) - 1.0) > 1e-3):
                raise ValueError("invalid transform")
            children.add(transform.child_frame)
    elif kind == "runtime.RuntimeConfiguration":
        if message.schema_version != "0.3.0" or not message.config_yaml:
            raise ValueError("invalid runtime configuration")
    elif kind == "fusion.FrameMetadata":
        if len(message.failure_reason.encode("utf-8")) > 512 or message.colored_points > message.total_points:
            raise ValueError("invalid fusion metadata")


def encode(message, *, config_version=None, max_bytes=64*1024*1024, require_map_identity=False):
    # New map publishers pass True; the default preserves legacy codec usage.
    validate(message, config_version, require_map_identity=require_map_identity)
    size = message.ByteSize()
    if not 0 < size <= max_bytes:
        raise ValueError("payload size rejected")
    return Envelope(message.DESCRIPTOR.full_name, message.SerializeToString())


def decode(envelope, expected_type, registry, *, config_version=None, max_bytes=64*1024*1024):
    if envelope.proto_type != expected_type:
        raise ValueError("topic/envelope type mismatch")
    if not 0 < len(envelope.payload) <= max_bytes:
        raise ValueError("payload size rejected")
    message = registry.new(expected_type)
    try:
        message.ParseFromString(envelope.payload)
    except DecodeError as error:
        raise ValueError("malformed protobuf") from error
    validate(message, config_version)
    return message
