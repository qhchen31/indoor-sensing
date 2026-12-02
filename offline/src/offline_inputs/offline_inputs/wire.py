"""Strict CDR_LE carrier and MCAP reader. No generator/reference imports."""
from dataclasses import dataclass
import hashlib
import importlib.util
import struct
import sys


def codec(root):
    # Reuse the unique root codec; do not copy the interface into the overlay.
    name = '_indoor_root_codec'
    if name not in sys.modules:
        spec = importlib.util.spec_from_file_location(name, root / 'examples/proto_codec.py')
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
    return sys.modules[name]


def cdr_decode(data):
    if len(data) < 13 or data[:4] != b'\x00\x01\x00\x00':
        raise ValueError('expected complete CDR_LE ProtoEnvelope')
    length, = struct.unpack_from('<I', data, 4)
    if length < 2 or length > 1024 or 8 + length > len(data):
        raise ValueError('invalid CDR type string length')
    raw = data[8:8 + length]
    if raw[-1] != 0 or b'\0' in raw[:-1]:
        raise ValueError('invalid CDR type string terminator')
    kind = raw[:-1].decode('utf-8')
    offset = 4 + ((4 + length + 3) // 4) * 4
    if offset + 4 > len(data):
        raise ValueError('truncated CDR sequence length')
    size, = struct.unpack_from('<I', data, offset)
    if not 0 < size <= 64 * 1024 * 1024 or offset + 4 + size != len(data):
        raise ValueError('invalid CDR payload length')
    return kind, data[offset + 4:]


def cdr_encode(kind, payload):
    name = kind.encode() + b'\0'
    body = struct.pack('<I', len(name)) + name
    body += b'\0' * (-len(body) % 4)
    return b'\x00\x01\x00\x00' + body + struct.pack('<I', len(payload)) + payload


@dataclass(frozen=True)
class Event:
    topic: str
    message: object
    payload: bytes
    cdr: bytes

    @property
    def key(self):
        h = self.message.header
        return self.topic, h.stamp_ns, h.sequence_id, h.config_version

    def ledger(self, disposition='recorded', reason=''):
        return dict(zip(('topic', 'stamp_ns', 'sequence_id', 'config_version'), self.key),
                    proto_type=self.message.DESCRIPTOR.full_name,
                    payload_sha256=hashlib.sha256(self.payload).hexdigest(),
                    disposition=disposition, reason=reason)


def read_events(path, root, topics):
    from mcap.reader import make_reader
    api = codec(root)
    registry = api.Registry(root / 'schema/indoor.desc')
    sequences = {}
    previous = -1
    with path.open('rb') as stream:
        reader = make_reader(stream, validate_crcs=True)
        for schema, channel, record in reader.iter_messages(log_time_order=True):
            if (schema is None or schema.name != 'indoor_sensing_msgs/msg/ProtoEnvelope'
                    or schema.encoding != 'ros2msg' or channel.message_encoding != 'cdr'
                    or channel.topic not in topics):
                raise ValueError('unknown MCAP schema/channel/topic')
            kind, payload = cdr_decode(record.data)
            if kind != topics[channel.topic]['proto_type'] or channel.metadata.get('proto_type') != kind:
                raise ValueError('MCAP/topic/Protobuf type mismatch')
            msg = api.decode(api.Envelope(kind, payload), kind, registry,
                             max_bytes=topics[channel.topic].get('max_payload_bytes', 64 * 1024 * 1024))
            event = Event(channel.topic, msg, payload, record.data)
            h = msg.header
            if record.log_time != h.stamp_ns or record.publish_time != h.stamp_ns:
                raise ValueError('record/header acquisition timestamp mismatch')
            if h.stamp_ns < previous:
                raise ValueError('clock regression requires new run')
            if h.sequence_id <= sequences.get(channel.topic, 0):
                raise ValueError('duplicate or regressing per-topic sequence')
            sequences[channel.topic] = h.sequence_id
            previous = h.stamp_ns
            yield event


class Recording:
    def __init__(self, path, root, topics):
        from mcap.writer import CompressionType, Writer
        self.stream = path.open('xb')
        self.writer = Writer(self.stream, chunk_size=8 * 1024 * 1024,
                             compression=CompressionType.ZSTD, enable_data_crcs=True)
        self.writer.start(profile='ros2', library='indoor-offline-inputs-v1')
        schema = self.writer.register_schema('indoor_sensing_msgs/msg/ProtoEnvelope', 'ros2msg',
                                             (root / 'msg/ProtoEnvelope.msg').read_bytes())
        self.channels = {name: self.writer.register_channel(name, 'cdr', schema,
                         {'proto_type': topic['proto_type'], 'synthetic': 'true'})
                         for name, topic in topics.items()}

    def write(self, event):
        h = event.message.header
        self.writer.add_message(self.channels[event.topic], h.stamp_ns, event.cdr,
                                h.stamp_ns, h.sequence_id)

    def close(self):
        try:
            self.writer.finish()
        finally:
            self.stream.close()
