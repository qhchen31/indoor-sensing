"""Native ROS reference consumer/adapter with one odom/static-TF authority.

Only /adapter/rtabmap/** carries private sensor inputs. map->odom belongs to the
future backend and is never fabricated here. No internal odometry is launched.
"""
import math
import os
import sys
import time
from array import array

HISTORY_DEPTH = 8
ACK_BATCH_EVENTS = 4


class ReferencePublisher:
    def __init__(self, topics, min_subscribers, discovery_timeout, emit_native=True):
        import rclpy
        from indoor_sensing_msgs.msg import ProtoEnvelope
        from rosgraph_msgs.msg import Clock
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
        from sensor_msgs.msg import Image, CameraInfo, PointCloud2
        from nav_msgs.msg import Odometry
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node('offline_reference_provider',
                                     parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.envelope_type, self.clock_type = ProtoEnvelope, Clock
        self.topics = topics
        self.publishers = {}
        for name, spec in topics.items():
            snapshot = spec['id'] in ('configuration', 'static_tf')
            qos = QoSProfile(depth=1 if snapshot else HISTORY_DEPTH, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL if snapshot else DurabilityPolicy.VOLATILE)
            self.publishers[name] = self.node.create_publisher(ProtoEnvelope, name, qos)
        self.clock = self.node.create_publisher(Clock, '/clock', HISTORY_DEPTH)
        self.emit_native = emit_native
        self.static_tf = StaticTransformBroadcaster(self.node) if emit_native else None
        self.odom_tf = TransformBroadcaster(self.node) if emit_native else None
        native_types = {'rgb': Image, 'depth': Image, 'rgb_info': CameraInfo, 'depth_info': CameraInfo,
                        'lidar_points': PointCloud2, 'odom': Odometry}
        native_qos = QoSProfile(depth=HISTORY_DEPTH, reliability=ReliabilityPolicy.RELIABLE)
        self.native = {key: self.node.create_publisher(kind, '/adapter/rtabmap/' + key, native_qos)
                       for key, kind in native_types.items()} if emit_native else {}
        self.pending = set()
        self.batch_events = 0
        deadline = time.monotonic() + discovery_timeout
        while any(p.get_subscription_count() < min_subscribers for p in self.publishers.values()):
            if time.monotonic() > deadline:
                missing = [t for t, p in self.publishers.items() if p.get_subscription_count() < min_subscribers]
                self.close()
                raise RuntimeError(f'DDS subscriber discovery watchdog: {missing}')
            rclpy.spin_once(self.node, timeout_sec=.05)

    @staticmethod
    def header(target, source):
        target.frame_id = source.frame_id
        target.stamp.sec, target.stamp.nanosec = divmod(source.stamp_ns, 1_000_000_000)

    @staticmethod
    def pose(target, source):
        for key in ('x', 'y', 'z'):
            setattr(target.position, key, getattr(source.position, key))
        for key in ('x', 'y', 'z', 'w'):
            setattr(target.orientation, key, getattr(source.orientation, key))

    def publish(self, event, *, emit_clock=True, emit_observation=True):
        from geometry_msgs.msg import TransformStamped
        from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
        from nav_msgs.msg import Odometry
        from rclpy.duration import Duration
        msg = event.message
        key = self.topics[event.topic]['id']
        tick = self.clock_type()
        tick.clock.sec, tick.clock.nanosec = divmod(msg.header.stamp_ns, 1_000_000_000)
        if emit_clock:
            self.clock.publish(tick)
            self.pending.add(self.clock)
        if not emit_observation:
            self._finish_event(key)
            return
        self.publishers[event.topic].publish(self.envelope_type(
            proto_type=msg.DESCRIPTOR.full_name, payload=array('B', event.payload)))
        self.pending.add(self.publishers[event.topic])
        if not self.emit_native:
            self._finish_event(key)
            return
        if key == 'static_tf':
            transforms = []
            for value in msg.transforms:
                tf = TransformStamped()
                self.header(tf.header, msg.header)
                tf.header.frame_id, tf.child_frame_id = value.parent_frame, value.child_frame
                for axis in ('x', 'y', 'z'):
                    setattr(tf.transform.translation, axis, getattr(value.translation, axis))
                for axis in ('x', 'y', 'z', 'w'):
                    setattr(tf.transform.rotation, axis, getattr(value.rotation, axis))
                transforms.append(tf)
            self.static_tf.sendTransform(transforms)
        elif key in ('rgb', 'depth'):
            value = Image()
            self.header(value.header, msg.header)
            for field in ('width', 'height', 'encoding', 'step', 'is_bigendian', 'data'):
                setattr(value, field, array('B', msg.data) if field == 'data' else getattr(msg, field))
            self.native[key].publish(value)
        elif key in ('rgb_info', 'depth_info'):
            value = CameraInfo()
            self.header(value.header, msg.header)
            for field in ('width', 'height', 'distortion_model', 'binning_x', 'binning_y'):
                setattr(value, field, getattr(msg, field))
            for field in ('d', 'k', 'r', 'p'):
                setattr(value, field, list(getattr(msg, field)))
            for field in ('x_offset', 'y_offset', 'width', 'height', 'do_rectify'):
                setattr(value.roi, field, getattr(msg.roi, field))
            self.native[key].publish(value)
        elif key == 'lidar_points':
            if not msg.tracking_valid or not msg.deskewed:
                self._finish_event(key)
                return
            value = PointCloud2()
            self.header(value.header, msg.header)
            for field in ('height', 'width', 'is_bigendian', 'point_step', 'row_step', 'data', 'is_dense'):
                setattr(value, field, array('B', msg.data) if field == 'data' else getattr(msg, field))
            value.fields = [PointField(name=f.name, offset=f.offset, datatype=f.datatype, count=f.count)
                            for f in msg.fields]
            self.native[key].publish(value)
        elif key == 'odom':
            value = Odometry()
            self.header(value.header, msg.header)
            value.child_frame_id = msg.child_frame_id
            self.pose(value.pose.pose, msg.pose)
            for axis in ('x', 'y', 'z'):
                setattr(value.twist.twist.linear, axis, getattr(msg.linear_velocity, axis))
                setattr(value.twist.twist.angular, axis, getattr(msg.angular_velocity, axis))
            # nav_msgs has no unknown flag; retain missing precision as NaN.
            value.pose.covariance = list(msg.pose_covariance) if msg.pose_covariance_known else [math.nan] * 36
            value.twist.covariance = list(msg.twist_covariance) if msg.twist_covariance_known else [math.nan] * 36
            if msg.tracking_valid:
                self.native[key].publish(value)
                tf = TransformStamped()
                tf.header, tf.child_frame_id = value.header, value.child_frame_id
                tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = (
                    value.pose.pose.position.x, value.pose.pose.position.y, value.pose.pose.position.z)
                tf.transform.rotation = value.pose.pose.orientation
                self.odom_tf.sendTransform(tf)
        self._finish_event(key)

    def _finish_event(self, key):
        self.rclpy.spin_once(self.node, timeout_sec=0.)
        if key in self.native:
            self.pending.add(self.native[key])
        self.batch_events += 1
        # Bounded batches stay below each stream publisher's history depth (8).
        # An ACK for every individual image serializes DDS heartbeat waits.
        # Configuration is flushed before the first observation.
        if self.batch_events >= ACK_BATCH_EVENTS or key in ('configuration', 'static_tf'):
            self._ack_pending()

    def _ack_pending(self):
        from rclpy.duration import Duration
        for publisher in self.pending:
            started = time.monotonic()
            if os.environ.get('INDOOR_DDS_ACK_DEBUG') == '1':
                print(f'DDS_ACK_BEGIN topic={publisher.topic_name} subscribers={publisher.get_subscription_count()}', file=sys.stderr, flush=True)
            if not publisher.wait_for_all_acked(Duration(seconds=30)):
                raise RuntimeError('DDS acknowledgment watchdog; batch not completed')
            if os.environ.get('INDOOR_DDS_ACK_DEBUG') == '1':
                print(f'DDS_ACK_END topic={publisher.topic_name} watchdog_elapsed_s={time.monotonic()-started:.6f}', file=sys.stderr, flush=True)
        self.pending.clear()
        self.batch_events = 0

    def finish(self):
        self._ack_pending()

    def close(self):
        if hasattr(self, 'node'):
            self.node.destroy_node()
            del self.node
        if self.rclpy.ok():
            self.rclpy.shutdown()
