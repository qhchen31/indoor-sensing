"""Truth-labeled reference replay. This is not an estimator or a SLAM result."""
import argparse
from collections import Counter
import csv
import json
import os
from pathlib import Path
import re
import sys

import numpy as np
import yaml

from .config import contained, load_profile, sha256, write_yaml
from .wire import Recording, read_events
from .bootstrap import write as write_initial_support,same_pose,pose_values

TRAJECTORY_FIELDS = ('stamp_ns', 'sequence_id', 'tx', 'ty', 'tz', 'qx', 'qy', 'qz', 'qw',
                     'tracking_valid', 'pose_covariance_known', 'twist_covariance_known')


def load_topics(dataset):
    topics = {}
    for name in ('common', 'visual', 'lidar'):
        for topic in yaml.safe_load((dataset / f'config/{name}.yaml').read_text())['topics']:
            if topic['name'] in topics:
                raise ValueError('duplicate topic configuration')
            topics[topic['name']] = topic
    return topics


def point_sources(event, dataset, scans, output):
    msg = event.message
    row = scans.get(msg.scan_end_ns)
    if row is None or int(row['scan_start_ns']) != msg.scan_start_ns:
        raise ValueError('cloud has no matching indexed scan')
    path = contained(dataset, row['raw_path'])
    with np.load(path, allow_pickle=False) as archive:
        raw_time = archive['time_offset_ns']
    field = [f for f in msg.fields if f.name == 'time_offset_ns']
    if len(field) != 1 or field[0].datatype != 6 or field[0].count != 1:
        raise ValueError('cloud missing uint32 point time field')
    times = np.ndarray((msg.width,), dtype='<u4', buffer=msg.data,
                       offset=field[0].offset, strides=(msg.point_step,))
    if len(np.unique(raw_time)) != len(raw_time) or (np.diff(raw_time.astype(np.int64)) < 0).any():
        raise ValueError('ambiguous/unordered raw point times')
    indices = np.searchsorted(raw_time, times)
    if (indices >= len(raw_time)).any() or not np.array_equal(raw_time[indices], times):
        raise ValueError('processed point has no unique raw point identity')
    np.savez_compressed(output / f'{msg.header.sequence_id:06d}.npz', raw_point_index=indices.astype('<u4'))


def run(args):
    root, dataset, profile = load_profile(args.repo_root, args.dataset_id, args.profile)
    if re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}', args.run_id) is None:
        raise ValueError('run_id must be a simple unique directory name')
    if args.ros and (args.ros_domain_id is None or not 1 <= args.ros_domain_id <= 232):
        raise ValueError('--ros requires an explicit isolated --ros-domain-id in [1,232]')
    if args.dds_profile:
        os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(args.dds_profile.resolve())
        os.environ['RMW_FASTRTPS_USE_QOS_FROM_XML'] = '1'
    output = contained(root / 'offline/runs', args.run_id)
    output.mkdir(parents=True, exist_ok=False)
    manifest = {'format_version': 1, 'run_id': args.run_id, 'dataset_id': args.dataset_id,
                'track': 'reference', 'epoch': 1, 'truth_access': 'allowed_and_labeled', 'synthetic': True,
                'status': 'RUNNING', 'completed': False,
                'artifact_scope': 'reference_input_republication_not_fusion_or_mapping',
                'ros_domain_id': args.ros_domain_id if args.ros else None,
                'underlay': str(root / 'install'),
                'hardware_acceptance': 'NOT_EVALUATED', 'independent_verdict': 'NOT_RUN',
                'native_ros_published': args.ros,
                'actual_qos': 'reliable_keep_last_8_snapshots_transient_local_depth_1' if args.ros else None,
                'dds_ack_batch_events': 4 if args.ros else None,
                'native_unknown_covariance': 'all NaN; no invented precision',
                'runtime_performance_acceptance': False}
    manifest_path = output / 'run_manifest.yaml'
    middleware_profile = os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE')
    if middleware_profile:
        manifest['dds_transport_profile'] = {'path': middleware_profile, 'sha256': sha256(middleware_profile)}
    manifest['rmw_fastrtps_use_qos_from_xml'] = os.environ.get('RMW_FASTRTPS_USE_QOS_FROM_XML', '')
    write_yaml(manifest_path, manifest)
    recording = publisher = None
    try:
        identity = {name: sha256(dataset / name) for name in ('inputs.mcap', 'calibration.yaml', 'time_model.yaml')}
        manifest['input_identity'] = identity
        write_yaml(output / 'effective_profile.yaml', profile)
        manifest['effective_profile_sha256'] = sha256(output / 'effective_profile.yaml')
        topics = load_topics(root)
        expected = profile['dataset']
        expected_counts = {name: (1 if spec['id'] in ('configuration', 'static_tf') else
                                 expected['expected_lidar_scans'] if spec['id'] in ('lidar_points', 'lidar_meta', 'odom')
                                 else expected['expected_rgbd_pairs']) for name, spec in topics.items()}
        if sum(expected_counts.values()) != expected['expected_messages']:
            raise ValueError('registry count contract inconsistent')
        with (dataset / 'lidar.csv').open() as stream:
            scans = {int(r['scan_end_ns']): r for r in csv.DictReader(stream)}
        sources = output / 'point_sources'
        sources.mkdir()
        recording = Recording(output / 'outputs.mcap', root, topics)
        if args.ros:
            os.environ['ROS_DOMAIN_ID'] = str(args.ros_domain_id)
            # Humble appends its own default SHM transport for localhost_only=1.
            # The explicit XML already restricts UDP to loopback and sizes SHM.
            os.environ['ROS_LOCALHOST_ONLY'] = '0' if args.dds_profile else '1'
            from .ros_adapter import ReferencePublisher
            publisher = ReferencePublisher(topics, args.min_subscribers, args.discovery_timeout)
        counts, snapshots = Counter(), set();first_odometry=None
        with (output / 'input_ledger.jsonl').open('x') as ledger, (output / 'trajectory_frontend.csv').open('x') as trajectory:
            writer = csv.writer(trajectory)
            writer.writerow(TRAJECTORY_FIELDS)
            for event in read_events(dataset / 'inputs.mcap', root, topics):
                msg = event.message
                kind = msg.DESCRIPTOR.full_name
                spec = topics[event.topic]
                if spec['id'] in ('configuration', 'static_tf'):
                    snapshots.add(spec['id'])
                    if kind == 'runtime.RuntimeConfiguration':
                        if (msg.calibration_sha256 != identity['calibration.yaml']
                                or msg.time_model_sha256 != identity['time_model.yaml']):
                            raise ValueError('runtime snapshot geometry/time hash mismatch')
                    if kind == 'common.TransformTree':
                        validate_tree(msg)
                elif snapshots != {'configuration', 'static_tf'}:
                    raise ValueError('observations before required configuration/geometry')
                if kind == 'motion.Odometry':
                    if first_odometry is None:first_odometry=event
                    p, q, h = msg.pose.position, msg.pose.orientation, msg.header
                    if not np.isfinite([p.x, p.y, p.z]).all():
                        raise ValueError('nonfinite reference pose')
                    writer.writerow((h.stamp_ns, h.sequence_id, p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                                     int(msg.tracking_valid), int(msg.pose_covariance_known), int(msg.twist_covariance_known)))
                elif kind == 'lidar.PointCloud':
                    point_sources(event, dataset, scans, sources)
                if publisher:
                    publisher.publish(event)
                recording.write(event)
                ledger.write(json.dumps(event.ledger('published_and_recorded' if publisher else 'recorded')) + '\n')
                counts[event.topic] += 1
            if dict(counts) != expected_counts:
                raise ValueError(f'incomplete reference event set: {dict(counts)} expected {expected_counts}')
        recording.close()
        recording = None
        if publisher:
            publisher.finish()
        if first_odometry is not None:
            # Reference-only oracle access. Estimate packaging never calls this
            # path: it serializes the isolated C++ worker's actual initial state.
            oracle=dataset/'ground_truth/trajectory.csv'
            oracle_sha=sha256(oracle)
            end=first_odometry.message.header.stamp_ns;start=int(scans[end]['scan_start_ns'])
            initial=endpoint=None
            with oracle.open() as stream:
                for index,row in enumerate(csv.DictReader(stream)):
                    time=int(row['stamp_ns'])
                    if time>end:break
                    pose=[float(row[k]) for k in ('x','y','z','qx','qy','qz','qw')]
                    if time==start:initial=(index,pose)
                    if time==end:endpoint=pose
            if initial is None or endpoint is None or not same_pose(endpoint,pose_values(first_odometry.message)):
                raise ValueError('reference initial state/P08 gauge mismatch or missing exact source row')
            identity['ground_truth/trajectory.csv']=oracle_sha
            manifest['trajectory_bootstrap']=write_initial_support(root,output,first_odometry,start,initial[1],
                'reference',dict(kind='explicit_reference_oracle_row',path='ground_truth/trajectory.csv',
                    sha256=oracle_sha,row_index=initial[0]))
        manifest.update(status='READY_FOR_TEST', completed=True, message_counts=dict(counts),
                        recorded_messages=sum(counts.values()), outputs_sha256=sha256(output / 'outputs.mcap'))
    except Exception as error:
        manifest.update(status='FAIL', completed=False, error=f'{type(error).__name__}: {error}')
        raise
    except KeyboardInterrupt:
        manifest.update(status='FAIL', completed=False, interrupted=True, error='KeyboardInterrupt')
        raise
    finally:
        from .artifacts import finalize_manifest
        if recording:
            recording.close()
        if publisher:
            publisher.close()
        finalize_manifest(output, manifest)
    print(json.dumps({'status': manifest['status'], 'run': str(output),
                      'recorded_messages': manifest['recorded_messages']}))


def validate_tree(msg):
    parents = {}
    for transform in msg.transforms:
        p = transform.translation
        if not np.isfinite([p.x, p.y, p.z]).all():
            raise ValueError('nonfinite static translation')
        parents[transform.child_frame] = transform.parent_frame
    for child in parents:
        visited = set()
        current = child
        while current in parents:
            if current in visited:
                raise ValueError('static TF cycle')
            visited.add(current)
            current = parents[current]
        if current != 'base_link':
            raise ValueError('static TF not rooted in base_link')
    if not {'lidar_link', 'lidar_imu_link', 'camera_color_optical_frame'}.issubset(parents):
        raise ValueError('required sensor geometry absent')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo-root', type=Path, required=True)
    parser.add_argument('--dataset-id', required=True)
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--profile', type=Path)
    parser.add_argument('--ros', action='store_true')
    parser.add_argument('--ros-domain-id', type=int)
    parser.add_argument('--min-subscribers', type=int, default=0)
    parser.add_argument('--discovery-timeout', type=float, default=30.)
    parser.add_argument('--dds-profile', type=Path, help='explicit local offline Fast DDS XML profile')
    args = parser.parse_args(argv)
    if args.min_subscribers < 0 or args.discovery_timeout <= 0:
        parser.error('invalid discovery bounds')
    run(args)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
