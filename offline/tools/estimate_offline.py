#!/usr/bin/env python3
"""Offline NPZ/MCAP packaging only. All estimation and deskew run in C++.

The C++ worker receives a private binary stream of allowed observations; its mount
namespace contains no repository, dataset, truth, evaluator or earlier run files.
"""
import argparse
from collections import Counter
import csv
import hashlib
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'offline/src/offline_inputs'))
from offline_inputs.config import contained,load_profile, sha256, write_yaml
from offline_inputs.observations import IMU_COLUMNS, ObservationReader
from offline_inputs.wire import Event, Recording, cdr_encode, codec
from offline_inputs.reference import TRAJECTORY_FIELDS, load_topics
from offline_inputs.artifacts import close_worker, finalize_manifest
from offline_inputs.bootstrap import estimate as write_initial_support


def exact(stream, count):
    data = bytearray()
    while len(data) < count:
        part = stream.read(count - len(data))
        if not part:
            raise RuntimeError('C++ worker closed/truncated output; inspect worker.log')
        data.extend(part)
    return bytes(data)


def unpack(stream, fmt):
    return struct.unpack(fmt, exact(stream, struct.calcsize(fmt)))


def worker_command(root):
    prefix = root / 'offline/install/offline_perception'
    binary = prefix / 'lib/offline_perception/estimate_worker'
    library = prefix / 'lib/libindoor_gicp.so'
    if not binary.is_file() or not library.is_file():
        raise RuntimeError('C++ core not built; run ./start.sh build')
    command = ['bwrap', '--unshare-all', '--die-with-parent', '--new-session',
            '--ro-bind', '/usr', '/usr', '--ro-bind', '/lib', '/lib', '--ro-bind', '/lib64', '/lib64',
            '--dir', '/etc', '--ro-bind', '/etc/ld.so.cache', '/etc/ld.so.cache',
            '--proc', '/proc', '--dev', '/dev', '--tmpfs', '/tmp', '--dir', '/core', '--dir', '/core/lib',
            '--ro-bind', str(binary), '/core/estimate_worker',
            '--ro-bind', str(library), '/core/lib/libindoor_gicp.so',
            '--setenv', 'LD_LIBRARY_PATH', '/core/lib', '--chdir', '/core']
    return command + ['/core/estimate_worker']


def trajectory_row(stamp, sequence, matrix, valid):
    q = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    return (stamp, sequence, *matrix[:3, 3], *q, int(valid), 0, 0)


def estimate(reader, output, parameters, root):
    geometry = reader.known_geometry()
    imu = list(reader.imu())
    init = json.dumps({'geometry': geometry, 'parameters': parameters}).encode()
    command = worker_command(root)
    write_yaml(output / 'worker_isolation.yaml', {
        'command': command, 'core_language': 'C++17', 'data_channel': 'stdin_allowed_observations_only',
        'repository_mounted': False, 'dataset_mounted': False, 'network': 'unshared',
        'worker_sha256': sha256(root / 'offline/install/offline_perception/lib/offline_perception/estimate_worker'),
        'gicp_library_sha256': sha256(root / 'offline/install/offline_perception/lib/libindoor_gicp.so')})
    environment = {'PATH': '/usr/bin:/bin', 'LANG': 'C.UTF-8', 'OMP_NUM_THREADS': '1',
                   'OPENBLAS_NUM_THREADS': '1', 'HOME': '/tmp'}
    (output / 'points').mkdir()
    (output / 'point_sources').mkdir()
    scans = []
    with (output / 'worker.log').open('xb') as log, (output / 'trajectory_continuous.csv').open('x') as continuous:
        writer = csv.writer(continuous)
        writer.writerow(TRAJECTORY_FIELDS)
        child = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log,
                                 env=environment, close_fds=True, bufsize=0)
        try:
            child.stdin.write(struct.pack('<II', 0x314d4549, len(init)) + init + struct.pack('<I', len(imu)))
            for row in imu:
                child.stdin.write(struct.pack('<q6d', row['stamp_ns'], *[row[k] for k in IMU_COLUMNS[1:]]))
            if unpack(child.stdout, '<I')[0] != 0x314b4f49:
                raise RuntimeError('invalid worker initialization response')
            last_stamp = -1
            trajectory_sequence = 0
            for index in sorted(reader.scans):
                scan = reader.scan(index)
                n = len(scan.xyz)
                child.stdin.write(struct.pack('<BIqqI', ord('S'), index, scan.scan_start_ns, scan.scan_end_ns, n))
                for value in (np.asarray(scan.xyz, dtype='<f4'), np.asarray(scan.intensity, dtype='<f4'),
                              np.asarray(scan.time_offset_ns, dtype='<u4')):
                    child.stdin.write(value.tobytes())
                tag, scan_id, valid = unpack(child.stdout, '<BIB')
                if tag != ord('R') or scan_id != index:
                    raise RuntimeError('worker response identity mismatch')
                reason_len, = unpack(child.stdout, '<I')
                if reason_len > 1024 * 1024:
                    raise RuntimeError('oversize worker diagnostic')
                reason = exact(child.stdout, reason_len).decode()
                fitness, = unpack(child.stdout, '<d')
                matrix = np.frombuffer(exact(child.stdout, 128), dtype='<f8').reshape(4, 4).copy()
                velocity = unpack(child.stdout, '<3d')
                angular = unpack(child.stdout, '<3d')
                point_count, = unpack(child.stdout, '<I')
                if point_count > n:
                    raise RuntimeError('worker added point geometry')
                (output / 'points' / f'{index + 1:06d}.bin').write_bytes(exact(child.stdout, point_count * 24))
                indices = np.frombuffer(exact(child.stdout, point_count * 4), dtype='<u4')
                if (indices >= n).any() or len(np.unique(indices)) != point_count:
                    raise RuntimeError('worker changed raw point identity')
                np.savez_compressed(output / 'point_sources' / f'{index + 1:06d}.npz', raw_point_index=indices)
                state_count, = unpack(child.stdout, '<I')
                if state_count > len(imu) + 2:
                    raise RuntimeError('worker trajectory bound exceeded')
                for _ in range(state_count):
                    stamp, = unpack(child.stdout, '<q')
                    pose = np.frombuffer(exact(child.stdout, 128), dtype='<f8').reshape(4, 4)
                    if stamp > last_stamp:
                        trajectory_sequence += 1
                        writer.writerow(trajectory_row(stamp, trajectory_sequence, pose, valid))
                        last_stamp = stamp
                scans.append({'index': index, 'scan_start_ns': scan.scan_start_ns,
                              'scan_end_ns': scan.scan_end_ns, 'raw_points': n, 'output_points': point_count,
                              'valid': bool(valid), 'reason': reason, 'fitness_m2': fitness,
                              'matrix': matrix.tolist(), 'linear_velocity': velocity, 'angular_velocity': angular})
            child.stdin.write(b'E')
            child.stdin.close()
            if child.wait(timeout=30) != 0:
                raise RuntimeError('C++ worker failed; inspect worker.log')
        finally:
            close_worker(child)
    (output / 'scan_results.json').write_text(json.dumps(scans, indent=2) + '\n')
    return scans, geometry


def package(reader, output, scans, geometry, root):
    api = codec(root)
    registry = api.Registry(root / 'schema/indoor.desc')
    topics = load_topics(root)
    by_id = {spec['id']: (name, spec) for name, spec in topics.items()}
    sequence = Counter()
    config_version = geometry['config_version']
    def new(key, stamp):
        _, spec = by_id[key]
        message = registry.new(spec['proto_type'])
        sequence[key] += 1
        message.header.stamp_ns = int(stamp)
        message.header.sequence_id = sequence[key]
        message.header.config_version = config_version
        message.header.schema_major = 2
        message.header.frame_id = ('base_link' if key in ('configuration', 'static_tf') else
                                   'odom' if key == 'odom' else 'lidar_link' if key.startswith('lidar')
                                   else 'camera_color_optical_frame')
        return message
    epoch = geometry['time_model']['epoch_ns']
    camera = geometry['camera']
    schedule = [(epoch, 0, 'configuration', None), (epoch, 1, 'static_tf', None)]
    for index, row in reader.frames.items():
        for key in ('rgb', 'rgb_info', 'camera_meta'):
            schedule.append((int(row['rgb_stamp_ns']), 2, key, index))
        for key in ('depth', 'depth_info'):
            schedule.append((int(row['depth_stamp_ns']), 2, key, index))
    for row in scans:
        for key in ('lidar_points', 'lidar_meta', 'odom'):
            if key != 'lidar_points' or row['valid']:
                schedule.append((row['scan_end_ns'], 3, key, row['index']))
    scan_lookup = {row['index']: row for row in scans}
    recording = Recording(output / 'outputs.mcap', root, topics)
    counts = Counter()
    try:
        with (output / 'input_ledger.jsonl').open('x') as ledger, (output / 'trajectory_frontend.csv').open('x') as trajectory:
            writer = csv.writer(trajectory)
            writer.writerow(TRAJECTORY_FIELDS)
            for stamp, priority, key, index in sorted(schedule):
                msg = new(key, stamp)
                if key == 'configuration':
                    msg.schema_version = '0.3.0'
                    msg.calibration_sha256 = sha256(reader._root / 'calibration.yaml')
                    msg.time_model_sha256 = sha256(reader._root / 'time_model.yaml')
                    modules = {path.name: yaml.safe_load(path.read_text()) for path in sorted((root / 'config').glob('*.yaml'))}
                    msg.config_yaml = yaml.safe_dump({'config_version': config_version, 'synthetic': True,
                                                     'track': 'estimate', 'modules': modules,
                                                     'offline_geometry': geometry})
                elif key == 'static_tf':
                    msg.is_static = True
                    for value in geometry['frame_tree']:
                        tf = msg.transforms.add(parent_frame=value['parent'], child_frame=value['child'])
                        for axis, number in zip(('x', 'y', 'z'), value['translation']):
                            setattr(tf.translation, axis, number)
                        for axis, number in zip(('x', 'y', 'z', 'w'), value['quaternion_xyzw']):
                            setattr(tf.rotation, axis, number)
                elif key in ('rgb', 'depth'):
                    actual_stamp, image = reader.rgb(index) if key == 'rgb' else reader.depth(index)
                    if stamp != actual_stamp:
                        raise RuntimeError('observation acquisition stamp changed')
                    msg.height, msg.width = image.shape[:2]
                    msg.encoding = 'rgb8' if key == 'rgb' else '32FC1'
                    msg.step = msg.width * (3 if key == 'rgb' else 4)
                    msg.data = image.tobytes() if key == 'rgb' else np.asarray(image, dtype='<f4').tobytes()
                elif key in ('rgb_info', 'depth_info'):
                    msg.width, msg.height = camera['width'], camera['height']
                    msg.distortion_model = camera['distortion_model']
                    msg.d.extend(camera['d'])
                    fx, fy, cx, cy = [camera[k] for k in ('fx', 'fy', 'cx', 'cy')]
                    msg.k.extend([fx, 0, cx, 0, fy, cy, 0, 0, 1])
                    msg.r.extend([1, 0, 0, 0, 1, 0, 0, 0, 1])
                    msg.p.extend([fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0])
                elif key == 'camera_meta':
                    msg.capture_id = index + 1
                    msg.depth_stamp_ns = int(reader.frames[index]['depth_stamp_ns'])
                    msg.rgb_valid = msg.depth_valid = True
                    msg.exposure_known = False
                    msg.rgb_exposure_us = float('nan')
                else:
                    row = scan_lookup[index]
                    if key == 'lidar_points':
                        msg.height, msg.width, msg.point_step = 1, row['output_points'], 24
                        msg.row_step, msg.layout_id = msg.width * 24, 'processed_lidar'
                        msg.data = (output / 'points' / f'{index + 1:06d}.bin').read_bytes()
                        msg.scan_start_ns, msg.scan_end_ns = row['scan_start_ns'], row['scan_end_ns']
                        msg.deskewed = msg.tracking_valid = msg.is_dense = True
                        for name, offset, datatype in [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 7),
                                                       ('time_offset_ns', 16, 6), ('source_id', 20, 4)]:
                            msg.fields.add(name=name, offset=offset, datatype=datatype, count=1)
                    elif key == 'lidar_meta':
                        msg.capture_id, msg.source_id = index + 1, 1
                        msg.scan_start_ns, msg.scan_end_ns = row['scan_start_ns'], row['scan_end_ns']
                        msg.input_points, msg.output_points = row['raw_points'], row['output_points']
                        msg.deskewed = msg.tracking_valid = row['valid']
                    else:
                        matrix = np.asarray(row['matrix'])
                        q = Rotation.from_matrix(matrix[:3, :3]).as_quat()
                        for axis, value in zip(('x', 'y', 'z'), matrix[:3, 3]):
                            setattr(msg.pose.position, axis, value)
                        for axis, value in zip(('x', 'y', 'z', 'w'), q):
                            setattr(msg.pose.orientation, axis, value)
                        for axis, value in zip(('x', 'y', 'z'), row['linear_velocity']):
                            setattr(msg.linear_velocity, axis, value)
                        for axis, value in zip(('x', 'y', 'z'), row['angular_velocity']):
                            setattr(msg.angular_velocity, axis, value)
                        msg.child_frame_id, msg.tracking_valid = 'base_link', row['valid']
                        writer.writerow(trajectory_row(stamp, msg.header.sequence_id, matrix, row['valid']))
                envelope = api.encode(msg, config_version=config_version)
                topic = by_id[key][0]
                event = Event(topic, msg, envelope.payload, cdr_encode(envelope.proto_type, envelope.payload))
                recording.write(event)
                ledger.write(json.dumps(event.ledger()) + '\n')
                counts[key] += 1
    finally:
        recording.close()
    return dict(counts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset-id', required=True)
    parser.add_argument('--run-id', required=True)
    args = parser.parse_args()
    if re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}', args.run_id) is None:
        parser.error('run-id must be a simple directory name')
    root, dataset, profile = load_profile(ROOT, args.dataset_id)
    output = root / 'offline/runs' / args.run_id
    output.mkdir(parents=True, exist_ok=False)
    parameters_path = root / 'offline/src/offline_perception/frontend.yaml'
    parameters = yaml.safe_load(parameters_path.read_text())
    manifest = {'format_version': 1, 'run_id': args.run_id, 'dataset_id': args.dataset_id,
                'track': 'estimate', 'epoch': 1, 'truth_access': 'denied', 'status': 'RUNNING',
                'completed': False, 'core_language': 'C++17', 'offline_packaging_language': 'Python',
                'parameters_sha256': sha256(parameters_path), 'independent_verdict': 'NOT_RUN',
                'initialization_imu_samples': parameters['initialization_imu_samples'],
                'hardware_acceptance': 'NOT_EVALUATED', 'ros_domain_id': None,
                'artifact_scope': 'frontend_observations_and_estimated_motion_not_mapping'}
    write_yaml(output / 'run_manifest.yaml', manifest)
    write_yaml(output / 'effective_profile.yaml', {'input_profile': profile, 'frontend': parameters})
    try:
        with (output / 'observation_access.jsonl').open('x') as access:
            reader = ObservationReader(dataset, access)
            scans, geometry = estimate(reader, output, parameters, root)
            manifest['message_counts'] = package(reader, output, scans, geometry, root)
            support=write_initial_support(root,output,load_topics(root),scans)
            if support is not None:manifest['trajectory_bootstrap']=support
            manifest['valid_scans'] = sum(row['valid'] for row in scans)
            manifest['total_scans'] = len(scans)
            manifest['completed'] = True
            manifest['status'] = 'READY_FOR_TEST'
            manifest['outputs_sha256'] = sha256(output / 'outputs.mcap')
    except Exception as error:
        manifest.update(status='FAIL', completed=False, error=f'{type(error).__name__}: {error}')
        raise
    except KeyboardInterrupt:
        manifest.update(status='FAIL', completed=False, interrupted=True, error='KeyboardInterrupt')
        raise
    finally:
        manifest['effective_profile_sha256'] = sha256(output / 'effective_profile.yaml')
        finalize_manifest(output, manifest)
    print(json.dumps({'status': manifest['status'], 'run': str(output),
                      'valid_scans': manifest['valid_scans'], 'total_scans': manifest['total_scans']}))


if __name__ == '__main__':
    main()
