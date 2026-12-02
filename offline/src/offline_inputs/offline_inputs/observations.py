"""Observation-only API: indexed observations and known geometry, never oracle MCAP.

The adapter is a trusted boundary. Estimators receive its return values, not this
reader or a dataset path. OS-level worker isolation belongs to the estimate runner.
"""
import csv
from dataclasses import dataclass
import json
from pathlib import Path
import re

import numpy as np
import yaml

from .config import contained, sha256

IMU_COLUMNS = ('stamp_ns', 'gyro_x', 'gyro_y', 'gyro_z', 'accel_x', 'accel_y', 'accel_z')
SCAN_ARRAYS = ('xyz', 'intensity', 'ring', 'time_offset_ns', 'timestamp_ns')


@dataclass(frozen=True)
class Scan:
    index: int
    scan_start_ns: int
    scan_end_ns: int
    xyz: np.ndarray
    intensity: np.ndarray
    ring: np.ndarray
    time_offset_ns: np.ndarray
    timestamp_ns: np.ndarray
    raw_point_index: np.ndarray


class ObservationReader:
    def __init__(self, dataset, access_log=None):
        self._root = Path(dataset).resolve()
        self._access_log = access_log
        self.frames = self._index('frames.csv', ('index', 'rgb_stamp_ns', 'depth_stamp_ns', 'rgb_path', 'depth_path'))
        self.scans = self._index('lidar.csv', ('index', 'scan_start_ns', 'scan_end_ns', 'raw_path'))

    def _allowed(self, relative):
        value = str(relative)
        if (value not in {'frames.csv', 'lidar.csv', 'raw/imu.csv', 'calibration.yaml', 'time_model.yaml'}
                and re.fullmatch(r'(?:rgb/[0-9]+\.png|depth/[0-9]+\.npz|raw/lidar/[0-9]+\.npz)', value) is None):
            raise PermissionError(f'not an allowed observation: {value}')
        current = self._root
        for part in Path(value).parts:
            current = current / part
            if current.is_symlink():
                raise PermissionError(f'symlink in observation path: {value}')
        path = contained(self._root, value)
        if self._access_log is not None:
            self._access_log.write(json.dumps({'path': value, 'resolved_path': str(path.relative_to(self._root)), 'role': 'observation_adapter',
                                                'operation': 'read', 'sha256': sha256(path) if path.is_file() else None}) + '\n')
        return path

    def _index(self, name, fields):
        result = {}
        with self._allowed(name).open() as stream:
            for raw in csv.DictReader(stream):
                row = {key: raw[key] for key in fields}
                index = int(row['index'])
                if index < 0 or index in result:
                    raise ValueError(f'duplicate/negative index in {name}')
                result[index] = row
        if not result:
            raise ValueError(f'empty observation index: {name}')
        return result

    def scan(self, index):
        row = self.scans[index]
        start, end = int(row['scan_start_ns']), int(row['scan_end_ns'])
        with np.load(self._allowed(row['raw_path']), allow_pickle=False) as archive:
            # Named access only. Forbidden arrays are never decompressed/read.
            values = {key: archive[key].copy() for key in SCAN_ARRAYS}
        n = len(values['xyz'])
        if (start < 0 or end <= start or values['xyz'].shape != (n, 3)
                or n == 0 or not np.isfinite(values['xyz']).all()
                or any(values[k].shape != (n,) for k in SCAN_ARRAYS[1:])
                or not np.isfinite(values['intensity']).all()):
            raise ValueError('invalid raw scan geometry/dimensions')
        offsets, stamps = values['time_offset_ns'], values['timestamp_ns']
        if (offsets.dtype.kind not in 'iu' or stamps.dtype.kind not in 'iu'
                or values['ring'].dtype.kind not in 'iu'
                or (offsets < 0).any() or (offsets > np.iinfo(np.uint32).max).any()
                or (offsets >= end - start).any()
                or not np.array_equal(stamps, start + offsets.astype(np.int64))
                or (np.diff(stamps.astype(np.int64)) < 0).any()):
            raise ValueError('invalid point acquisition time/ring representation')
        for value in values.values():
            value.flags.writeable = False
        indices = np.arange(n, dtype='<u4')
        indices.flags.writeable = False
        return Scan(index, start, end, **values, raw_point_index=indices)

    def imu(self):
        previous = -1
        with self._allowed('raw/imu.csv').open() as stream:
            for raw in csv.DictReader(stream):
                row = {key: int(raw[key]) if key == 'stamp_ns' else float(raw[key]) for key in IMU_COLUMNS}
                if row['stamp_ns'] <= previous or not all(np.isfinite(v) for v in row.values()):
                    raise ValueError('nonfinite or unordered IMU observation')
                previous = row['stamp_ns']
                yield row

    def rgb(self, index):
        import cv2
        row = self.frames[index]
        value = cv2.imread(str(self._allowed(row['rgb_path'])), cv2.IMREAD_COLOR)
        if value is None:
            raise ValueError('missing/undecodable RGB image')
        return int(row['rgb_stamp_ns']), value[..., ::-1].copy()

    def depth(self, index):
        row = self.frames[index]
        with np.load(self._allowed(row['depth_path']), allow_pickle=False) as archive:
            value = archive['depth_m'].copy()
        if value.ndim != 2 or value.dtype.kind != 'f' or np.isinf(value).any():
            raise ValueError('invalid depth representation')
        return int(row['depth_stamp_ns']), value

    def known_geometry(self):
        calibration = yaml.safe_load(self._allowed('calibration.yaml').read_text())
        time = yaml.safe_load(self._allowed('time_model.yaml').read_text())
        # Both sealed schemas express depth acquisition relative to RGB.
        # Normalize metadata only. Individual timestamps come from frames.csv.
        offset = time.get('rgb_depth_offset_ns', time.get('depth_relative_to_rgb_ns'))
        holdout_offset = time.get('depth_relative_to_rgb_ns', offset)
        if type(offset) is not int or type(holdout_offset) is not int:
            raise ValueError('RGB/depth offset must be an integer in time_model.yaml')
        if offset != holdout_offset:
            raise ValueError('conflicting RGB/depth offsets in time_model.yaml')
        time['rgb_depth_offset_ns'] = offset
        # Do not forward provenance/validation paths or scene metadata.
        camera_keys = ('width', 'height', 'fx', 'fy', 'cx', 'cy', 'distortion_model',
                       'd', 'depth_unit', 'depth_definition', 'rectified')
        tree_keys = ('parent', 'child', 'translation', 'quaternion_xyzw')
        time_keys = ('epoch_ns', 'rgb_depth_offset_ns', 'lidar_scan_duration_ns',
                     'point_time', 'cloud_stamp', 'use_sim_time')
        return {'config_version': calibration['config_version'],
                'camera': {k: calibration['camera'][k] for k in camera_keys},
                'frame_tree': [{k: t[k] for k in tree_keys} for t in calibration['frame_tree']],
                'time_model': {k: time[k] for k in time_keys}}

