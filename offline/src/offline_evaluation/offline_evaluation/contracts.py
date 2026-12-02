"""Test-side evidence validators. These are not an estimator's security sandbox."""
import fnmatch
import hashlib
import struct
from pathlib import Path
import numpy as np
from .geometry import angle_deg, check_transform

IMU_FIELDS = ("stamp_ns", "gyro_x", "gyro_y", "gyro_z", "accel_x", "accel_y", "accel_z")
SCAN_FIELDS = ("xyz", "intensity", "ring", "time_offset_ns", "timestamp_ns")
OBSERVATION_PATHS = ("rgb/*.png", "depth/*.npz", "raw/lidar/*.npz", "raw/imu.csv",
                     "frames.csv", "lidar.csv", "calibration.yaml", "time_model.yaml",
                     "events.csv", "views/clean.json", "views/delivery_perturbation.json", "views/epoch_reset.json")


def sha256_file(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def decode_cdr(data):
    """Independent bounds-checked CDR_LE ProtoEnvelope parser; no generator import."""
    if len(data) < 13 or data[:4] != b"\x00\x01\x00\x00":
        raise ValueError("not CDR_LE envelope")
    n = struct.unpack_from("<I", data, 4)[0]
    if n < 2 or 8+n > len(data) or data[8+n-1] != 0 or b"\0" in data[8:8+n-1]:
        raise ValueError("invalid CDR type string")
    try:
        kind = data[8:8+n-1].decode("utf8")
    except UnicodeDecodeError as exc:
        raise ValueError("invalid type encoding") from exc
    offset = 4 + ((4+n+3)//4)*4
    if offset+4 > len(data):
        raise ValueError("truncated CDR length")
    size = struct.unpack_from("<I", data, offset)[0]
    if not size or offset+4+size != len(data):
        raise ValueError("truncated/extra/empty CDR payload")
    return kind, data[offset+4:]


def observation_path(root, relative):
    root = Path(root).resolve()
    path = (root / relative).resolve()
    if not path.is_relative_to(root):
        raise PermissionError("observation path escapes dataset")
    name = path.relative_to(root).as_posix()
    if not any(fnmatch.fnmatchcase(name, p) for p in OBSERVATION_PATHS):
        raise PermissionError("forbidden estimate input: " + name)
    # fnmatch's * may match slashes: reject nested paths in single-level patterns.
    if not any(fnmatch.fnmatchcase(name, p) and len(Path(name).parts) == len(Path(p).parts)
               for p in OBSERVATION_PATHS):
        raise PermissionError("unexpected nested observation path")
    return path


def select_fields(record, allowed):
    missing = set(allowed) - set(record)
    if missing:
        raise ValueError("missing observation fields: " + str(sorted(missing)))
    return {key: record[key].copy() if isinstance(record[key], np.ndarray) else record[key] for key in allowed}


def initialization_exclusions(scan_end_stamps, imu_stamps, sample_count, stationary_verified):
    stamps = np.asarray(imu_stamps, np.int64)
    if (not stationary_verified or not 1 <= sample_count <= 200 or sample_count > len(stamps)
            or np.any(np.diff(stamps) <= 0)):
        raise ValueError("initialization must be independently verified first <=200 static IMU samples")
    end = stamps[sample_count-1]
    return [int(s) for s in scan_end_stamps if stamps[0] <= s <= end]


def version_barrier(status, tf, grid, cloud, *, expected_session=None,
                    now_stamp_ns=None, freshness_timeout_ns=None):
    """Explicit WAIT is not a pass; each arriving component can be checked again."""
    if expected_session and any(status.get(k)!=v for k,v in expected_session.items()):
        return "WAIT"
    if not status.get("localization_valid"):
        return "INVALID"
    if not status.get("map_to_odom_valid"):
        return "FAIL"
    if any(x is None for x in (tf, grid, cloud)):
        return "WAIT"
    keys = ("run_id", "epoch", "map_id", "revision", "correction_sequence")
    if any(not all(k in x for k in keys) for x in (status, tf, grid, cloud)):
        return "FAIL"
    if not status["map_id"] or status["revision"] <= 0 or status["correction_sequence"] <= 0:
        return "FAIL"
    for component in (tf, grid, cloud):
        if any(component[k] != status[k] for k in keys):
            return "WAIT"
    if tf.get("reference_stamp_ns") != status.get("map_to_odom_reference_stamp_ns"):
        return "WAIT"
    if now_stamp_ns is not None:
        if freshness_timeout_ns is None or freshness_timeout_ns<0:
            raise ValueError("explicit data-time freshness policy required")
        fields=("header_stamp_ns","last_observation_stamp_ns","map_to_odom_reference_stamp_ns")
        if any(k not in status for k in fields):
            return "FAIL"
        header,observed,correction=[status[k] for k in fields]
        if not 0<=observed<=header<=now_stamp_ns or not 0<=correction<=header:
            return "FAIL"
        if max(now_stamp_ns-observed,now_stamp_ns-correction)>freshness_timeout_ns:
            return "STALE"
    return "READY"


def grid_export(expected, restored, expected_origin, restored_origin):
    expected, restored = np.asarray(expected), np.asarray(restored)
    valid = lambda a: np.all(((a >= 0) & (a <= 100)) | (a == 255))
    if (expected.size == 0 or expected.shape != restored.shape or not valid(expected)
            or not valid(restored) or not np.array_equal(expected, restored)):
        return "FAIL"
    try:
        a, b = check_transform(expected_origin), check_transform(restored_origin)
    except ValueError:
        return "FAIL"
    return "PASS" if np.allclose(a, b, atol=1e-9, rtol=0) else "FAIL"


def reproducibility(first, second, thresholds):
    """Inputs contain ordered pose rows, full dispositions/decisions, and grid cells.

    Omit UUID/report-time fields at export. Never omit actual algorithm decisions.
    """
    if (not first["poses"] or not second["poses"] or not first["decisions"]
            or first["decisions"] != second["decisions"] or first["ledger"] != second["ledger"]
            or not first["ledger"] or len(first["poses"]) != len(second["poses"])):
        return "FAIL"
    if not any(r["valid"] for r in first["poses"]):
        return "FAIL"
    for a, b in zip(first["poses"], second["poses"]):
        if (a["stamp_ns"], a["valid"], a["epoch"]) != (b["stamp_ns"], b["valid"], b["epoch"]):
            return "FAIL"
        if not a["valid"]:
            continue
        try:
            error = np.linalg.inv(check_transform(a["T"])) @ check_transform(b["T"])
        except ValueError:
            return "FAIL"
        if (np.linalg.norm(error[:3, 3]) > thresholds["position_difference_max_m"]
                or angle_deg(error[:3, :3]) > thresholds["rotation_difference_max_deg"]):
            return "FAIL"
    a, b = np.asarray(first["grid"]), np.asarray(second["grid"])
    if not a.size or a.shape != b.shape:
        return "FAIL"
    if not np.any((a >= 50) & (a <= 100)) or not np.any((b >= 50) & (b <= 100)):
        return "FAIL"
    classify = lambda g: np.where(g == 255, 2, np.where(g >= 50, 1, 0))
    if not all(np.all(((g >= 0) & (g <= 100)) | (g == 255)) for g in (a, b)):
        return "FAIL"
    return "PASS" if np.mean(classify(a) == classify(b)) >= thresholds["occupancy_class_agreement_min"] else "FAIL"
