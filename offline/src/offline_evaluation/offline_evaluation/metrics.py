"""Fail-closed metrics with explicit denominators; thresholds come from policy YAML."""
from collections import Counter
from math import ceil
import numpy as np
from scipy.spatial import cKDTree
from .geometry import angle_deg, check_transform

STATUSES = {"PASS", "FAIL", "NOT_RUN", "BLOCKED", "NOT_APPLICABLE"}


def aggregate(statuses):
    statuses = list(statuses)
    if not statuses or any(s not in STATUSES for s in statuses):
        raise ValueError("empty or invalid status collection")
    for s in ("FAIL", "BLOCKED", "NOT_RUN"):
        if s in statuses:
            return s
    return "PASS" if "PASS" in statuses else "NOT_APPLICABLE"


def p95(values):
    a = np.asarray(values, float)
    if a.ndim != 1 or not len(a) or not np.isfinite(a).all():
        raise ValueError("P95 requires nonempty finite 1D samples")
    return float(np.sort(a)[ceil(.95 * len(a)) - 1])


def projection_percentile(finite_valid_errors, total, failed, threshold):
    """Rank all frozen IDs; failed projections occupy the +infinity tail.

    No zero-failure requirement is added to a P95 policy. A nonfinite P95 is
    represented as None plus FAIL, keeping JSON finite and the denominator.
    """
    errors=np.asarray(finite_valid_errors,float)
    if (total<0 or failed<0 or failed>total or errors.ndim!=1
            or len(errors)+failed!=total or not np.isfinite(errors).all() or np.any(errors<0)):
        raise ValueError('inconsistent frozen projection denominator')
    if not total:return dict(status='BLOCKED',total=0,evaluated=0,failed=0,p95_px=None,rank=None)
    rank=ceil(.95*total)
    value=float(np.partition(errors,rank-1)[rank-1]) if rank<=len(errors) else None
    return dict(status='PASS' if value is not None and value<=threshold else 'FAIL',
                total=total,evaluated=len(errors),failed=failed,p95_px=value,rank=rank)


def message_sets(expected, actual):
    """Rows: {key: tuple/list, payload_sha256: hex}; counts alone are insufficient."""
    def collect(rows):
        result = {}
        duplicates, changed = [], []
        for row in rows:
            key = tuple(row["key"])
            digest = row["payload_sha256"]
            if key in result:
                duplicates.append(key)
                if result[key] != digest:
                    changed.append(key)
            else:
                result[key] = digest
        return result, duplicates, changed
    e, ed, ec = collect(expected)
    if ed or ec or not e:
        raise ValueError("expected ledger must be nonempty and unique")
    a, dup, conflicts = collect(actual)
    missing, unknown = sorted(e.keys() - a.keys()), sorted(a.keys() - e.keys())
    changed = sorted(k for k in e.keys() & a.keys() if e[k] != a[k])
    return dict(status="FAIL" if missing or unknown or changed or dup else "PASS",
                total=len(e), evaluated=len(e.keys() & a.keys()), missing=missing,
                unknown=unknown, duplicates=dup, changed=changed, conflicts=conflicts)


def trajectory(reference, estimate, thresholds, excluded=(), alignment=None):
    """Pose rows use scan-end stamp_ns, T, valid, epoch; no output interpolation.

    `excluded` is the independently frozen initialization scan timestamp set.
    The caller must prove it lies within the first <=200 IMU samples.
    """
    stamps = [int(r["stamp_ns"]) for r in reference]
    if not stamps or any(b <= a for a, b in zip(stamps, stamps[1:])):
        raise ValueError("nonempty ordered reference required")
    excluded = set(excluded)
    if not excluded <= set(stamps):
        raise ValueError("exclusion outside frozen reference")
    if excluded != set(stamps[:len(excluded)]):
        raise ValueError("initialization exclusions must be a first-scan prefix")
    ref = {r["stamp_ns"]: r for r in reference if r["stamp_ns"] not in excluded}
    est = {}
    for row in estimate:
        if row["stamp_ns"] in est:
            raise ValueError("duplicate estimate stamp")
        est[row["stamp_ns"]] = row
    unknown = sorted(set(est) - set(stamps))
    good, bad = {}, []
    for stamp, r in ref.items():
        check_transform(r["T"])
        e = est.get(stamp)
        try:
            if e is None or not e["valid"]:
                raise ValueError("missing/invalid pose")
            good[stamp] = check_transform(e["T"])
        except (ValueError, KeyError):
            bad.append(stamp)
    counts = dict(total=len(stamps), eligible=len(ref), evaluated=len(good),
                  failed_or_missing=len(bad), failed_stamps=bad, excluded=len(excluded), unknown=unknown)
    coverage = len(good) / len(ref) if ref else None
    result = {"counts": counts, "coverage": coverage,
              "Q01": "PASS" if coverage is not None and coverage >= thresholds["Q01"]["coverage_min"] and not unknown else "FAIL"}
    if not good:
        result.update(Q02="FAIL", Q03="BLOCKED", ape=None, rpe=None, alignment=None)
        return result
    # Initialization exclusion affects error denominators, never creates a new
    # gauge. If a valid initialization pose was published, use that first pose.
    first_reference,first_estimate=None,None
    for r in reference:
        e=est.get(r["stamp_ns"])
        try:
            if e is not None and e["valid"]:
                first_reference=check_transform(r["T"])
                first_estimate=check_transform(e["T"])
                break
        except (ValueError,KeyError):
            continue
    alignment = check_transform(alignment) if alignment is not None else first_reference @ np.linalg.inv(first_estimate)
    aligned = {s: alignment @ t for s, t in good.items()}
    errors = [np.linalg.inv(ref[s]["T"]) @ aligned[s] for s in good]
    pos = [np.linalg.norm(t[:3, 3]) for t in errors]
    rot = [angle_deg(t[:3, :3]) for t in errors]
    ape = dict(rmse_m=float(np.sqrt(np.mean(np.square(pos)))), p95_m=p95(pos), rotation_p95_deg=p95(rot))
    q2 = thresholds["Q02"]
    result.update(ape=ape, alignment=alignment.tolist(), Q02="PASS" if not bad and not unknown
                  and ape["rmse_m"] <= q2["ape_rmse_max_m"] and ape["p95_m"] <= q2["ape_p95_max_m"]
                  and ape["rotation_p95_deg"] <= q2["rotation_p95_max_deg"] else "FAIL")
    eligible = list(ref)
    xyz = np.array([ref[s]["T"][:3, 3] for s in eligible])
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xyz, axis=0), axis=1))]
    trans, rotations, missing, pairs = [], [], 0, 0
    for i, a in enumerate(eligible):
        j = int(np.searchsorted(arc, arc[i] + thresholds["Q03"]["distance_interval_m"], side="left"))
        if j >= len(eligible):
            continue
        b = eligible[j]
        pairs += 1
        interval = eligible[i:j+1]
        if (any(s not in aligned for s in interval)
                or len({est[s].get("epoch", 0) for s in interval}) != 1
                or len({ref[s].get("epoch", 0) for s in interval}) != 1):
            missing += 1
            continue
        truth_delta = np.linalg.inv(ref[a]["T"]) @ ref[b]["T"]
        estimate_delta = np.linalg.inv(aligned[a]) @ aligned[b]
        error = np.linalg.inv(truth_delta) @ estimate_delta
        trans.append(np.linalg.norm(error[:3, 3]))
        rotations.append(angle_deg(error[:3, :3]))
    q3 = thresholds["Q03"]
    rpe = dict(total_pairs=pairs, evaluated=len(trans), missing_pairs=missing,
               translation_p95_m=p95(trans) if trans else None,
               rotation_p95_deg=p95(rotations) if rotations else None)
    result.update(rpe=rpe, Q03="BLOCKED" if not pairs else "PASS" if trans and not missing
                  and rpe["translation_p95_m"] <= q3["translation_p95_max_m"]
                  and rpe["rotation_p95_deg"] <= q3["rotation_p95_max_deg"] else "FAIL")
    return result


def point_errors(expected, actual, tolerance):
    """Both mappings indexed by immutable (scan_id, raw_point_index) or frozen pixel ID."""
    if not expected:
        return dict(status="BLOCKED", total=0, evaluated=0, missing=0, p95=None)
    errors, missing, invalid = [], 0, 0
    for key, truth in expected.items():
        truth = np.asarray(truth, float)
        if not np.isfinite(truth).all():
            raise ValueError("invalid evaluator truth")
        value = actual.get(key)
        if value is None:
            missing += 1
        else:
            value = np.asarray(value, float)
            if value.shape != truth.shape or not np.isfinite(value).all():
                invalid += 1
            else:
                errors.append(float(np.linalg.norm(value-truth)))
    unknown = len(set(actual)-set(expected))
    value = p95(errors) if errors else None
    return dict(status="PASS" if value is not None and value <= tolerance and not (missing or invalid or unknown) else "FAIL",
                total=len(expected), evaluated=len(errors), missing=missing, invalid=invalid,
                unknown=unknown, p95=value)


def depth_agreement(frozen_projected_z, observed_depth, thresholds):
    """C05 on independently frozen static-visible IDs; never filter by residual."""
    if not frozen_projected_z:
        return dict(status="BLOCKED",total=0,evaluated=0,missing=0,agreement=None)
    agreeing,missing,invalid=0,0,0
    for key,z in frozen_projected_z.items():
        if not np.isfinite(z) or z<=0:
            raise ValueError("invalid frozen optical-z depth")
        value=observed_depth.get(key)
        if value is None:
            missing+=1
        elif not np.isfinite(value) or value<=0:
            invalid+=1
        elif abs(value-z)<=thresholds["depth_residual_tolerance_m"]+1e-12:
            agreeing+=1
    ratio=agreeing/len(frozen_projected_z)
    return dict(status="PASS" if ratio>=thresholds["agreement_min"] else "FAIL",total=len(frozen_projected_z),
        evaluated=len(frozen_projected_z)-missing-invalid,missing=missing,invalid=invalid,
        agreeing=agreeing,agreement=ratio)


def voxelize(points, size=.05):
    points = np.asarray(points, float)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all() or size <= 0:
        raise ValueError("invalid voxel input")
    return np.unique(np.floor(points / size).astype(np.int64), axis=0)


def surface_map(estimated, static_surface, observed_surface, thresholds):
    """All arrays are in the same frozen world grid after the ONE trajectory gauge.

    Independent ray visibility builds observed_surface, never estimated-map masks.
    Map point density is removed by voxelization on both sides.
    """
    est, full, obs = [voxelize(p) for p in (estimated, static_surface, observed_surface)]
    counts = dict(estimated_voxels=len(est), static_voxels=len(full), observed_voxels=len(obs))
    if not len(full) or not len(obs):
        return dict(status="BLOCKED", precision=None, completeness=None, counts=counts)
    if not len(est):
        return dict(status="FAIL", precision=0., completeness=0., counts=counts)
    ec, fc, oc = [(a + .5) * .05 for a in (est, full, obs)]
    tolerance = thresholds["surface_tolerance_m"]
    precision = float(np.mean(cKDTree(fc).query(ec)[0] <= tolerance + 1e-12))
    completeness = float(np.mean(cKDTree(ec).query(oc)[0] <= tolerance + 1e-12))
    return dict(status="PASS" if precision >= thresholds["precision_min"] and completeness >= thresholds["observed_completeness_min"] else "FAIL",
                precision=precision, completeness=completeness, counts=counts)


def loops(labels, events):
    """Every accepted unordered keyframe pair must have an independent label.

    Unlabelled accepts block the verdict until independently adjudicated; they
    never silently disappear from the precision denominator.
    """
    key = lambda r: tuple(sorted((r["query_keyframe"], r["reference_keyframe"])))
    lookup = {}
    for label in labels:
        k = key(label)
        if k in lookup:
            raise ValueError("duplicate candidate label")
        lookup[k] = label
    positives = [r for r in labels if r["classification"] == "positive"]
    accepted = [r for r in events if r["accepted"]]
    correct, wrong, unlabelled, detected = 0, [], [], set()
    ambiguous,invalid_claims=[],[]
    for event in accepted:
        label = lookup.get(key(event))
        if label is None:
            unlabelled.append(event)
        elif event.get("source")!="backend":
            wrong.append(event)
        elif label["classification"] == "positive":
            correct += 1
            detected.add(label["episode_id"])
        elif label["classification"] == "ambiguous":
            # SOP explicitly excludes ambiguous/local/stationary pairs from
            # precision. Their acceptance as generic constraints is not itself
            # proof of a wrong-place closure, and never qualifies as nonlocal.
            ambiguous.append(event)
            if event.get("claimed_nonlocal",False): invalid_claims.append(event)
        else:
            wrong.append(event)
    episodes = {r["episode_id"] for r in positives}
    status = "FAIL" if wrong or invalid_claims else "BLOCKED" if unlabelled or not positives else "PASS" if correct else "FAIL"
    return dict(status=status, positive_pairs=len(positives), accepted_total=len(accepted),
                correct=correct, wrong=len(wrong), unlabelled=len(unlabelled),
                ambiguous_excluded=len(ambiguous),invalid_nonlocal_claims=len(invalid_claims),
                precision_denominator=correct+len(wrong),
                episodes={e: e in detected for e in sorted(episodes)})


def optimization(before, after, thresholds):
    """Caller supplies metrics evaluated with the SAME frozen gauge and samples."""
    fields = ("ape_rmse_m", "precision", "completeness")
    identity=before.get("comparison_identity")
    if not identity or identity!=after.get("comparison_identity"):
        return {"status":"BLOCKED","reason":"same frozen gauge, samples and visibility identity required"}
    values = [r.get(k) for r in (before, after) for k in fields]
    if any(v is None or not np.isfinite(v) for v in values):
        return {"status": "BLOCKED"}
    ok = (after["ape_rmse_m"] <= before["ape_rmse_m"] + thresholds["ape_rmse_degradation_max_m"]
          and all(after[k] >= before[k] - thresholds["precision_and_completeness_degradation_max_ratio"] for k in fields[1:]))
    return {"status": "PASS" if ok else "FAIL"}


def drift_improvement(before_rmse, after_rmse, minimum=.2):
    if not np.isfinite([before_rmse, after_rmse]).all() or min(before_rmse, after_rmse) < 0:
        return {"status": "FAIL", "improvement": None}
    if before_rmse == 0:
        return {"status": "BLOCKED", "improvement": None}
    improvement = 1 - after_rmse / before_rmse
    return {"status": "PASS" if improvement >= minimum - 1e-12 else "FAIL", "improvement": improvement}


def pollution(baseline_voxels, suppressed_voxels, visible_volume_voxels,
              baseline_completeness, suppressed_completeness, thresholds):
    """Counts must already exclude points within 5cm of ANY true static surface."""
    if (visible_volume_voxels <= 0 or not 0 <= suppressed_voxels <= visible_volume_voxels
            or not 0 <= baseline_voxels <= visible_volume_voxels
            or not np.isfinite([baseline_completeness, suppressed_completeness]).all()
            or not 0 <= baseline_completeness <= 1 or not 0 <= suppressed_completeness <= 1):
        raise ValueError("invalid pollution denominator")
    reduction = 1 - suppressed_voxels / baseline_voxels if baseline_voxels else None
    completeness_ok = suppressed_completeness >= baseline_completeness - thresholds["static_completeness_degradation_max_ratio"] - 1e-12
    improvement = "NOT_APPLICABLE" if reduction is None else "PASS" if reduction >= thresholds["pollution_relative_reduction_min"] else "FAIL"
    return dict(status=aggregate([improvement, "PASS" if completeness_ok else "FAIL"]),
                improvement_status=improvement, relative_reduction=reduction,
                baseline_pollution=baseline_voxels/visible_volume_voxels,
                suppressed_pollution=suppressed_voxels/visible_volume_voxels)
