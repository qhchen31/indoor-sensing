"""Offline serialization of a real, source-sealed initial pose, never an estimator."""
import csv
import hashlib
import json
import math
from .config import sha256,contained
from .wire import codec,read_events

PB='trajectory_bootstrap.pb'
META='trajectory_bootstrap.json'
ROLES={'estimate':'computed_initial_imu_state','reference':'labeled_reference_initial_pose'}


def pose_values(message):
    p=message.pose.position;q=message.pose.orientation
    return [p.x,p.y,p.z,q.x,q.y,q.z,q.w]


def same_pose(a,b):
    return (max(abs(x-y) for x,y in zip(a[:3],b[:3]))<=1e-9 and
            min(max(abs(x-y) for x,y in zip(a[3:],b[3:])),
                max(abs(x+y) for x,y in zip(a[3:],b[3:])))<=1e-9)


def fusion_poses(public_poses,support):
    """Serialize load()-validated support before public P08; motion stays in C++."""
    poses=list(public_poses)
    if support is None:return poses
    message,_=support
    if (not poses or not message.tracking_valid or
            not 0<=message.header.stamp_ns<int(poses[0]['stamp_ns'])):
        raise ValueError('initial fusion support must precede actual public P08')
    initial=dict(zip(('tx','ty','tz','qx','qy','qz','qw'),pose_values(message)))
    initial.update(stamp_ns=message.header.stamp_ns,tracking_valid=True)
    return [initial,*poses]


def write(root,output,first,stamp,pose,track,proof):
    m=codec(root).Registry(root/'schema/indoor.desc').new('motion.Odometry')
    # MCAP events and this helper use separate dynamic descriptor registries.
    # Preserve the source wire values without requiring Python class identity.
    m.ParseFromString(first.payload)
    if not m.tracking_valid or not 0<=stamp<m.header.stamp_ns:raise ValueError('invalid initial support window')
    if len(pose)!=7 or not all(math.isfinite(x) for x in pose):raise ValueError('nonfinite initial support')
    if abs(sum(x*x for x in pose[3:])-1)>1e-3:raise ValueError('invalid initial support quaternion')
    m.header.stamp_ns=stamp
    for axis,value in zip(('x','y','z'),pose[:3]):setattr(m.pose.position,axis,value)
    for axis,value in zip(('x','y','z','w'),pose[3:]):setattr(m.pose.orientation,axis,value)
    for field in ('linear_velocity','angular_velocity','pose_covariance','twist_covariance'):m.ClearField(field)
    m.pose_covariance_known=m.twist_covariance_known=False
    payload=codec(root).encode(m,config_version=m.header.config_version).payload
    (output/PB).write_bytes(payload)
    value=dict(format_version=1,role=ROLES[track],track=track,pose_only=True,
        stamp_ns=stamp,first_scan_end_ns=first.message.header.stamp_ns,
        config_version=m.header.config_version,sequence_id=m.header.sequence_id,
        payload_sha256=hashlib.sha256(payload).hexdigest(),source_proof={**proof,'source_run':output.name},
        public_p08_key=list(first.key),public_p08_payload_sha256=hashlib.sha256(first.payload).hexdigest(),
        public_p08_pose=pose_values(first.message),
        semantics='One actual first scan-start pose in the public P08 odom gauge; no twist, extra public P08, endpoint prior or tail extrapolation.')
    (output/META).write_text(json.dumps(value,indent=2)+'\n')
    return dict(payload_sha256=sha256(output/PB),metadata_sha256=sha256(output/META),role=value['role'])


def estimate(root,output,topics,scans):
    if not scans or not scans[0]['valid']:return None
    first=next(e for e in read_events(output/'outputs.mcap',root,topics) if topics[e.topic]['id']=='odom')
    start=scans[0]['scan_start_ns'];end=scans[0]['scan_end_ns'];initial=last=None
    with (output/'trajectory_continuous.csv').open() as stream:
        for index,row in enumerate(csv.DictReader(stream)):
            time=int(row['stamp_ns'])
            if time>end:break
            if time in (start,end):
                if row['tracking_valid'] not in ('1','true','True'):raise ValueError('invalid computed initial support state')
                pose=[float(row[k]) for k in ('tx','ty','tz','qx','qy','qz','qw')]
                if time==start:initial=(index,pose)
                if time==end:last=pose
    if initial is None or last is None or first.message.header.stamp_ns!=end or not same_pose(last,pose_values(first.message)):
        raise ValueError('computed initial support does not bind first public P08')
    return write(root,output,first,start,initial[1],'estimate',dict(
        kind='isolated_C++_continuous_imu_state',path='trajectory_continuous.csv',
        sha256=sha256(output/'trajectory_continuous.csv'),row_index=initial[0],
        scan_results_sha256=sha256(output/'scan_results.json'),
        worker_isolation_sha256=sha256(output/'worker_isolation.yaml')))


def load(root,source,manifest):
    import yaml
    binding=manifest.get('trajectory_bootstrap')
    if binding is None:
        if (source/PB).exists() or (source/META).exists():raise ValueError('unbound bootstrap artifacts')
        return None
    if (binding.get('payload_sha256')!=sha256(source/PB) or binding.get('metadata_sha256')!=sha256(source/META)):
        raise ValueError('sealed bootstrap identity changed')
    value=json.loads((source/META).read_text())
    if (value.get('format_version')!=1 or value.get('track')!=manifest['track'] or
            value.get('role')!=ROLES.get(manifest['track']) or value.get('role')!=binding.get('role') or
            value.get('pose_only') is not True or value.get('payload_sha256')!=binding['payload_sha256']):
        raise ValueError('invalid initial support role/binding')
    api=codec(root);registry=api.Registry(root/'schema/indoor.desc')
    m=api.decode(api.Envelope('motion.Odometry',(source/PB).read_bytes()),'motion.Odometry',registry,
                 config_version=value['config_version'])
    if not all(math.isfinite(x) for x in pose_values(m)):raise ValueError('nonfinite initial support pose')
    if (m.header.schema_major!=2 or m.header.stamp_ns!=value['stamp_ns'] or m.header.config_version!=value['config_version'] or
            m.header.sequence_id!=value['sequence_id'] or m.header.frame_id!='odom' or m.child_frame_id!='base_link' or
            not m.tracking_valid or m.pose_covariance_known or m.twist_covariance_known or
            not 0<=m.header.stamp_ns<value['first_scan_end_ns']):
        raise ValueError('invalid initial support payload semantics')
    proof=value['source_proof'];origin=contained(root/'offline/runs',proof['source_run'])
    original=yaml.safe_load((origin/'run_manifest.yaml').read_text())
    if (not original.get('completed') or original.get('track')!=manifest['track'] or
            original.get('dataset_id')!=manifest['dataset_id'] or original.get('trajectory_bootstrap')!=binding or
            sha256(origin/PB)!=binding['payload_sha256'] or sha256(origin/META)!=binding['metadata_sha256'] or
            sha256(origin/'outputs.mcap')!=original.get('outputs_sha256')):
        raise ValueError('initial support is not bound to its completed original source')
    from .reference import load_topics
    topics=load_topics(root)
    for spec in yaml.safe_load((root/'config/fusion.yaml').read_text())['topics']:
        topics[spec['name']]=spec
    # The private support must descend through the actual source chain. Dataset
    # and track equality alone cannot establish the frontend's odometry gauge.
    cursor=source.resolve();current=manifest;seen=set()
    while cursor!=origin:
        if cursor in seen or len(seen)>=64 or not current.get('source_run'):
            raise ValueError('initial support origin is outside the source lineage')
        seen.add(cursor)
        parent=contained(root/'offline/runs',current['source_run'])
        parent_manifest=yaml.safe_load((parent/'run_manifest.yaml').read_text())
        if (not parent_manifest.get('completed') or parent_manifest.get('track')!=manifest['track'] or
                parent_manifest.get('dataset_id')!=manifest['dataset_id'] or
                parent_manifest.get('trajectory_bootstrap')!=binding or
                current.get('source_outputs_sha256')!=parent_manifest.get('outputs_sha256') or
                sha256(parent/'outputs.mcap')!=parent_manifest.get('outputs_sha256')):
            raise ValueError('initial support source lineage identity changed')
        cursor,current=parent,parent_manifest
    first=next(e for e in read_events(origin/'outputs.mcap',root,topics) if topics[e.topic]['id']=='odom')
    if (list(first.key)!=value['public_p08_key'] or hashlib.sha256(first.payload).hexdigest()!=value['public_p08_payload_sha256'] or
            not same_pose(pose_values(first.message),value['public_p08_pose']) or
            first.message.header.stamp_ns!=value['first_scan_end_ns'] or
            first.message.header.config_version!=m.header.config_version):
        raise ValueError('initial support public P08 origin/gauge binding changed')
    if source.resolve()!=origin:
        actual=next(e for e in read_events(source/'outputs.mcap',root,topics) if topics[e.topic]['id']=='odom')
        if actual.key!=first.key or actual.payload!=first.payload:
            raise ValueError('initial support differs from downstream actual first public P08')
    if manifest['track']=='estimate':
        if (proof.get('kind')!='isolated_C++_continuous_imu_state' or proof.get('path')!='trajectory_continuous.csv' or
                sha256(origin/'trajectory_continuous.csv')!=proof['sha256'] or
                sha256(origin/'scan_results.json')!=proof['scan_results_sha256'] or
                sha256(origin/'worker_isolation.yaml')!=proof['worker_isolation_sha256']):
            raise ValueError('initial support computed-state provenance changed')
        with (origin/'trajectory_continuous.csv').open() as stream:
            rows=csv.DictReader(stream)
            row=next(row for index,row in enumerate(rows) if index==proof['row_index'])
        if (int(row['stamp_ns'])!=m.header.stamp_ns or row['tracking_valid'] not in ('1','true','True') or
                not same_pose([float(row[k]) for k in ('tx','ty','tz','qx','qy','qz','qw')],pose_values(m))):
            raise ValueError('initial support differs from actual computed state')
        scan=json.loads((origin/'scan_results.json').read_text())[0]
        if (not scan['valid'] or scan['scan_start_ns']!=m.header.stamp_ns or
                scan['scan_end_ns']!=value['first_scan_end_ns']):
            raise ValueError('initial support is not the first valid computed scan-start')
    elif (proof.get('kind')!='explicit_reference_oracle_row' or
          original.get('truth_access')!='allowed_and_labeled' or
          original.get('input_identity',{}).get('ground_truth/trajectory.csv')!=proof['sha256']):
        raise ValueError('reference initial support lacks labeled source provenance')
    return m,value
