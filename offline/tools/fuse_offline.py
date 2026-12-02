#!/usr/bin/env python3
"""Offline packaging around the shared C++ fusion core; no Python fusion math."""
import argparse
from collections import Counter
import csv
from hashlib import sha256 as sha256_bytes
import json
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'offline/src/offline_inputs'))
from offline_inputs.config import contained,sha256,write_yaml
from offline_inputs.observations import ObservationReader
from offline_inputs.reference import load_topics
from offline_inputs.wire import Event,Recording,cdr_encode,codec,read_events
from estimate_offline import exact,unpack
from fusion_source import SourceInputs
from offline_inputs.artifacts import close_worker, completed_archive, finalize_manifest
from offline_inputs.bootstrap import load as load_initial_support,fusion_poses,same_pose,PB as BOOTSTRAP_PB,META as BOOTSTRAP_META

REFERENCE_POSE_FILE = 'ground_truth/trajectory.csv'
POSE_FIELDS = ('tx', 'ty', 'tz', 'qx', 'qy', 'qz', 'qw')


def command(root):
    binary=root/'offline/install/offline_perception/lib/offline_perception/fusion_worker'
    if not binary.is_file(): raise RuntimeError('C++ fusion core not installed; build offline overlay')
    value=['bwrap','--unshare-all','--die-with-parent','--new-session','--ro-bind','/usr','/usr',
           '--ro-bind','/lib','/lib','--ro-bind','/lib64','/lib64','--dir','/etc',
           '--ro-bind','/etc/ld.so.cache','/etc/ld.so.cache','--proc','/proc','--dev','/dev',
           '--tmpfs','/tmp','--dir','/core','--ro-bind',str(binary),'/core/fusion_worker','--chdir','/core']
    return value+['/core/fusion_worker']


def initialize(child,geometry,parameters,poses):
    config=json.dumps({'frame_tree':geometry['frame_tree'],**parameters}).encode()
    child.stdin.write(struct.pack('<II',0x31554649,len(config))+config+struct.pack('<I',len(poses)))
    for row in poses:
        valid=str(row['tracking_valid']).lower() in ('1','true')
        transform=np.eye(4,dtype='<f8')
        if valid:
            transform[:3,:3]=Rotation.from_quat([float(row[k]) for k in ('qx','qy','qz','qw')]).as_matrix()
            transform[:3,3]=[float(row[k]) for k in ('tx','ty','tz')]
        child.stdin.write(struct.pack('<qB',int(row['stamp_ns']),valid)+transform.tobytes())
    if unpack(child.stdout,'<I')[0]!=0x314b4f49: raise RuntimeError('invalid fusion initialization response')


def reference_pose_knots(dataset, source_manifest, poses):
    """Read sealed reference pose knots in the actual source's odometry gauge."""
    identity = source_manifest.get('input_identity', {})
    if (source_manifest['track'] != 'reference' or source_manifest.get('truth_access') != 'allowed_and_labeled'
            or source_manifest.get('artifact_scope') != 'reference_input_republication_not_fusion_or_mapping'
            or source_manifest['dataset_id'] != dataset.name):
        raise ValueError('dense pose support requires a labeled reference source')
    data = contained(dataset, REFERENCE_POSE_FILE).read_bytes()
    digest = sha256_bytes(data).hexdigest()
    if digest != identity.get(REFERENCE_POSE_FILE):
        raise ValueError('reference pose knots changed since the source run')

    start, end = int(poses[0]['stamp_ns']), int(poses[-1]['stamp_ns'])
    knots = {}
    previous = None
    max_gap = 0
    for row in csv.DictReader(data.decode().splitlines()):
        stamp = int(row['stamp_ns'])
        if not start <= stamp <= end:
            continue
        values = [float(row[field]) for field in ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')]
        if not np.isfinite(values).all() or abs(sum(q*q for q in values[3:]) - 1) > 1e-6:
            raise ValueError('invalid reference pose knot')
        if previous is not None:
            gap = stamp - previous
            if not 0 < gap <= 5_000_000:
                raise ValueError('reference pose knots must cover the source at 200 Hz or denser')
            max_gap = max(max_gap, gap)
        knots[stamp] = values
        previous = stamp
    previous = start - 1
    for pose in poses:
        stamp = int(pose['stamp_ns'])
        values = [float(pose[field]) for field in POSE_FIELDS]
        if (str(pose['tracking_valid']).lower() not in ('1', 'true') or stamp not in knots
                or stamp <= previous or not np.isfinite(values).all() or not same_pose(knots[stamp], values)):
            raise ValueError('reference pose knots disagree with actual source P08 or initial support')
        previous = stamp
    rows = [dict(zip(POSE_FIELDS, values), stamp_ns=stamp, tracking_valid=True)
            for stamp, values in knots.items()]
    return rows, dict(path=REFERENCE_POSE_FILE, sha256=digest, start_ns=start, end_ns=end,
                      maximum_gap_ns=max_gap, knot_count=len(rows))


def fusion_pose_inputs(dataset, source_manifest, geometry, public_poses, support):
    poses = fusion_poses(public_poses, support)
    if source_manifest['track'] == 'reference' and geometry['time_model']['rgb_depth_offset_ns'] != 0:
        if support is None:
            raise ValueError('asynchronous reference fusion requires actual initial support')
        rows, binding = reference_pose_knots(dataset, source_manifest, poses)
        return rows, dict(pose_input_authority='sealed reference pose knots bound to actual P08 and initial support',
                          reference_fusion_trajectory=binding)
    return poses, dict(pose_input_authority=(
        'actual source P08 plus sealed actual initial support; CSV is export-only'
        if support is not None else 'actual source P08 only; CSV is export-only'))


def fuse(child,event,reader,geometry,parameters):
    msg=event.message
    if msg.point_step!=24 or msg.height!=1 or not msg.deskewed or not msg.tracking_valid:
        raise ValueError('fusion requires valid scan-end processed_lidar')
    seq=msg.header.sequence_id
    if seq>0xffffffff: raise ValueError('offline private worker sequence bound')
    child.stdin.write(struct.pack('<BIqI',ord('S'),seq,msg.scan_end_ns,msg.width)+msg.data)
    end=msg.scan_end_ns
    best=min(reader.frames,key=lambda i:(max(abs(int(reader.frames[i]['rgb_stamp_ns'])-end),
                     abs(int(reader.frames[i]['depth_stamp_ns'])-end)),i),default=None)
    row=reader.frames[best] if best is not None else None
    delta=max(abs(int(row['rgb_stamp_ns'])-end),abs(int(row['depth_stamp_ns'])-end)) if row else float('inf')
    camera_id,rgb_stamp,depth_stamp=0,0,0
    camera_error=''
    available=delta<=parameters['maximum_pair_delta_ns']
    if available:
        try:
            rgb_stamp,rgb=reader.rgb(best);depth_stamp,depth=reader.depth(best)
            camera=geometry['camera']
            if (rgb.shape!=(camera['height'],camera['width'],3) or
                    depth.shape!=(camera['height'],camera['width']) or not camera['rectified']):
                raise ValueError('camera geometry does not match rectified observation')
            camera_id=best+1
        except (OSError,ValueError,KeyError) as error:
            camera_error=f'camera observation: {error}'
            available=False
    child.stdin.write(struct.pack('<B',available))
    if available:
        child.stdin.write(struct.pack('<qqII4d',rgb_stamp,depth_stamp,camera['width'],camera['height'],
                                     *[camera[k] for k in ('fx','fy','cx','cy')]))
        child.stdin.write(rgb.tobytes());child.stdin.write(np.asarray(depth,dtype='<f4').tobytes())
    tag,returned_seq,paired,tf_valid,colored=unpack(child.stdout,'<BIBBI')
    if tag!=ord('R') or returned_seq!=seq: raise RuntimeError('fusion identity mismatch')
    size,=unpack(child.stdout,'<I')
    if size>1048576: raise RuntimeError('oversize fusion diagnostic')
    reason=exact(child.stdout,size).decode()
    n,=unpack(child.stdout,'<I')
    if n!=msg.width: raise RuntimeError('C++ fusion lost geometry')
    data=exact(child.stdout,n*32)
    if np.frombuffer(data,np.uint8).reshape(n,32)[:,:24].tobytes()!=msg.data:
        raise RuntimeError('C++ fusion changed inherited geometry/metadata')
    uv=np.frombuffer(exact(child.stdout,n*16),dtype='<f8').reshape(n,2).copy()
    return dict(data=data,uv=uv,paired=bool(paired),tf_valid=bool(tf_valid),colored_points=colored,
                camera_id=camera_id if available else 0,rgb_stamp=rgb_stamp if available else 0,
                depth_stamp=depth_stamp if available else 0,
                delta_ms=delta*1e-6 if available else float('nan'),reason=camera_error or reason)


def run(args):
    source=contained(ROOT/'offline/runs',args.source_run)
    source_manifest=completed_archive(source)
    source_scopes = {
        'estimate': 'frontend_observations_and_estimated_motion_not_mapping',
        'reference': 'reference_input_republication_not_fusion_or_mapping',
    }
    if source_manifest.get('artifact_scope') != source_scopes[source_manifest['track']]:
        raise ValueError('fusion needs a completed frontend source run')
    if re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}',args.run_id) is None:
        raise ValueError('invalid run ID')
    output=ROOT/'offline/runs'/args.run_id
    output.mkdir(parents=True,exist_ok=False)
    dataset=contained(ROOT/'datasets',source_manifest['dataset_id'])
    parameters_path=ROOT/'offline/src/offline_perception/fusion.yaml'
    parameters=yaml.safe_load(parameters_path.read_text())
    manifest={**{k:v for k,v in source_manifest.items() if k in ('dataset_id','track','epoch','truth_access','parameters_sha256','test_role','fault_view_sha256','fault_view')},
              'format_version':1,'run_id':args.run_id,'status':'RUNNING','completed':False,
              'artifact_scope':'shared_Cpp_fusion_no_mapping','source_run':str(source.relative_to(ROOT/'offline/runs')),
              'source_outputs_sha256':source_manifest['outputs_sha256'],'fusion_parameters_sha256':sha256(parameters_path),
              'core_language':'C++17','offline_packaging_language':'Python','independent_verdict':'NOT_RUN',
              'hardware_acceptance':'NOT_EVALUATED','ros_domain_id':None}
    write_yaml(output/'run_manifest.yaml',manifest)
    write_yaml(output/'effective_profile.yaml',parameters)
    (output/'projection').mkdir();(output/'point_sources').mkdir()
    shutil.copyfile(source/'trajectory_frontend.csv',output/'trajectory_frontend.csv')
    if (source/'trajectory_continuous.csv').exists():
        shutil.copyfile(source/'trajectory_continuous.csv',output/'trajectory_continuous.csv')
    api=codec(ROOT);registry=api.Registry(ROOT/'schema/indoor.desc')
    topics=load_topics(ROOT)
    for topic in yaml.safe_load((ROOT/'config/fusion.yaml').read_text())['topics']:
        topics[topic['name']]=topic
    by_id={v['id']:k for k,v in topics.items()}
    child=recording=None
    counts=Counter();attempts=[]
    try:
        with (
            (output/'observation_access.jsonl').open('x') as access,
            (output/'fusion_worker.log').open('xb') as log,
            (output/'input_ledger.jsonl').open('x') as ledger,
        ):
            support=load_initial_support(ROOT,source,source_manifest)
            if support is not None:
                for name in (BOOTSTRAP_PB,BOOTSTRAP_META):shutil.copyfile(source/name,output/name)
                manifest['trajectory_bootstrap']=source_manifest['trajectory_bootstrap']
            reader=ObservationReader(dataset,access);geometry=reader.known_geometry()
            inputs=SourceInputs(source,ROOT,topics,reader,geometry)
            poses, pose_provenance = fusion_pose_inputs(dataset, source_manifest, geometry, inputs.poses, support)
            manifest['camera_input_authority']='actual source MCAP only; no raw image fallback'
            manifest.update(pose_provenance)
            argv=command(ROOT)
            write_yaml(output/'worker_isolation.yaml',{'command':argv,'repository_mounted':False,
                'dataset_mounted':False,'worker_sha256':sha256(ROOT/'offline/install/offline_perception/lib/offline_perception/fusion_worker')})
            child=subprocess.Popen(argv,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,bufsize=0,
                close_fds=True,env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8','HOME':'/tmp','OMP_NUM_THREADS':'1'})
            initialize(child,geometry,parameters,poses)
            recording=Recording(output/'outputs.mcap',ROOT,topics)
            def record(event,disposition):
                recording.write(event);ledger.write(json.dumps(event.ledger(disposition))+'\n');counts[event.topic]+=1
            for event in read_events(source/'outputs.mcap',ROOT,topics):
                record(event,'reused_input')
                if event.topic!=by_id['lidar_points'] or not event.message.tracking_valid: continue
                msg=event.message;value=fuse(child,event,inputs,geometry,parameters)
                seq=len(attempts)+1
                colored=registry.new('lidar.PointCloud');colored.ParseFromString(event.payload)
                colored.header.sequence_id=seq;colored.point_step=32;colored.row_step=32*msg.width
                colored.layout_id='fused_lidar';colored.data=value['data']
                colored.fields.add(name='rgba',offset=24,datatype=6,count=1)
                colored.fields.add(name='color_valid',offset=28,datatype=2,count=1)
                metadata=registry.new('fusion.FrameMetadata');metadata.header.CopyFrom(colored.header)
                metadata.lidar_capture_id=msg.header.sequence_id;metadata.camera_capture_id=value['camera_id']
                metadata.rgb_stamp_ns=value['rgb_stamp'];metadata.depth_stamp_ns=value['depth_stamp']
                metadata.paired=value['paired'];metadata.tf_valid=value['tf_valid']
                metadata.pair_delta_ms=value['delta_ms'];metadata.latency_ms=float('nan')
                metadata.colored_points=value['colored_points'];metadata.total_points=msg.width
                metadata.failure_reason=value['reason'][:512]
                for key,message in (('fused_points',colored),('fusion_meta',metadata)):
                    envelope=api.encode(message)
                    record(Event(by_id[key],message,envelope.payload,cdr_encode(envelope.proto_type,envelope.payload)),'computed')
                source_index=source/'point_sources'/f'{msg.header.sequence_id:06d}.npz'
                shutil.copyfile(source_index,output/'point_sources'/source_index.name)
                np.savez_compressed(output/'projection'/source_index.name,uv=value['uv'],
                                    paired=value['paired'],tf_valid=value['tf_valid'])
                attempts.append({k:v for k,v in value.items() if k not in ('data','uv')})
            child.stdin.write(b'E');child.stdin.close()
            if child.wait(timeout=30)!=0: raise RuntimeError('C++ fusion worker failed')
            recording.close();recording=None
        (output/'fusion_attempts.json').write_text(json.dumps(attempts,indent=2)+'\n')
        manifest.update(status='READY_FOR_TEST',completed=True,message_counts=dict(counts),
            fusion_attempts=len(attempts),paired_attempts=sum(r['paired'] for r in attempts),
            tf_valid_attempts=sum(r['tf_valid'] for r in attempts),colored_points=sum(r['colored_points'] for r in attempts),
            fusion_attempts_sha256=sha256(output/'fusion_attempts.json'),
            outputs_sha256=sha256(output/'outputs.mcap'))
    except Exception as error:
        manifest.update(status='FAIL', completed=False, error=f'{type(error).__name__}: {error}')
        raise
    except KeyboardInterrupt:
        manifest.update(status='FAIL', completed=False, interrupted=True, error='KeyboardInterrupt')
        raise
    finally:
        if child:
            close_worker(child)
        if recording:
            recording.close()
        manifest['effective_profile_sha256'] = sha256(output / 'effective_profile.yaml')
        finalize_manifest(output, manifest)
    print(json.dumps({'status': manifest['status'], 'run': str(output), 'fusion_attempts': manifest['fusion_attempts']}))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-run',required=True,help='existing complete run name under offline/runs')
    parser.add_argument('--run-id',required=True)
    run(parser.parse_args())


if __name__=='__main__':main()
