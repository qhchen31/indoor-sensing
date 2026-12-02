#!/usr/bin/env python3
"""Offline process orchestration; RTAB-Map and the business exporter are C++."""
import argparse
from collections import Counter
import itertools
import json
import os
from pathlib import Path
import re
import signal
import shutil
import subprocess
import sys
import time
import uuid

import yaml
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'offline/src/offline_inputs'))
from offline_inputs.config import contained,sha256,write_yaml
from offline_inputs.reference import load_topics
from offline_inputs.ros_adapter import ReferencePublisher
from offline_inputs.wire import read_events
from offline_inputs.wire import codec
from google.protobuf.message import DecodeError
from offline_inputs.artifacts import completed_archive, finalize_manifest
from backend_replay import AcquisitionReplay
from offline_inputs.bootstrap import load as load_initial_support,PB as BOOTSTRAP_PB,META as BOOTSTRAP_META


def run(args):
    source=contained(ROOT/'offline/runs',args.source_run)
    parent=completed_archive(source)
    if parent.get('artifact_scope') != 'shared_Cpp_fusion_no_mapping':
        raise ValueError('backend needs a complete fusion run')
    if args.persistence_filter and not args.cpp_native_adapter:
        raise ValueError('private persistence geometry requires the C++ native adapter')
    attempts=source/'fusion_attempts.json'
    if (not attempts.is_file() or ('fusion_attempts_sha256' in parent
            and sha256(attempts) != parent['fusion_attempts_sha256'])):
        raise ValueError('shared fusion stage artifact absent or changed')
    initial_support=load_initial_support(ROOT,source,parent) if args.cpp_native_adapter else None
    if re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,127}',args.run_id) is None or not 1<=args.ros_domain_id<=232:
        raise ValueError('invalid run ID or isolated ROS domain')
    output=ROOT/'offline/runs'/args.run_id;output.mkdir(parents=True,exist_ok=False);(output/'backend').mkdir()
    if initial_support:
        for name in (BOOTSTRAP_PB,BOOTSTRAP_META):shutil.copyfile(source/name,output/'backend'/name)
    profile=ROOT/'offline/src/offline_mapping/backend.yaml'
    xml=ROOT/'offline/profiles/fastdds_offline.xml'
    exporter_binary=ROOT/'offline/install/offline_mapping/lib/offline_mapping/backend_export'
    backend_binary=ROOT/'offline/install/offline_mapping/lib/offline_mapping/backend_main'
    runtime_profile=output/'backend/rtabmap-parameters.yaml'
    shutil.copyfile(profile,runtime_profile)
    if not args.cpp_native_adapter:
        legacy=yaml.safe_load(runtime_profile.read_text())
        legacy['/adapter/rtabmap/rtabmap']['ros__parameters'].update(
            subscribe_depth=True,subscribe_rgb=True,subscribe_rgbd=False,approx_sync=True)
        write_yaml(runtime_profile,legacy)
    adapter_policy=None;runtime_adapter_profile=output/'backend/native-adapter-parameters.yaml'
    if args.cpp_native_adapter:
        adapter_policy=yaml.safe_load((ROOT/'offline/src/offline_mapping/native_adapter.yaml').read_text())
        adapter_policy['offline_native_adapter']['ros__parameters']['persistence_enabled']=args.persistence_filter
        adapter_policy['offline_native_adapter']['ros__parameters']['acquisition_enabled']=True
        write_yaml(runtime_adapter_profile,adapter_policy)
    runtime_xml=output/'backend/fastdds.xml'
    shutil.copyfile(xml,runtime_xml)
    os.environ.update(ROS_DOMAIN_ID=str(args.ros_domain_id),ROS_LOCALHOST_ONLY='0',
        RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
        FASTRTPS_DEFAULT_PROFILES_FILE=str(runtime_xml),RMW_FASTRTPS_USE_QOS_FROM_XML='1',OMP_NUM_THREADS='1',
        ROS_LOG_DIR=str(output/'backend/ros_logs'))
    map_id='offline-'+str(uuid.uuid4())
    manifest={**{k:v for k,v in parent.items() if k in ('dataset_id','track','epoch','truth_access','parameters_sha256','fusion_parameters_sha256')},
        'format_version':1,'run_id':args.run_id,'status':'RUNNING','completed':False,'map_id':map_id,
        'ros_domain_id':args.ros_domain_id,'source_run':str(source.relative_to(ROOT/'offline/runs')),'source_outputs_sha256':parent['outputs_sha256'],
        'backend_profile_sha256':sha256(runtime_profile),'dds_profile_sha256':sha256(xml),
        'base_backend_profile_sha256':sha256(profile),
        'exporter_binary_sha256':sha256(exporter_binary),'backend_binary_sha256':sha256(backend_binary),
        'backend_execution_policy':{'executor':'SingleThreadedExecutor','rng_seed':5910,
            'opencv_threads':1,'omp_threads':1,'matching':'exact brute force; see effective profile'},
        'native_adapter':('C++17 runtime' if args.cpp_native_adapter else 'Python offline reference fixture'),
        'native_adapter_binary_sha256':(sha256(ROOT/'offline/install/offline_mapping/lib/offline_mapping/native_adapter')
                                        if args.cpp_native_adapter else None),
        'native_adapter_profile_sha256':sha256(runtime_adapter_profile) if args.cpp_native_adapter else None,
        'private_geometry_filter':adapter_policy,
        'interface_descriptor_sha256':sha256(ROOT/'schema/indoor.desc'),
        'backend':'RTAB-Map ROS 2 C++','business_export_language':'C++17',
        'geometry_input':'P06_once_per_scan','depth_occupancy_integration':False,
        'camera_association':('P10-declared acquisition; private RGBD outer scan time; original nested exposures'
                              if args.cpp_native_adapter else 'legacy Python offline reference fixture'),
        'source_delivery_policy':('bounded early camera/P08 observations; canonical source clock; explicit delivery ledger'
                                   if args.cpp_native_adapter else 'canonical source events'),
        'initial_motion_support':parent.get('trajectory_bootstrap') if initial_support else None,
        'ray_clearing':'disabled; no scan-end-origin clearing assumption',
        'map_color':'unknown_alpha_0; observed fused P09 preserved in recording',
        'independent_verdict':'NOT_RUN','hardware_acceptance':'NOT_EVALUATED'}
    write_yaml(output/'run_manifest.yaml',manifest);write_yaml(output/'effective_profile.yaml',yaml.safe_load(runtime_profile.read_text()))
    processes=[];logs=[];publisher=None;received_info={};received_filter={};filter_seen=set();record_result=None
    def start(command,name):
        stream=(output/'backend'/f'{name}.log').open('xb');logs.append(stream)
        process=subprocess.Popen(command,stdout=stream,stderr=subprocess.STDOUT,env=dict(os.environ),start_new_session=True)
        processes.append((name,process));return process
    def alive():
        for name,process in processes:
            if process.poll() is not None:raise RuntimeError(f'{name} terminated early: {process.returncode}; inspect backend log')
    def wait_for(predicate,reason,timeout=60):
        deadline=time.monotonic()+timeout
        while not predicate():
            alive()
            if time.monotonic()>deadline:raise RuntimeError('debug watchdog: '+reason)
            if publisher:publisher.rclpy.spin_once(publisher.node,timeout_sec=.02)
            else:time.sleep(.05)
    try:
        recorder=start([sys.executable,str(ROOT/'offline/tools/backend_record.py'),'--output',str(output)],'recorder')
        wait_for(lambda:(output/'backend/recorder.ready').exists(),'recorder startup')
        rtabmap=start([str(backend_binary),'--ros-args','-r','__ns:=/adapter/rtabmap',
            '-r','__node:=rtabmap','--params-file',str(runtime_profile),'-p','database_path:='+str(output/'backend/rtabmap.db'),
            '-r','rgb/image:=/adapter/rtabmap/rgb','-r','depth/image:=/adapter/rtabmap/depth',
            '-r','rgb/camera_info:=/adapter/rtabmap/rgb_info','-r','scan_cloud:=/adapter/rtabmap/lidar_points',
            '-r','rgbd_image:=/adapter/rtabmap/acquisition_rgbd',
            '-r','map:=/adapter/rtabmap/grid_map',
            '-r','odom:=/adapter/rtabmap/odom'],'rtabmap')
        exporter=start([str(exporter_binary),
            '--ros-args','-r','__ns:=/adapter/rtabmap','-r','__node:=business_export','-p','use_sim_time:=true',
            '-p','output_directory:='+str(output),'-p','map_id:='+map_id,
            '-p','publish_committed_tf:=true'],'exporter')
        if args.cpp_native_adapter:
            start([str(ROOT/'offline/install/offline_mapping/lib/offline_mapping/native_adapter'),
                   '--ros-args','--params-file',str(runtime_adapter_profile),'-p','use_sim_time:=true'],'native-adapter')
        topics=load_topics(ROOT)
        for spec in yaml.safe_load((ROOT/'config/fusion.yaml').read_text())['topics']:topics[spec['name']]=spec
        active=set(parent['message_counts'])
        # Source fusion manifests use canonical topic names; no duplicate map publishers.
        topics={name:spec for name,spec in topics.items() if name in active}
        publisher=ReferencePublisher(topics,1,60.,emit_native=not args.cpp_native_adapter)
        def publishes(topic, name, namespace='/'):
            return any(e.node_name == name and e.node_namespace == namespace
                       for e in publisher.node.get_publishers_info_by_topic(topic))
        bootstrap_ack={};bootstrap_publisher=None
        if initial_support:
            from std_msgs.msg import String
            bootstrap_publisher=publisher.node.create_publisher(publisher.envelope_type,
                '/adapter/rtabmap/trajectory_bootstrap',8)
            def bootstrap_message(message):
                if bootstrap_ack:raise ValueError('duplicate private bootstrap ACK')
                bootstrap_ack.update(json.loads(message.data))
            bootstrap_topic='/adapter/rtabmap/trajectory_bootstrap_ready'
            publisher.node.create_subscription(String,
                bootstrap_topic,bootstrap_message,8)
            wait_for(lambda:bootstrap_publisher.get_subscription_count() > 0 and
                publishes(bootstrap_topic, 'offline_native_adapter'), 'C++ bootstrap exchange discovery')
        from rtabmap_msgs.msg import Info
        info_topic='/adapter/rtabmap/info'
        publisher.node.create_subscription(Info,info_topic,
            lambda value:received_info.update({value.header.stamp.sec*1000000000+value.header.stamp.nanosec:value.ref_id}),8)
        if args.persistence_filter:
            from std_msgs.msg import String
            def filter_message(message):
                row=json.loads(message.data)
                if row['stamp_ns'] in filter_seen:raise ValueError('duplicate private filter disposition')
                filter_seen.add(row['stamp_ns'])
                received_filter[row['stamp_ns']]=row
            filter_topic='/adapter/rtabmap/geometry_filter'
            publisher.node.create_subscription(String,filter_topic,filter_message,8)
            completion_publisher=publisher.node.create_publisher(String,'/adapter/rtabmap/geometry_input_complete',8)
        required=(('acquisition_rgbd','lidar_points','odom') if args.cpp_native_adapter else
                  ('rgb','depth','rgb_info','lidar_points','odom'))
        def backend_discovered():
            # Independent observers also subscribe to these topics. Their
            # presence must not release the replay before RTAB-Map is ready.
            return all(any(endpoint.node_name=='rtabmap' and
                           endpoint.node_namespace=='/adapter/rtabmap'
                           for endpoint in publisher.node.get_subscriptions_info_by_topic(
                               '/adapter/rtabmap/'+k)) for k in required)
        wait_for(backend_discovered,
                 'RTAB-Map native input discovery')
        native_outputs=('cloud_map','grid_map','mapData','info')
        wait_for(lambda:all(any(e.node_name=='business_export' and
                     e.node_namespace=='/adapter/rtabmap'
                     for e in publisher.node.get_subscriptions_info_by_topic('/adapter/rtabmap/'+key))
                     for key in native_outputs), 'exporter native input discovery')
        wait_for(lambda:publishes(info_topic, 'rtabmap', '/adapter/rtabmap'),
                 'RTAB-Map scan completion discovery')
        wait_for(lambda:all(any(endpoint.node_name=='offline_backend_recorder'
                     for endpoint in publisher.node.get_subscriptions_info_by_topic(name))
                     for name in topics),'actual public recorder discovery')
        if args.cpp_native_adapter:
            adapter_topics=[name for name,spec in topics.items() if spec['id'] in (
                'rgb','depth','rgb_info','depth_info','camera_meta','fusion_meta',
                'lidar_points','odom','configuration','static_tf')]
            wait_for(lambda:all(publishes('/adapter/rtabmap/'+k, 'offline_native_adapter') for k in required),
                     'C++ adapter native output discovery')
            wait_for(lambda:all(any(endpoint.node_name=='offline_native_adapter'
                     for endpoint in publisher.node.get_subscriptions_info_by_topic(name))
                     for name in adapter_topics),'C++ adapter public input discovery')
            if args.persistence_filter:
                wait_for(lambda:completion_publisher.get_subscription_count() > 0 and
                    publishes(filter_topic, 'offline_native_adapter'), 'C++ geometry exchange discovery')
        registry=codec(ROOT).Registry(ROOT/'schema/indoor.desc')
        def snapshot_valid(stamp):
            try:
                status=registry.new('mapping.MappingStatus');status.ParseFromString((output/'maps/current/status.pb').read_bytes())
                identity=status.map_identity
                if (not status.localization_valid or not status.map_to_odom_valid
                        or identity.map_id!=map_id or identity.revision<=0
                        or status.last_observation_stamp_ns!=stamp):
                    return False
                cloud=registry.new('lidar.PointCloud');cloud.ParseFromString((output/'maps/current/map_cloud.pb').read_bytes())
                grid=registry.new('mapping.OccupancyGrid');grid.ParseFromString((output/'maps/current/occupancy.pb').read_bytes())
                return (cloud.header.stamp_ns==stamp and grid.header.stamp_ns==stamp and
                        cloud.map_identity==identity and grid.map_identity==identity)
            except (OSError, DecodeError):
                return False
        counts=Counter();processed=0;ineligible=0;total_scans=0
        last_scan_stamp=0;last_source_scan_stamp=0
        expected_filter={};written_filter=set();source_sequences={'lidar_points':0,'odom':0};source_config=0
        events=read_events(source/'outputs.mcap',ROOT,topics)
        replay=AcquisitionReplay(events,topics) if args.cpp_native_adapter else None
        groups=replay if replay else itertools.groupby(events,lambda e:e.message.header.stamp_ns)
        bootstrap_sent=False;source_context=set()
        with (output/'backend/published_source_ledger.jsonl').open('x') as ledger, \
             (output/'backend/source_delivery_ledger.jsonl').open('x') as delivery_ledger, \
             (output/'backend/scan_dispositions.jsonl').open('x') as dispositions, \
             (output/'backend/geometry_filter.jsonl').open('x') as filter_ledger:
            def retain_filter(time):
                private=received_filter.pop(time)
                sequence,width=expected_filter[time]
                if private['input_points']!=width or private['sequence_id']!=sequence:
                    raise ValueError('private filter/source identity mismatch')
                filter_ledger.write(json.dumps(private)+'\n');filter_ledger.flush();written_filter.add(time)
                return private
            def all_filter_recorded():
                for time in list(received_filter):
                    if time not in expected_filter:raise ValueError('unknown private filter scan')
                    retain_filter(time)
                return len(written_filter)==len(expected_filter)
            def delivery(event,disposition):
                delivery_ledger.write(json.dumps(event.ledger(disposition))+'\n');delivery_ledger.flush()
            for stamp,events in groups:
                scan=None;odometry=None;scan_meta=None;fusion_pair=None
                for event in events:
                    key=topics[event.topic]['id']
                    if key in ('configuration','static_tf'):source_context.add(key)
                    if key in source_sequences:
                        source_sequences[key]=event.message.header.sequence_id
                        source_config=event.message.header.config_version
                    if args.persistence_filter and key=='lidar_points':
                        expected_filter[stamp]=(event.message.header.sequence_id,event.message.width)
                    actual=True
                    if replay:actual=replay.publish(event,publisher,delivery)
                    else:publisher.publish(event)
                    ledger.write(json.dumps(event.ledger('published_source' if actual else
                        'canonical_source_after_early_publish'))+'\n');counts[event.topic]+=1
                    if topics[event.topic]['id']=='lidar_points':scan=event.message
                    if topics[event.topic]['id']=='odom':odometry=event.message
                    if topics[event.topic]['id']=='lidar_meta':scan_meta=event.message
                    if key=='fusion_meta':fusion_pair=event.message
                if initial_support and not bootstrap_sent and source_context=={'configuration','static_tf'}:
                    message,identity=initial_support
                    bootstrap_publisher.publish(publisher.envelope_type(proto_type='motion.Odometry',
                        payload=list((source/BOOTSTRAP_PB).read_bytes())))
                    wait_for(lambda:bool(bootstrap_ack),'actual C++ initial support acceptance',args.scan_watchdog)
                    expected=dict(stamp_ns=message.header.stamp_ns,sequence_id=message.header.sequence_id,
                                  config_version=message.header.config_version)
                    if bootstrap_ack!=expected:raise ValueError('private initial support ACK identity mismatch')
                    (output/'backend/trajectory_bootstrap_delivery.json').write_text(json.dumps(dict(
                        topic='/adapter/rtabmap/trajectory_bootstrap',phase='private_pose_without_clock',
                        payload_sha256=identity['payload_sha256'],source_metadata_sha256=sha256(source/BOOTSTRAP_META),
                        actual_cpp_ack=bootstrap_ack),indent=2)+'\n')
                    bootstrap_sent=True
                if scan is not None or scan_meta is not None or odometry is not None:
                    total_scans+=1;last_source_scan_stamp=stamp
                    if replay:replay.prepare(fusion_pair,publisher,delivery)
                    publisher._ack_pending()
                    reasons=[]
                    if scan is None:reasons.append('missing_geometry')
                    else:
                        if not scan.tracking_valid:reasons.append('invalid_scan_tracking')
                        if not scan.deskewed:reasons.append('scan_not_deskewed')
                    if odometry is None:reasons.append('missing_same_stamp_odometry')
                    elif not odometry.tracking_valid:reasons.append('invalid_odometry_tracking')
                    if args.persistence_filter and scan is not None and odometry is not None:
                        wait_for(lambda:stamp in received_filter,
                                 f'actual C++ geometry disposition {stamp}',args.scan_watchdog)
                        private=retain_filter(stamp)
                        if not private['kept_points'] and not reasons:reasons.append('no_persistent_geometry')
                    capture=scan if scan is not None else scan_meta if scan_meta is not None else odometry
                    dispositions.write(json.dumps({'stamp_ns':stamp,'sequence_id':capture.header.sequence_id,
                        'disposition':'backend_ineligible' if reasons else 'backend_eligible',
                        'reasons':reasons})+'\n');dispositions.flush()
                    if reasons:
                        ineligible+=1
                        if args.persistence_filter:all_filter_recorded()
                        continue
                    # Application completion, rather than DDS transport ACK, keeps
                    # every scan below native synchronizer/backlog limits.
                    wait_for(lambda:stamp in received_info,f'RTAB-Map scan {stamp} completion',args.scan_watchdog)
                    del received_info[stamp]
                    # Keep /clock at acquisition time until the actual backend
                    # correction, graph and map are committed at that same time.
                    # This is event backpressure, never a latency quality gate.
                    wait_for(lambda:snapshot_valid(stamp),
                             f'actual backend map/TF commit {stamp}',args.scan_watchdog)
                    processed+=1
                    last_scan_stamp=stamp
            if args.persistence_filter:
                # Explicit EOF knowledge, not a pose or an artificial /clock.
                # The C++ consumer waits for these source sequences before it
                # rejects any still-missing exact-time pairing at the tail.
                completion_publisher.publish(String(data=json.dumps(dict(
                    complete_through_stamp_ns=last_source_scan_stamp,config_version=source_config,
                    last_p06_sequence_id=source_sequences['lidar_points'],last_p08_sequence_id=source_sequences['odom']))))
                wait_for(all_filter_recorded,'all actual C++ filter dispositions including source tail',args.scan_watchdog)
        publisher.finish()
        if initial_support and not bootstrap_sent:raise ValueError('initial support was not accepted by configured C++ adapter')
        if last_scan_stamp and last_scan_stamp==last_source_scan_stamp:
            wait_for(lambda:snapshot_valid(last_scan_stamp),
                     'actual backend map/TF commit',args.scan_watchdog)
        manifest.update(processed_scans=processed,ineligible_scans=ineligible,total_scans=total_scans)
        # Close the real backend cleanly to persist its database.
        rtabmap.send_signal(signal.SIGINT)
        if rtabmap.wait(timeout=60) not in (0,-signal.SIGINT):raise RuntimeError('RTAB-Map shutdown failed')
        if exporter:
            exporter.send_signal(signal.SIGINT)
            if exporter.wait(timeout=30) not in (0,-signal.SIGINT):raise RuntimeError('exporter shutdown failed')
        publisher.close();publisher=None
        (output/'backend/recorder.stop').write_text('all publishers stopped\n')
        if recorder.wait(timeout=30)!=0:raise RuntimeError('recorder failed')
        record_result=json.loads((output/'backend/recording.json').read_text())
        for name,count in counts.items():
            if record_result['message_counts'].get(name)!=count:raise RuntimeError('source DDS recording count mismatch: '+name)
        mapping_topics=yaml.safe_load((ROOT/'config/mapping.yaml').read_text())['topics']
        for spec in mapping_topics:
            if spec['id'] in ('map_2d','map_3d') and record_result['message_counts'].get(spec['name'],0)!=processed:
                raise RuntimeError('committed DDS map recording count mismatch: '+spec['name'])
        if not (output/'backend/rtabmap.db').is_file():raise RuntimeError('real backend database absent')
        manifest.update(status='READY_FOR_TEST',completed=True,message_counts=record_result['message_counts'],
            outputs_sha256=sha256(output/'outputs.mcap'),database_sha256=sha256(output/'backend/rtabmap.db'))
        if processed:
            evidence=('trajectory_optimized.csv','backend/graph_snapshots.jsonl','loop_events.jsonl')
            manifest['viewer_evidence_sha256']={name:sha256(output/name) for name in evidence}
    except Exception as error:
        manifest.update(status='FAIL', completed=False, error=f'{type(error).__name__}: {error}')
        raise
    except KeyboardInterrupt:
        manifest.update(status='FAIL', completed=False, interrupted=True, error='KeyboardInterrupt')
        raise
    finally:
        if publisher:
            publisher.close()
        for name, process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
        for stream in logs:
            stream.close()
        manifest['effective_profile_sha256'] = sha256(output / 'effective_profile.yaml')
        finalize_manifest(output, manifest)
    print(json.dumps({'status': manifest['status'], 'run': str(output), 'processed_scans': manifest['processed_scans']}))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-run',required=True)
    parser.add_argument('--run-id',required=True)
    parser.add_argument('--ros-domain-id',type=int,required=True)
    parser.add_argument('--scan-watchdog',type=float,default=120.,help='hang protection, never a performance metric')
    parser.add_argument('--cpp-native-adapter',action='store_true',
                        help='use the separately validated C++ runtime adapter; Python only replays public source and clock')
    parser.add_argument('--persistence-filter',action='store_true',
                        help='C++ private backend geometry persistence; public P06/P09 archives remain unchanged')
    run(parser.parse_args())


if __name__=='__main__':main()
