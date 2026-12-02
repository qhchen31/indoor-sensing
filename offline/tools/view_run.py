#!/usr/bin/env python3
"""Read-only offline artifact viewer. This is never an embedded/runtime algorithm."""
import argparse,csv,json,math,sys,textwrap
from array import array
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'offline/src/offline_inputs'))
from offline_inputs.config import contained,sha256
from offline_inputs.artifacts import completed_archive
from offline_inputs.wire import codec,read_events,cdr_decode
from offline_inputs.reference import load_topics


def matrix(values):
    v=np.asarray(values,dtype=float)
    if v.shape!=(7,) or not np.isfinite(v).all() or abs(np.linalg.norm(v[3:])-1)>1e-3:
        raise ValueError('invalid archived pose')
    out=np.eye(4);out[:3,:3]=Rotation.from_quat(v[3:]).as_matrix();out[:3,3]=v[:3];return out


def verify_map_snapshot(run,stamp,cloud_bytes,grid_bytes):
    """Bind the selected revision to actual recorded public DDS payloads."""
    from mcap.reader import make_reader
    selected={t['name']:t for t in yaml.safe_load((ROOT/'config/mapping.yaml').read_text())['topics']
              if t['id'] in ('map_2d','map_3d')}
    expected={'map_2d':grid_bytes,'map_3d':cloud_bytes};seen=set()
    with (run/'outputs.mcap').open('rb') as stream:
        records=make_reader(stream,validate_crcs=True).iter_messages(topics=list(selected),
            starting_at=stamp,ending_before=stamp+1)
        for _,channel,event in records:
            spec=selected[channel.topic];key=spec['id'];kind,payload=cdr_decode(event.data)
            if kind!=spec['proto_type'] or key in seen or payload!=expected[key]:
                raise ValueError('selected exported map differs from actual recorded DDS')
            seen.add(key)
    if seen!=set(expected):raise ValueError('selected map snapshot absent from actual DDS archive')


def verified_node_stamps(run,manifest):
    import sqlite3
    database=run/'backend/rtabmap.db'
    if sha256(database)!=manifest['database_sha256']:raise ValueError('database archive changed')
    with (run/'trajectory_optimized.csv').open() as stream:
        stamps={int(r['sequence_id']):int(r['stamp_ns']) for r in csv.DictReader(stream)}
    db=sqlite3.connect(database.resolve().as_uri()+'?mode=ro',uri=True)
    try:actual={key:round(time*10**9) for key,time in db.execute('SELECT id,stamp FROM Node')}
    finally:db.close()
    if stamps!=actual:raise ValueError('trajectory acquisition sidecar differs from actual database')
    return stamps


def load(args):
    run=contained(ROOT/'offline/runs',args.run_id)
    manifest=completed_archive(run)
    if 'viewer_evidence_sha256' in manifest:
        evidence=manifest['viewer_evidence_sha256']
        names=('trajectory_optimized.csv','backend/graph_snapshots.jsonl','loop_events.jsonl')
        if set(evidence)!=set(names) or any(sha256(run/name)!=evidence[name] for name in names):
            raise ValueError('viewer evidence changed since completion')
    api=codec(ROOT);registry=api.Registry(ROOT/'schema/indoor.desc')
    def proto(name,payload):
        value=registry.new(name);value.ParseFromString(payload);api.validate(value,require_map_identity=True);return value
    folder=run/'maps'/args.snapshot
    cloud_payload=(folder/'map_cloud.pb').read_bytes()
    grid_payload=(folder/'occupancy.pb').read_bytes()
    cloud=proto('lidar.PointCloud',cloud_payload)
    grid=proto('mapping.OccupancyGrid',grid_payload)
    if cloud.map_identity!=grid.map_identity or cloud.header.stamp_ns!=grid.header.stamp_ns:
        raise ValueError('mixed map snapshot identity')
    if cloud.map_identity.map_id!=manifest['map_id']:raise ValueError('map/manifest identity mismatch')
    verify_map_snapshot(run,cloud.header.stamp_ns,cloud_payload,grid_payload)
    identity=json.loads((folder/'identity.json').read_text())
    if (identity['map_id']!=cloud.map_identity.map_id or identity['revision']!=cloud.map_identity.revision
            or identity['stamp_ns']!=cloud.header.stamp_ns):
        raise ValueError('archived identity mismatch')
    graph=None;initial_graph=None
    with (run/'backend/graph_snapshots.jsonl').open() as stream:
        for line in stream:
            candidate=json.loads(line)
            if initial_graph is None and candidate['poses']:initial_graph=candidate
            if candidate['stamp_ns']==cloud.header.stamp_ns:graph=candidate;break
    if not graph or not graph['poses']:raise ValueError('no matching actual backend graph')
    if initial_graph is None:raise ValueError('initial map gauge missing')
    initial_correction=matrix(initial_graph['map_to_odom'])
    parent = contained(ROOT / 'offline/runs', manifest['source_run'])
    source_manifest = completed_archive(parent)
    if (source_manifest['outputs_sha256']!=manifest['source_outputs_sha256']
            or any(source_manifest[k]!=manifest[k] for k in ('dataset_id','track','epoch','truth_access'))):
        raise ValueError('source archive changed since backend execution')
    node_stamps=verified_node_stamps(run,manifest)
    if any(int(node) not in node_stamps for node in graph['poses']):
        raise ValueError('optimized node timestamp missing')
    candidates=[]
    with (run / 'loop_events.jsonl').open() as stream:
        statistics = [row for row in map(json.loads, stream) if row.get('kind') == 'backend_statistics']
    for event in statistics:
        if event['stamp_ns']>cloud.header.stamp_ns:continue
        stats = dict(zip(event['stats_keys'], event['stats_values']))
        candidate = int(stats.get('Loop/Highest_hypothesis_id/', 0))
        if candidate>0:
            candidates.append(dict(from_id=event['ref_id'],to_id=candidate,
                rejected=bool(stats.get('Loop/RejectedHypothesis/',0)),
                posterior=stats.get('Loop/Highest_hypothesis_value/',0),
                inliers=stats.get('Loop/Visual_inliers/',0)))
    front=[];reference=[];reference_run=None;acquisitions=set()
    if args.reference_run:
        reference_run=contained(ROOT/'offline/runs',args.reference_run)
        rm=completed_archive(reference_run)
        if rm['track']!='reference' or rm['dataset_id']!=manifest['dataset_id']:
            raise ValueError('reference overlay must be explicitly labeled, complete and same dataset')
    trajectory_limit=math.inf if args.snapshot=='current' else cloud.header.stamp_ns
    sensors={};images={'rgb':{},'depth':{}};topics=load_topics(ROOT)
    for spec in yaml.safe_load((ROOT/'config/fusion.yaml').read_text())['topics']:topics[spec['name']]=spec
    for event in read_events(parent/'outputs.mcap',ROOT,topics):
        time=event.message.header.stamp_ns
        if time>trajectory_limit+33000000:break
        key=topics[event.topic]['id']
        if time<=trajectory_limit and key in ('odom','lidar_points','lidar_meta'):
            acquisitions.add(time)
        if key=='odom' and time<=trajectory_limit:
            p=event.message.pose
            front.append((time,matrix([p.position.x,p.position.y,p.position.z,
                p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]) if event.message.tracking_valid else None))
        if key in images and cloud.header.stamp_ns-100000000<=time<=cloud.header.stamp_ns+33000000:
            images[key][time]=event.message
        if time<=cloud.header.stamp_ns and key in ('static_tf','lidar_points','fused_points','fusion_meta'):
            sensors[key]=event.message
    if not any(p is not None for _,p in front):raise ValueError('missing actual source P08 trajectory')
    # Use only the initial backend correction and source P08. Never align a
    # frontend or reference to an optimized first point after seeing results.
    first_source=next((t,p) for t,p in front if p is not None)
    front_by_stamp={t:initial_correction@p if p is not None else None for t,p in front}
    front=[(t,front_by_stamp.get(t)) for t in sorted(acquisitions)]
    if reference_run:
        for event in read_events(reference_run/'outputs.mcap',ROOT,topics):
            if event.message.header.stamp_ns>trajectory_limit:break
            if topics[event.topic]['id']=='odom' and event.message.tracking_valid:
                p=event.message.pose
                reference.append((event.message.header.stamp_ns,matrix([p.position.x,p.position.y,p.position.z,
                    p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])))
        reference_by_stamp=dict(reference)
        if first_source[0] not in reference_by_stamp:raise ValueError('initial reference sample missing')
        align=initial_correction@first_source[1]@np.linalg.inv(reference_by_stamp[first_source[0]])
        reference=[(t,align@p) for t,p in reference]
    meta=sensors.get('fusion_meta')
    for key in images:
        target=getattr(meta,key+'_stamp_ns') if meta else max(images[key],default=None)
        if target in images[key]:sensors[key]=images[key][target]
    if meta and meta.paired and any(key not in sensors for key in images):
        raise ValueError('declared snapshot camera pair missing from source archive')
    if any(key not in sensors or sensors[key].header.stamp_ns!=cloud.header.stamp_ns
           for key in ('lidar_points','fused_points','fusion_meta')):
        raise ValueError('snapshot scan/fusion inputs missing; cannot display stale scan as current')
    return dict(run=run,manifest=manifest,cloud=cloud,grid=grid,graph=graph,frontend=front,
                reference=reference,sensors=sensors,node_stamps=node_stamps,
                candidates=candidates,acquisitions=sorted(acquisitions))


DEPTH_RANGE_M = (0.25, 8.0)
DEPTH_MISSING_RGB = (112, 64, 115)
OCCUPANCY_UNKNOWN_RGB = (121, 136, 159)


def depth_preview(value):
    """Render archived optical-z without resampling it or replacing its raw topic."""
    if (value.encoding != '32FC1' or min(value.width, value.height) <= 0
            or value.step < 4 * value.width or len(value.data) != value.step * value.height):
        raise ValueError('invalid archived depth layout for RGB preview')
    depth = np.ndarray((value.height, value.width),
                       dtype='>f4' if value.is_bigendian else '<f4',
                       buffer=value.data, strides=(value.step, 4))
    valid = np.isfinite(depth) & (depth > 0)
    near, far = DEPTH_RANGE_M
    rgb = np.empty((*depth.shape, 3), dtype=np.uint8)
    rgb[~valid] = DEPTH_MISSING_RGB
    gray = np.rint(255 * (far - np.clip(depth[valid], near, far)) / (far - near)).astype(np.uint8)
    rgb[valid] = gray[:, None]
    return rgb


def occupancy_preview(grid):
    """Display every native grid cell with row +Y up and unknown in blue-gray."""
    if min(grid.width, grid.height) <= 0 or len(grid.cells) != grid.width * grid.height:
        raise ValueError('invalid archived occupancy layout for RGB preview')
    cells = np.frombuffer(grid.cells, dtype=np.int8).reshape(grid.height, grid.width)[::-1]
    if np.any((cells < -1) | (cells > 100)):
        raise ValueError('invalid archived occupancy probability')
    shade = np.rint(255 * (1 - np.clip(cells, 0, 100) / 100)).astype(np.uint8)
    rgb = np.repeat(shade[..., None], 3, axis=2)
    rgb[cells == -1] = OCCUPANCY_UNKNOWN_RGB
    return rgb


def display_previews(data):
    grid = data['grid']
    depth = data['sensors'].get('depth')
    previews = {'map2d_preview': (grid.header.stamp_ns, 'map', occupancy_preview(grid))}
    if depth is not None:
        previews['depth_preview'] = (depth.header.stamp_ns, depth.header.frame_id, depth_preview(depth))
    return previews


def show(data,args):
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from std_msgs.msg import Header
    from sensor_msgs.msg import PointCloud2,PointField,Image
    from nav_msgs.msg import OccupancyGrid,Path as RosPath
    from geometry_msgs.msg import PoseStamped,Point
    from visualization_msgs.msg import Marker,MarkerArray
    rclpy.init();node=rclpy.create_node('archive_viewer')
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publications=[]
    def publish(kind,name,value):
        p=node.create_publisher(kind,'/offline_demo/'+name,qos);p.publish(value);publications.append(p)
    def header(stamp,frame='map'):
        h=Header();h.frame_id=frame;h.stamp.sec,h.stamp.nanosec=divmod(stamp,10**9);return h
    def pose(out,matrix):
        out.position.x,out.position.y,out.position.z=map(float,matrix[:3,3])
        q=Rotation.from_matrix(matrix[:3,:3]).as_quat()
        out.orientation.x,out.orientation.y,out.orientation.z,out.orientation.w=map(float,q)
    def cloud(value,name,transform=None):
        m=PointCloud2();m.header=header(value.header.stamp_ns)
        for field in ('height','width','is_bigendian','point_step','row_step','is_dense'):setattr(m,field,getattr(value,field))
        m.fields=[PointField(name=f.name,offset=f.offset,datatype=f.datatype,count=f.count) for f in value.fields]
        raw=array('B',value.data)
        if transform is not None:
            xyz=np.ndarray((value.width,3),'<f4',buffer=raw,strides=(value.point_step,4))
            xyz[:]=(transform[:3,:3]@xyz.astype(float).T).T+transform[:3,3]
        m.data=raw;publish(PointCloud2,name,m)
    stamp=data['cloud'].header.stamp_ns;cloud(data['cloud'],'map3d')
    if 'static_tf' in data['sensors']:
        transforms=data['sensors']['static_tf'].transforms
        rig=next(t for t in transforms if t.parent_frame=='base_link' and t.child_frame=='lidar_link')
        base_from_lidar=matrix([rig.translation.x,rig.translation.y,rig.translation.z,
            rig.rotation.x,rig.rotation.y,rig.rotation.z,rig.rotation.w])
        last_id=max(data['graph']['poses'],key=int)
        map_from_lidar=matrix(data['graph']['poses'][last_id])@base_from_lidar
        for key in ('lidar_points','fused_points'):
            if key in data['sensors']:cloud(data['sensors'][key],key,map_from_lidar)
    grid=data['grid'];g=OccupancyGrid();g.header=header(stamp);g.info.resolution=grid.resolution_m
    g.info.width=grid.width;g.info.height=grid.height;g.info.map_load_time=g.header.stamp
    p=grid.origin;pose(g.info.origin,matrix([p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]))
    g.data=np.frombuffer(grid.cells,dtype=np.int8).tolist();publish(OccupancyGrid,'map2d',g)
    trajectories=MarkerArray()
    optimized={data['node_stamps'][int(i)]:matrix(v) for i,v in data['graph']['poses'].items()}
    for number,(name,rows,color) in enumerate([
            ('frontend',data['frontend'],(1.,.65,.12)),
            ('reference_oracle',data['reference'],(1.,.32,.82)),
            ('optimized',[(t,optimized.get(t)) for t in data['acquisitions']],(.12,.86,.94))]):
        if not rows:continue
        path=RosPath();path.header=header(stamp)
        segments=Marker();segments.header=header(stamp);segments.ns=name;segments.id=number
        segments.type=Marker.LINE_LIST;segments.action=Marker.ADD;segments.pose.orientation.w=1.
        segments.scale.x=.025;segments.color.r,segments.color.g,segments.color.b=color;segments.color.a=1.
        previous=None
        for t,p in rows:
            if p is None:previous=None;continue
            v=PoseStamped();v.header=header(t);pose(v.pose,p);path.poses.append(v)
            if previous is not None:
                segments.points.extend(Point(x=float(q[0,3]),y=float(q[1,3]),z=float(q[2,3])) for q in (previous,p))
            previous=p
        publish(RosPath,name+'_path',path)
        trajectories.markers.append(segments)
    publish(MarkerArray,'trajectory_segments',trajectories)
    markers=MarkerArray();caption=Marker();caption.header=header(stamp);caption.ns='provenance';caption.id=0
    caption.type=Marker.TEXT_VIEW_FACING;caption.action=Marker.ADD;caption.pose.orientation.w=1.;caption.pose.position.x=1.5;caption.pose.position.z=4.
    caption.scale.z=.12;caption.color.r=caption.color.g=caption.color.b=caption.color.a=1.
    manifest=data['manifest'];caption.text=f"SYNTHETIC | {manifest['track']} | {manifest['dataset_id']}\n{manifest['run_id']} | {args.snapshot} | revision {data['cloud'].map_identity.revision}\nInitial source P08 gauge; no optimized-pose fit. Gray map = uncolored"
    caption.text+=f"\nSource missing/invalid poses: {sum(p is None for _,p in data['frontend'])}; backend missing nodes: {len(data['acquisitions'])-len(optimized)}. Lines retain gaps."
    markers.markers.append(caption)
    if data['candidates']:
        last=data['candidates'][-1]
        caption.text+=f"\nActual latest candidate {last['from_id']} -> {last['to_id']}: posterior={last['posterior']:.3f}, inliers={last['inliers']:.0f}, rejected={last['rejected']}"
    for i,edge in enumerate(data['graph']['links'],1):
        a,b=edge['from_id'],edge['to_id'];poses=data['graph']['poses']
        if str(a) not in poses or str(b) not in poses:continue
        m=Marker();m.header=header(stamp);m.ns='actual_backend_constraints';m.id=i;m.type=Marker.LINE_LIST;m.action=Marker.ADD
        m.pose.orientation.w=1.;m.scale.x=.012;m.color.a=.8
        if edge['type']==0:m.color.r=m.color.g=m.color.b=.4
        else:m.color.r=1.;m.color.g=.6
        m.points=[Point(x=float(poses[str(v)][0]),y=float(poses[str(v)][1]),z=float(poses[str(v)][2])) for v in (a,b)]
        markers.markers.append(m)
    for i,edge in enumerate(data['candidates'],1):
        poses=data['graph']['poses'];a,b=edge['from_id'],edge['to_id']
        if str(a) not in poses or str(b) not in poses:continue
        m=Marker();m.header=header(stamp);m.ns='rejected_candidates' if edge['rejected'] else 'retrieved_candidates'
        m.id=i;m.type=Marker.LINE_LIST;m.action=Marker.ADD;m.pose.orientation.w=1.
        m.scale.x=.006;m.color.a=.25;m.color.r=1.;m.color.g=.15 if edge['rejected'] else .8
        m.points=[Point(x=float(poses[str(v)][0]),y=float(poses[str(v)][1]),z=float(poses[str(v)][2])) for v in (a,b)]
        markers.markers.append(m)
    panel_lines=[f"SYNTHETIC {manifest['track']} | {manifest['dataset_id']}",
        manifest['run_id'],f"{args.snapshot} | revision {data['cloud'].map_identity.revision}",
        f"Missing poses {sum(p is None for _,p in data['frontend'])} | backend nodes {len(data['acquisitions'])-len(optimized)} missing",
        'Initial source pose sets overlay gauge']
    if data['candidates']:
        item=data['candidates'][-1]
        panel_lines.append(f"Candidate {item['from_id']}->{item['to_id']} rejected={item['rejected']} inliers={item['inliers']:.0f}")
    provenance='\n'.join(textwrap.fill(line,width=44,break_long_words=False,break_on_hyphens=False) for line in panel_lines)
    # A private image panel keeps provenance readable independently of camera,
    # occlusion, map size and world-text perspective.
    from PIL import Image as Raster,ImageDraw,ImageFont
    lines=provenance.splitlines();raster=Raster.new('RGB',(560,max(160,len(lines)*24+20)),(28,32,40))
    drawing=ImageDraw.Draw(raster);font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf',20)
    drawing.multiline_text((12,12),provenance,font=font,fill=(238,241,247),spacing=5)
    panel=Image();panel.header=header(stamp);panel.height=raster.height;panel.width=raster.width
    panel.encoding='rgb8';panel.step=raster.width*3;panel.data=array('B',raster.tobytes());publish(Image,'provenance',panel)
    caption.text=f"SYNTHETIC | {manifest['track']}\nrevision {data['cloud'].map_identity.revision}"
    caption.scale.z=.24
    publish(MarkerArray,'graph',markers)
    for key in ('rgb','depth'):
        if key not in data['sensors']:continue
        v=data['sensors'][key];m=Image();m.header=header(v.header.stamp_ns,v.header.frame_id)
        for f in ('width','height','step','encoding','is_bigendian'):setattr(m,f,getattr(v,f))
        m.data=array('B',v.data);publish(Image,key,m)
    for name, (time, frame, rgb) in data.get('previews', {}).items():
        image = Image()
        image.header = header(time, frame)
        image.height, image.width = rgb.shape[:2]
        image.encoding = 'rgb8'
        image.step = 3 * image.width
        image.data = array('B', rgb.tobytes())
        publish(Image, name, image)
    print('Read-only archive topics latched under /offline_demo; no canonical source, clock or TF publisher.',flush=True)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run-id',required=True);p.add_argument('--snapshot',choices=('current','before_loop','after_loop'),default='current')
    p.add_argument('--reference-run')
    p.add_argument('--check-only', action='store_true')
    p.add_argument('--display-previews', action='store_true',
                   help='publish additional RGB8 depth and occupancy images for software-rendered RViz')
    args = p.parse_args()
    data = load(args)
    if args.display_previews:
        data['previews'] = display_previews(data)
    print(json.dumps(dict(status='DEMO_READY',run_id=data['manifest']['run_id'],
        snapshot=args.snapshot,map_revision=data['cloud'].map_identity.revision,map_points=data['cloud'].width,
        grid=[data['grid'].width,data['grid'].height],frontend_samples=sum(p is not None for _,p in data['frontend']),
        source_acquisitions=len(data['acquisitions']),frontend_missing_or_invalid=sum(p is None for _,p in data['frontend']),
        optimized_nodes=len(data['graph']['poses']),reference_samples=len(data['reference']),
        display_previews=sorted(data.get('previews', {})))),flush=True)
    if not args.check_only:show(data,args)

if __name__=='__main__':main()
