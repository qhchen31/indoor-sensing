"""Observation-only, bounded camera access to a fusion run's actual MCAP source."""
from collections import OrderedDict
import numpy as np
from mcap.reader import make_reader
from offline_inputs.wire import codec,cdr_decode,read_events

class SourceInputs:
    def __init__(self,source,root,topics,reader,geometry):
        self.path=source/'outputs.mcap';self.root=root;self.topics=topics;self.geometry=geometry
        self.registry=codec(root).Registry(root/'schema/indoor.desc');self.cache=OrderedDict()
        self.by_id={v['id']:k for k,v in topics.items()};self.poses=[];available=set();metadata={};configuration=[];rig=[]
        for event in read_events(self.path,root,topics):
            key=topics[event.topic]['id'];message=event.message;stamp=message.header.stamp_ns
            if message.header.config_version!=geometry['config_version']:raise ValueError('source configuration changed')
            if key=='configuration':configuration.append(message)
            elif key=='static_tf':rig.append(message)
            elif key in ('rgb','depth'):available.add((key,stamp))
            elif key in ('rgb_info','depth_info'):
                camera=geometry['camera'];k=list(message.k)
                if (message.width!=camera['width'] or message.height!=camera['height'] or
                        k!=[camera['fx'],0,camera['cx'],0,camera['fy'],camera['cy'],0,0,1] or
                        message.distortion_model!=camera['distortion_model'] or list(message.d)!=camera['d']):
                    raise ValueError('source camera information differs from declared known geometry')
                available.add((key,stamp))
            elif key=='camera_meta':metadata[(stamp,message.depth_stamp_ns)]=bool(message.rgb_valid and message.depth_valid)
            elif key=='odom':
                p=message.pose
                self.poses.append(dict(stamp_ns=stamp,tracking_valid=bool(message.tracking_valid),
                    tx=p.position.x,ty=p.position.y,tz=p.position.z,qx=p.orientation.x,qy=p.orientation.y,qz=p.orientation.z,qw=p.orientation.w))
        if len(configuration)!=1 or len(rig)!=1:raise ValueError('source requires one actual configuration and static rig snapshot')
        actual=[dict(parent=t.parent_frame,child=t.child_frame,translation=[t.translation.x,t.translation.y,t.translation.z],
            quaternion_xyzw=[t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w]) for t in rig[0].transforms]
        if not rig[0].is_static or actual!=geometry['frame_tree']:raise ValueError('source static rig differs from declared known geometry')
        if not self.poses:raise ValueError('source actual P08 trajectory missing')
        self.frames={}
        for index,row in reader.frames.items():
            rgb,depth=int(row['rgb_stamp_ns']),int(row['depth_stamp_ns'])
            if (all((key,time) in available for key,time in [('rgb',rgb),('depth',depth),('rgb_info',rgb),('depth_info',depth)])
                    and metadata.get((rgb,depth),False)):
                self.frames[index]=row

    def _frame(self,index):
        if index in self.cache:
            self.cache.move_to_end(index);return self.cache[index]
        row=self.frames[index];expected={'rgb':int(row['rgb_stamp_ns']),'depth':int(row['depth_stamp_ns'])};found={}
        with self.path.open('rb') as stream:
            records=make_reader(stream,validate_crcs=True).iter_messages(topics=[self.by_id[k] for k in expected],
                starting_at=min(expected.values()),ending_before=max(expected.values())+1)
            for _,channel,record in records:
                key=self.topics[channel.topic]['id']
                if record.log_time!=expected[key]:continue
                kind,payload=cdr_decode(record.data)
                if kind!=self.topics[channel.topic]['proto_type'] or key in found:raise ValueError('invalid source camera acquisition')
                image=self.registry.new(kind);image.ParseFromString(payload)
                if image.header.stamp_ns!=expected[key]:raise ValueError('source camera timestamp mismatch')
                pixel=3 if key=='rgb' else 4
                if (image.encoding!=('rgb8' if key=='rgb' else '32FC1') or image.step<image.width*pixel or
                        len(image.data)!=image.height*image.step):raise ValueError('invalid actual source image layout')
                raw=np.frombuffer(image.data,np.uint8).reshape(image.height,image.step)[:,:image.width*pixel].copy()
                value=raw.reshape(image.height,image.width,3) if key=='rgb' else raw.reshape(-1).view('>f4' if image.is_bigendian else '<f4').reshape(image.height,image.width)
                found[key]=(expected[key],value)
        if set(found)!=set(expected):raise ValueError('indexed source camera acquisition disappeared')
        self.cache[index]=found
        while len(self.cache)>4:self.cache.popitem(last=False)
        return found

    def rgb(self,index):return self._frame(index)['rgb']
    def depth(self,index):return self._frame(index)['depth']
