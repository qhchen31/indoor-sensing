#!/usr/bin/env python3
"""Offline DDS recording only; C++ nodes own all business computation/state."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import time

import yaml
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'offline/src/offline_inputs'))
from offline_inputs.reference import load_topics
from offline_inputs.wire import Event,Recording,cdr_encode,codec


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from indoor_sensing_msgs.msg import ProtoEnvelope
    rclpy.init();node=rclpy.create_node('offline_backend_recorder')
    topics=load_topics(ROOT)
    for module in ('fusion','mapping'):
        for topic in yaml.safe_load((ROOT/f'config/{module}.yaml').read_text())['topics']:topics[topic['name']]=topic
    api=codec(ROOT);registry=api.Registry(ROOT/'schema/indoor.desc')
    recording=Recording(args.output/'outputs.mcap',ROOT,topics)
    ledger=(args.output/'input_ledger.jsonl').open('x');counts=Counter();seen=set()
    subscriptions=[]
    result={'status':'RUNNING'}
    def callback(topic,envelope):
        payload=bytes(envelope.payload)
        message=api.decode(api.Envelope(envelope.proto_type,payload),topics[topic]['proto_type'],registry,
                           max_bytes=topics[topic].get('max_payload_bytes',64*1024*1024))
        event=Event(topic,message,payload,cdr_encode(envelope.proto_type,payload))
        if event.key in seen:raise RuntimeError(f'duplicate recorded public key: {event.key}')
        seen.add(event.key);recording.write(event)
        ledger.write(json.dumps(event.ledger('received_and_recorded'))+'\n');ledger.flush();counts[topic]+=1
    for topic,spec in topics.items():
        transient=spec['qos'] in ('configuration','static_tf','map_output')
        qos=QoSProfile(depth=1 if transient else 8,reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL if transient else DurabilityPolicy.VOLATILE)
        subscriptions.append(node.create_subscription(ProtoEnvelope,topic,lambda msg,t=topic:callback(t,msg),qos))
    (args.output/'backend/recorder.ready').write_text('subscriptions created\n')
    try:
        while not (args.output/'backend/recorder.stop').exists():rclpy.spin_once(node,timeout_sec=.1)
        # Drain pending callbacks after all publishers have stopped/ACKed.
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
        result={'status':'RECORDED','message_counts':dict(counts),'messages':sum(counts.values())}
    except Exception as error:
        result = {'status': 'FAIL', 'error': f'{type(error).__name__}: {error}', 'message_counts': dict(counts)}
        raise
    finally:
        (args.output/'backend/recording.json').write_text(json.dumps(result,indent=2)+'\n')
        recording.close();ledger.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
