"""Offline-only bounded delivery of actual camera inputs and odometry brackets.

Canonical events and /clock retain their original order. Selected future source
observations can be delivered once, without a clock tick, before the current
scan completion barrier. No future geometry is delivered by this helper.
"""
from collections import deque
import itertools


class AcquisitionReplay:
    EARLY={'rgb','depth','rgb_info','depth_info','camera_meta','odom'}

    def __init__(self,events,topics):
        self.groups=iter(itertools.groupby(events,lambda e:e.message.header.stamp_ns))
        self.topics=topics
        self.buffer=deque()
        self.early=set()
        self.eof=False

    def _read(self):
        if self.eof:return False
        try:
            stamp,events=next(self.groups)
            self.buffer.append((stamp,list(events)))
        except StopIteration:
            self.eof=True
            return False
        if (len(self.buffer)>256 or
                sum(len(e.payload) for _,group in self.buffer for e in group)>128*1024*1024 or
                sum(self.topics[e.topic]['id']=='lidar_points' for _,group in self.buffer for e in group)>8):
            raise ValueError('bounded offline acquisition lookahead exhausted')
        return True

    def __iter__(self):return self

    def __next__(self):
        if not self.buffer and not self._read():
            if self.early:raise ValueError('early source delivery absent from canonical tail')
            raise StopIteration
        return self.buffer.popleft()

    def publish(self,event,publisher,delivery):
        was_early=event.key in self.early
        publisher.publish(event,emit_observation=not was_early)
        if was_early:self.early.remove(event.key)
        delivery(event,'canonical_clock_only' if was_early else 'canonical_observation_and_clock')
        return not was_early

    def prepare(self,pair,publisher,delivery):
        if pair is None or not pair.paired:return
        target=max(pair.header.stamp_ns,pair.rgb_stamp_ns,pair.depth_stamp_ns)
        # Only future exposure times need an upper P08 bracket. Past and exact
        # exposures are already delivered by the canonical source pass.
        if target<=pair.header.stamp_ns:return
        def bracket():
            return any(self.topics[e.topic]['id']=='odom' and e.message.header.stamp_ns>=target
                       for _,group in self.buffer for e in group)
        while not bracket() and self._read():pass
        if not bracket():raise ValueError('future camera exposure has no actual P08 upper bracket at EOF')
        for _,group in self.buffer:
            for event in group:
                if self.topics[event.topic]['id'] in self.EARLY and event.key not in self.early:
                    publisher.publish(event,emit_clock=False)
                    self.early.add(event.key)
                    delivery(event,'early_observation_without_clock')
