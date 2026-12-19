"""Run the two node callbacks with in-memory ROS endpoints, no DDS or ROS clock."""
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np
from scipy.optimize import linear_sum_assignment
import yaml

ROOT = Path(__file__).resolve().parents[1]
CONFIG = yaml.safe_load((ROOT / 'config/params.yaml').read_text(encoding='utf-8'))


class Instant:
    def __init__(self, ns):
        self.nanoseconds = ns

    def __sub__(self, other):
        return Instant(self.nanoseconds - other.nanoseconds)

    def to_msg(self):
        sec, ns = divmod(self.nanoseconds, 10**9)
        return NS(sec=sec, nanosec=ns)


class LocalNode:
    def __init__(self, name):
        self.params = CONFIG[name]['ros__parameters'].copy()
        self.ns = 1000 * 10**9
        self.logger = Mock()

    def get_logger(self):
        return self.logger

    def declare_parameter(self, name, default):
        self.params.setdefault(name, default)

    def get_parameter(self, name):
        return NS(value=self.params[name])

    def get_clock(self):
        return NS(now=lambda: Instant(self.ns))

    def create_publisher(self, *args):
        return NS(publish=lambda msg: None)

    def create_subscription(self, *args, **kwargs):
        pass

    def create_timer(self, *args, **kwargs):
        return NS(callback=args[1])


def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'nightwatch_perception' / (name + '.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def message():
    return NS(header=NS(), poses=[], tracks=[])


def share(package):
    return str(ROOT.parent / package)


# Only transport, clock, message constructors and TF lookup are stand-ins.
with patch.dict(sys.modules, {
    'rclpy': NS(), 'rclpy.node': NS(Node=LocalNode),
    'rclpy.executors': NS(MultiThreadedExecutor=Mock()),
    'rclpy.qos': NS(qos_profile_sensor_data=object()),
    'rclpy.time': NS(Time=NS(from_msg=lambda stamp: stamp)),
    'rclpy.duration': NS(Duration=NS),
    'sensor_msgs.msg': NS(LaserScan=message),
    'nightwatch_msgs.msg': NS(Track=NS, TrackArray=message),
    'geometry_msgs.msg': NS(PoseArray=message, Pose=lambda: NS(position=NS(), orientation=NS()),
                            TransformStamped=NS),
    'ament_index_python.packages': NS(get_package_share_directory=share),
    'tf2_ros': NS(Buffer=NS, TransformListener=Mock(), StaticTransformBroadcaster=Mock(),
                  TransformException=LookupError),
}):
    perception = load('perception_node')
    fake = load('fake_scan_node')


class Replay:
    def __init__(self, scenario='cross3', seed=42):
        with patch.object(fake.FakeScanNode, '_publish_static_tf'):
            self.source = fake.FakeScanNode()
        self.source.routes = fake.SCENARIOS[scenario]
        self.source.rng = np.random.default_rng(seed)
        self.source.pub.publish = lambda msg: setattr(self, 'scan', msg)
        self.source.gt_pub.publish = lambda msg: setattr(self, 'truth', msg.poses)
        self.node = perception.PerceptionNode()
        self.node.tf_buffer.lookup_transform = self.lookup
        self.out = []
        self.node.pub.publish = self.out.append

    def lookup(self, target, source, stamp, **kwargs):
        return NS(transform=NS(translation=NS(x=self.source.rx, y=self.source.ry),
                               rotation=NS(x=0., y=0., z=0., w=1.)))

    def step(self, index):
        self.node.ns = self.source.ns = self.source.start.nanoseconds + round(index * 1e9 / self.source.rate)
        self.source.on_timer()
        scan = self.scan
        # LaserScan angle fields and distances are float32 on the wire.
        scan.angle_min = float(np.float32(scan.angle_min))
        scan.angle_increment = float(np.float32(scan.angle_increment))
        scan.ranges = np.asarray(scan.ranges, dtype=np.float32).tolist()
        self.out.clear()
        self.node.on_scan(scan)
        self.node.timer.callback()
        return self.out[-1].tracks if self.out else []


def evaluate(frames, scenario='cross3', seed=42, report=None):
    replay = Replay(scenario, seed)
    last = {}
    changes, misses, extra = [], 0, 0
    for i in range(1, frames + 1):
        tracks = replay.step(i)
        gt = [pose.position for pose in replay.truth]
        # Match one-to-one within 25 cm (< half the lane separation).
        matches = {}
        if gt and tracks:
            dist = np.array([[np.hypot(p.x-t.x, p.y-t.y) for t in tracks] for p in gt])
            for r, c in zip(*linear_sum_assignment(np.where(dist <= .25, dist, 1e6))):
                if dist[r, c] <= .25:
                    matches[int(r)] = tracks[c].id
        for person, tid in matches.items():
            if person in last and last[person] != tid:
                changes.append((i, person, last[person], tid))
            last[person] = tid
        misses += len(gt) - len(matches)
        extra += len(tracks) - len(matches)
        if report:
            report(i, replay, matches)
    return dict(created=replay.node.next_id-1, switches=changes, misses=misses, extra=extra,
                people=len(last))
