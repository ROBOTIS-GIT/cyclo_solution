"""Offline menu 8 profile and ROS 2 MCAP I/O. No publishers or hardware access."""

import hashlib
import json
import math
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path

import yaml

NS = 1_000_000_000
FIELDS = ('positions', 'velocities', 'accelerations')
PATH_TOPIC = '/motion/trajectory'
META_TOPIC = '/motion/metadata'


@dataclass(frozen=True)
class Profile:
    source: str
    trajectory: str
    speed: float
    pull_m: list[float]
    early_y_m: float
    pause_ms: int
    tip_angle_deg: float
    tip_offset_m: list[float]
    tip_ms: int
    cycles: int
    stroke_m: list[float]
    entry_ms: int
    half_ms: int

    def __post_init__(self):
        if Path(self.source) == Path(self.trajectory):
            raise ValueError('Base and output MCAP paths must differ')
        for path in (self.source, self.trajectory):
            if Path(path).suffix != '.mcap' or Path(path).is_absolute() or '..' in Path(path).parts:
                raise ValueError('Expected a relative .mcap path inside the profile directory')
        for v in (self.pull_m, self.tip_offset_m, self.stroke_m):
            if len(v) != 3 or not all(math.isfinite(x) for x in v):
                raise ValueError('Expected finite XYZ offsets')
        if not (0 < self.speed <= 1 and 125 <= self.tip_angle_deg <= 180
                and math.isfinite(self.early_y_m)):
            raise ValueError('Invalid speed, tilt angle or early Y offset')
        if type(self.cycles) is not int or self.cycles < 1:
            raise ValueError('cycles must be a positive integer')
        for ms in (self.tip_ms, self.entry_ms, self.half_ms, self.pause_ms):
            if type(ms) is not int or ms <= 0 or ms % 10:
                raise ValueError('Durations must be positive multiples of 10 ms')


def read_profile(path):
    path = Path(path)
    values = yaml.safe_load(path.read_text())
    if isinstance(values, dict) and set(values) == {'profile'}:
        path = path.parent / values['profile']
        values = yaml.safe_load(path.read_text())
    return path.parent, Profile(**values)


def fingerprint(profile, source):
    recipe = json.dumps(asdict(profile), sort_keys=True, allow_nan=False).encode()
    return hashlib.sha256(recipe + source).hexdigest()


def write_motion(directory, profile, source, data):
    import rosbag2_py as bag
    from rclpy.serialization import serialize_message
    from std_msgs.msg import String
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    target = directory / profile.trajectory
    target.parent.mkdir(parents=True, exist_ok=True)
    meta = data.copy()
    msg = JointTrajectory(joint_names=meta.pop('joint_names'))
    msg.header.frame_id = meta['frame']
    width = len(msg.joint_names)
    times = meta.pop('time_from_start_ns')
    arrays = {key: meta.pop(key) for key in FIELDS}
    if len(times) != meta['point_count'] or any(len(a) != width*len(times) for a in arrays.values()):
        raise ValueError('Invalid trajectory dimensions')
    for i, ns in enumerate(times):
        point = JointTrajectoryPoint()
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(ns, NS)
        for key, values in arrays.items():
            setattr(point, key, values[i*width:(i+1)*width])
        msg.points.append(point)
    raw = serialize_message(msg)
    info = dict(parameters=meta, inputs_sha256=fingerprint(profile, source),
                trajectory_sha256=hashlib.sha256(raw).hexdigest())
    metadata = String(data=json.dumps(info, allow_nan=False, sort_keys=True))
    # rosbag2 writes a directory. Publish the self-contained file only after round-trip validation.
    with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
        folder = Path(tmp) / 'bag'
        writer = bag.SequentialWriter()
        writer.open(bag.StorageOptions(uri=str(folder), storage_id='mcap'), bag.ConverterOptions('cdr', 'cdr'))
        try:
            for i, (topic, kind, payload) in enumerate([
                (META_TOPIC, 'std_msgs/msg/String', serialize_message(metadata)),
                (PATH_TOPIC, 'trajectory_msgs/msg/JointTrajectory', raw),
            ], 1):
                writer.create_topic(bag.TopicMetadata(id=i, name=topic, type=kind, serialization_format='cdr'))
                writer.write(topic, payload, i)
        finally:
            writer.close()
        candidate, = folder.glob('*.mcap')
        if read_motion(directory, profile, candidate) != data:
            raise ValueError('MCAP round-trip mismatch')
        candidate.replace(target)


def read_motion(directory, profile, candidate=None):
    expected = fingerprint(profile, (directory / profile.source).read_bytes())
    return _read_mcap(candidate or directory / profile.trajectory, expected)


def read_base(path):
    return _read_mcap(path, None)


def _read_mcap(path, expected):
    import rosbag2_py as bag
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    from trajectory_msgs.msg import JointTrajectory

    if not path.is_file():
        raise FileNotFoundError(path)
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path), storage_id='mcap'), bag.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if types != {META_TOPIC: 'std_msgs/msg/String', PATH_TOPIC: 'trajectory_msgs/msg/JointTrajectory'}:
        raise ValueError('Unexpected motion topics')
    messages = {}
    while reader.has_next():
        topic, payload, _ = reader.read_next()
        if topic in messages:
            raise ValueError(f'Duplicate message on {topic}')
        messages[topic] = payload
    info = json.loads(deserialize_message(messages[META_TOPIC], String).data)
    if expected is None and info['inputs_sha256'] is not None:
        raise ValueError('Expected a base MCAP. Load a derived motion through its YAML profile')
    if info['inputs_sha256'] != expected:
        raise ValueError('Profile or source changed. Regenerate the pour MCAP')
    raw = messages[PATH_TOPIC]
    if hashlib.sha256(raw).hexdigest() != info['trajectory_sha256']:
        raise ValueError('Trajectory checksum mismatch')
    msg = deserialize_message(raw, JointTrajectory)
    data = info['parameters']
    if msg.header.frame_id != data['frame'] or len(msg.points) != data['point_count']:
        raise ValueError('Inconsistent MCAP frame or point count')
    data['joint_names'] = msg.joint_names
    data['time_from_start_ns'] = []
    for key in FIELDS:
        data[key] = []
    for point in msg.points:
        stamp = point.time_from_start
        data['time_from_start_ns'].append(stamp.sec * NS + stamp.nanosec)
        for key in FIELDS:
            values = getattr(point, key)
            if len(values) != len(msg.joint_names):
                raise ValueError(f'Invalid {key} width')
            data[key].extend(values)
    return data
