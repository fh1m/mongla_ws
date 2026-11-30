"""Run camera methods with ROS imports/message constructors stubbed, no DDS."""
import importlib.machinery
from pathlib import Path
import sys
import types

root = Path(sys.argv[1]).resolve()
for p in (root / 'src').iterdir():
    if (p / p.name).is_dir():
        sys.path.insert(0, str(p))


def module(name):
    m = types.ModuleType(name)
    m.__spec__ = importlib.machinery.ModuleSpec(name, loader=None)
    sys.modules[name] = m
    if '.' in name:
        parent, child = name.rsplit('.', 1)
        setattr(sys.modules[parent], child, m)
    return m


class Message:
    def __init__(self, **kw):
        self.__dict__.update(kw)


for pkg, sub, names in (
    ('sensor_msgs', 'msg', ('CameraInfo', 'CompressedImage', 'Image')),
    ('std_msgs', 'msg', ('Header', 'String', 'Float32', 'Int32')),
    ('std_srvs', 'srv', ('SetBool',)),
    ('launch', 'actions', ('ExecuteProcess', 'LogInfo', 'RegisterEventHandler', 'TimerAction')),
):
    module(pkg)
    m = module(pkg + '.' + sub)
    for name in names:
        setattr(m, name, type(name, (Message,), {'__slots__': ()}))
module('launch.event_handlers').OnProcessExit = Message
sys.modules['std_srvs.srv'].SetBool.Request = Message
sys.modules['std_srvs.srv'].SetBool.Response = Message

r = module('rclpy')
r.ok = lambda: True
module('rclpy.node').Node = type('Node', (), {})


class Time:
    def __init__(self, *, seconds=0, nanoseconds=0):
        self.seconds, self.nanoseconds = seconds, nanoseconds

    def to_msg(self):
        return types.SimpleNamespace(sec=self.seconds, nanosec=self.nanoseconds)


module('rclpy.time').Time = Time
q = module('rclpy.qos')
q.QoSProfile = Message
q.HistoryPolicy = types.SimpleNamespace(KEEP_LAST=1)
q.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1, RELIABLE=2)
q.DurabilityPolicy = types.SimpleNamespace(VOLATILE=1, TRANSIENT_LOCAL=2)

print('Production camera source methods with ROS imports/constructors stubbed; no DDS or hardware.')
import pytest
raise SystemExit(pytest.main(['-q', *sys.argv[2:]]))
