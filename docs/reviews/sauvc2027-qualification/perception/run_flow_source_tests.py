"""Exercise production flow methods without pretending to launch ROS.

Message classes are import-only stubs; callbacks receive explicit test records.
The production callback, clock conversion and floor geometry run unchanged.
"""
import pathlib
import sys
import types

root = pathlib.Path(sys.argv[1]).resolve()
for path in (root / 'src').iterdir():
    if (path / path.name).is_dir():
        sys.path.insert(0, str(path))
for package, names in {
    'sensor_msgs': ['Image'],
    'std_msgs': ['String'],
    'geometry_msgs': ['Vector3Stamped'],
    'mongla_interfaces': ['MonglaState'],
    'nav_msgs': ['Odometry'],
}.items():
    parent = types.ModuleType(package)
    child = types.ModuleType(package + '.msg')
    for name in names:
        setattr(child, name, type(name, (), {'__slots__': ()}))
    parent.msg = child
    sys.modules[package] = parent
    sys.modules[package + '.msg'] = child
print('Source callback test with message imports stubbed; no DDS or hardware execution.')
import pytest
raise SystemExit(pytest.main(['-q', *sys.argv[2:]]))
