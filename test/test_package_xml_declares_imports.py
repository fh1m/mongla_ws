"""Every package declares, in package.xml, what its code imports.

`rosdep install --from-paths src` reads package.xml and nothing else, so an
import a package does not declare is a module a blank card never gets, and the
first sign of it is an ImportError on the vehicle. Kutum's `setup.sh` happens
to install most of these by hand today; this keeps package.xml true on its own.

pymavlink is the one deliberate exception: it has no rosdep key, and it is
pinned in requirements.txt and kutum/requirements.txt.
"""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGES = ['mongla_batighor', 'mongla_control', 'mongla_localization', 'mongla_manager',
            'mongla_planner', 'mongla_runtime', 'mongla_vision']
ROSDEP_KEY = {'numpy': 'python3-numpy', 'cv2': 'python3-opencv', 'yaml': 'python3-yaml',
              'serial': 'python3-serial', 'PIL': 'python3-pil', 'scipy': 'python3-scipy'}
ROS_PACKAGES = {'rclpy', 'std_msgs', 'sensor_msgs', 'geometry_msgs', 'nav_msgs',
                'vision_msgs', 'tf2_ros', 'cv_bridge', 'rcl_interfaces',
                'builtin_interfaces', 'diagnostic_msgs', 'visualization_msgs',
                'action_msgs', 'ament_index_python', 'launch', 'launch_ros',
                'foxglove_msgs', 'tf2_geometry_msgs', 'rosbag2_py'}
IMPORT = re.compile(r'^\s*(?:import|from)\s+([A-Za-z_][A-Za-z0-9_]*)', re.M)
# A test that skips when a package is absent still needs it declared.
SKIP = re.compile(r"importorskip\(\s*['\"]([A-Za-z_][A-Za-z0-9_]*)")


def _imports(pkg, where=(None, 'launch')):
    """Imports in the package's module and its launch files (issue #388: a
    launch file's import is a runtime import too)."""
    found = set()
    for sub in where:
        base = ROOT / 'src' / pkg / (sub or pkg)
        for py in base.rglob('*.py') if base.is_dir() else ():
            text = py.read_text(encoding='utf-8')
            found |= set(IMPORT.findall(text)) | set(SKIP.findall(text))
    return found


def _declared(pkg, tags=r'(?:exec_)?depend'):
    xml = (ROOT / 'src' / pkg / 'package.xml').read_text()
    return set(re.findall(rf'<{tags}>([^<]+)</', xml))


def _needed(imported):
    need = {ROSDEP_KEY[m] for m in imported if m in ROSDEP_KEY}
    return need | (imported & ROS_PACKAGES)


def test_every_import_is_declared():
    missing = []
    for pkg in PACKAGES:
        imported = _imports(pkg)
        assert imported, f'{pkg}: parsed no imports -- the pattern broke'
        need = _needed(imported)
        missing += [f'{pkg}: {k}' for k in sorted(need - _declared(pkg))]
    assert not missing, ('imported but not in package.xml, so rosdep never installs '
                         'it:\n  ' + '\n  '.join(missing))


# A test import that is optional on purpose, with the reason. Declaring it
# would undo the decision the test exists to hold.
OPTIONAL_IN_TESTS = {
    ('mongla_vision', 'cv_bridge'):
        'retired from the package (test_image_msg.py); compared only where it still imports',
}


def test_every_test_import_is_declared():
    """A test's import is a test_depend (issue #332): without it a clean
    rosdep install skips the package and the module silently skips."""
    missing = []
    for pkg in PACKAGES:
        need = _needed(_imports(pkg, ('test',))) - _needed(_imports(pkg))
        need -= {k for (p, k) in OPTIONAL_IN_TESTS if p == pkg}
        missing += [f'{pkg}: {k}' for k in sorted(need - _declared(pkg, r'(?:test_|exec_)?depend'))]
    assert not missing, ('imported by tests but not declared:\n  ' + '\n  '.join(missing))


def test_the_packages_can_be_built_in_some_order():
    """colcon refuses the whole workspace on a cycle, and nothing but a clean
    build says so: an incremental build on a dev box orders around it
    (mongla_batighor -> planner -> manager -> batighor, caught only by CI)."""
    graph = {x.parent.name: {d for d in _declared(x.parent.name) if (ROOT / 'src' / d).is_dir()}
             for x in (ROOT / 'src').glob('*/package.xml')}
    assert len(graph) >= 8, f'found only {sorted(graph)}'
    while True:
        ready = [p for p, deps in graph.items() if not deps & set(graph)]
        if not ready:
            break
        for p in ready:
            del graph[p]
    assert not graph, 'a dependency cycle among: ' + ', '.join(
        f'{p} -> {sorted(d & set(graph))}' for p, d in sorted(graph.items()))
