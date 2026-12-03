"""Independent launches retain independent immutable node files through respawn."""
import sys
import types
from pathlib import Path
import yaml
from mongla_runtime import launch_defaults as ld

def test_second_launch_cannot_replace_first_launch_respawn_parameters(tmp_path,monkeypatch):
    class Action:
        def __init__(self,*args,**kwargs): self.args=args; self.kwargs=kwargs
    actions=types.ModuleType('launch.actions')
    actions.LogInfo=actions.SetEnvironmentVariable=Action
    ros=types.ModuleType('launch_ros.actions');ros.SetParametersFromFile=Action
    monkeypatch.setitem(sys.modules,'launch.actions',actions)
    monkeypatch.setitem(sys.modules,'launch_ros.actions',ros)
    monkeypatch.setattr('tempfile.gettempdir',lambda:str(tmp_path))
    first=tmp_path/'first.yaml';second=tmp_path/'second.yaml'
    first.write_text('nodes:\n  mongla_manager:\n    vision.kp_yaw: 17.0\n')
    second.write_text('nodes:\n  mongla_manager:\n    vision.kp_yaw: 91.0\n')
    monkeypatch.setenv(ld.ENV,str(first));a=ld.node_actions()
    path_a=Path(a[-1].args[0]); original=path_a.read_bytes()
    monkeypatch.setenv(ld.ENV,str(second));b=ld.node_actions()
    path_b=Path(b[-1].args[0])
    assert path_a != path_b
    # A later process/respawn reads the retained path, not an in-memory dict.
    assert path_a.read_bytes()==original
    assert yaml.safe_load(path_a.read_text())['mongla_manager']['ros__parameters']['vision.kp_yaw']==17
    assert yaml.safe_load(path_b.read_text())['mongla_manager']['ros__parameters']['vision.kp_yaw']==91
