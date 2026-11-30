#!/usr/bin/env python3
"""Record source sites for ROS graph, launch, executors and bounded queues.

This is a syntactic inventory of the candidate source, not a claim that every
endpoint is active at once or a substitute for runtime graph introspection.
Dynamic names, parameters and conditionals remain expressions for review.
"""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

KINDS={'create_publisher':'publisher','create_subscription':'subscription',
 'create_service':'service','create_client':'client', 'ActionServer':'action_server',
 'ActionClient':'action_client','create_timer':'timer','create_guard_condition':'guard',
 'MultiThreadedExecutor':'executor','SingleThreadedExecutor':'executor',
 'EventsExecutor':'executor','ReentrantCallbackGroup':'callback_group',
 'MutuallyExclusiveCallbackGroup':'callback_group','Queue':'queue',
 'deque':'deque','DeclareLaunchArgument':'launch_argument',
 'IncludeLaunchDescription':'launch_include','Node':'node_constructor'}


def inventory(root):
    sites=[]; parsed=[];errors=[];lifecycle=[]
    for path in sorted((root/'src').rglob('*.py')):
        if '/test/' in str(path):continue
        rel=str(path.relative_to(root));text=path.read_text()
        try:tree=ast.parse(text)
        except SyntaxError as exc:errors.append({'file':rel,'error':str(exc)});continue
        parsed.append({'file':rel,'sha256':hashlib.sha256(text.encode()).hexdigest()})
        for n in ast.walk(tree):
            if isinstance(n,ast.ClassDef) and any('LifecycleNode' in ast.unparse(b) for b in n.bases):
                lifecycle.append({'file':rel,'line':n.lineno,'class':n.name})
            if not isinstance(n,ast.Call):continue
            name=n.func.attr if isinstance(n.func,ast.Attribute) else n.func.id if isinstance(n.func,ast.Name) else ''
            if name not in KINDS:continue
            sites.append({'kind':KINDS[name],'file':rel,'line':n.lineno,
              'call':ast.unparse(n.func),'args':[ast.unparse(a) for a in n.args],
              'keywords':{k.arg or '**':ast.unparse(k.value) for k in n.keywords}})
    packages=[]
    for path in sorted((root/'src').glob('*/package.xml')):
        x=ET.fromstring(path.read_text())
        packages.append({'name':x.findtext('name'),'version':x.findtext('version'),
           'dependencies':[{'kind':e.tag,'name':e.text.strip()} for e in x
                           if e.tag.endswith('depend') and e.text]})
    interfaces=[]
    for ext in ('msg','srv','action'):
        for p in sorted((root/'src/mongla_interfaces'/ext).glob('*.'+ext)):
            data=p.read_bytes()
            interfaces.append({'file':str(p.relative_to(root)),'sha256':hashlib.sha256(data).hexdigest(),
                               'definition':data.decode()})
    git=lambda *a:subprocess.check_output(['git','-C',str(root),*a],text=True).strip()
    return {'scope':'Syntactic inventory; expressions are not resolved launch instances',
            'head':git('rev-parse','HEAD'),'index_tree':git('write-tree'),
            'parsed_production_python_files':parsed,'parse_errors':errors,
            'packages':packages,'sites':sites,'lifecycle_node_classes':lifecycle,
            'interfaces':interfaces}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('workspace',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();a.output.write_text(json.dumps(inventory(a.workspace.resolve()),indent=2)+'\n')
