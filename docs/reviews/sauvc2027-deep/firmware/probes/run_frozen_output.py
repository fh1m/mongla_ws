#!/usr/bin/env python3
"""Compile whole output-task TU against deterministic, explicitly mocked I/O."""
from pathlib import Path
import argparse,hashlib,json,subprocess,sys

here=Path(__file__).resolve().parent
root=here.parent
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--main',type=Path,default=root/'worktrees/hengla-main')
parser.add_argument('--recovered',type=Path,default=root/'worktrees/hengla-recovered')
args=parser.parse_args()
shim=args.recovered.resolve()/'test/host/shim'
rows=[]
for name,checkout in (('hengla-main',args.main),('hengla-recovered',args.recovered)):
    source=checkout.resolve()
    binary=here/('frozen-output-'+name)
    command=['g++','-std=c++17','-O0','-g','-Wno-address-of-packed-member',
             '-I'+str(shim),'-I'+str(source/'include'),'-I'+str(source/'src'),
             '-I'+str(source/'shared'),'-I'+str(source/'lib/mavlink'),
             str(here/'frozen_output.cpp'),'-o',str(binary)]
    build=subprocess.run(command,capture_output=True,text=True)
    (here/(name+'-compile.log')).write_text(build.stdout+build.stderr)
    if build.returncode:
        print(build.stderr);sys.exit(build.returncode)
    for scenario in ('control_producer_frozen','mutex_loss'):
        run=subprocess.run([str(binary),scenario],capture_output=True,text=True,check=True)
        row=json.loads(run.stdout)
        row.update(source_tree=name,source_file='src/tasks/task_dshot_rmt.cpp',
                   source_sha256=hashlib.sha256((source/'src/tasks/task_dshot_rmt.cpp').read_bytes()).hexdigest(),
                   compile_command=command,compile_exit_code=build.returncode)
        rows.append(row);print(json.dumps(row))
(here/'frozen_output_results.json').write_text(json.dumps(rows,indent=2)+'\n')
