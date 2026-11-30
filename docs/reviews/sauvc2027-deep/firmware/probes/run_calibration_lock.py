#!/usr/bin/env python3
from pathlib import Path
import argparse,hashlib,json,subprocess,tempfile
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
    filename=source/'src/tasks/task_control_loop.cpp'
    text=filename.read_text()
    excerpt=text[text.index('struct LoopIn {'):text.index('// Mode → body-axis demands')]
    with tempfile.TemporaryDirectory(prefix='cal-lock-') as directory:
        temporary=Path(directory)
        (temporary/'loop_input_snapshot.inc').write_text(excerpt)
        command=['g++','-std=c++17','-O0','-g','-Wno-address-of-packed-member',
                 '-I'+str(temporary),'-I'+str(shim),'-I'+str(source/'include'),
                 '-I'+str(source/'src'),'-I'+str(source/'shared'),
                 str(here/'calibration_lock.cpp'),str(source/'src/control/mixer.cpp'),
                 str(source/'src/control/thrust_trim.cpp'),'-o',str(temporary/'probe')]
        build=subprocess.run(command,capture_output=True,text=True)
        (here/(name+'-cal-lock-compile.log')).write_text(build.stdout+build.stderr)
        build.check_returncode()
        run=subprocess.run([str(temporary/'probe')],capture_output=True,text=True,check=True)
        row=json.loads(run.stdout)
        row.update(source_tree=name,source_file='src/tasks/task_control_loop.cpp',
                   source_sha256=hashlib.sha256(filename.read_bytes()).hexdigest(),
                   excerpt_sha256=hashlib.sha256(excerpt.encode()).hexdigest(),compile_command=command)
        rows.append(row);print(json.dumps(row))
(here/'calibration_lock_results.json').write_text(json.dumps(rows,indent=2)+'\n')
