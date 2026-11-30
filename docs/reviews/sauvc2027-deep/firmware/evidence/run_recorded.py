#!/usr/bin/env python3
from pathlib import Path
import datetime,json,os,subprocess,sys,time
root=Path(__file__).resolve().parent
name,cwd,*command=sys.argv[1:]
log=root/'logs'/(name+'.log')
start=datetime.datetime.now(datetime.timezone.utc).isoformat();tick=time.monotonic()
env=os.environ.copy();env['PLATFORMIO_CORE_DIR']=str(root/'toolchains/pio-core')
with log.open('wb') as handle:
 result=subprocess.run(command,cwd=cwd,env=env,stdout=handle,stderr=subprocess.STDOUT)
record={'job':name,'cwd':cwd,'command':command,'environment_overrides':{'PLATFORMIO_CORE_DIR':env['PLATFORMIO_CORE_DIR']},'start_utc':start,'end_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'elapsed_seconds':round(time.monotonic()-tick,3),'exit_code':result.returncode,'log':str(log.relative_to(root))}
(root/'logs'/(name+'.json')).write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps(record));sys.exit(result.returncode)
