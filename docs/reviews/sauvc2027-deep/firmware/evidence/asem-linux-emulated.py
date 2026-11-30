#!/usr/bin/env python3
import os,sys
q='/workspace/scratch/d72739b25af0/audit_deep_20261201/firmware/toolchains/qemu-user/root/usr/bin/qemu-i386-static'
a='/workspace/scratch/d72739b25af0/audit_deep_20261201/firmware/toolchains/asem51-linux/asem51/asem'
os.execv(q,[q,a]+[os.path.abspath(x) for x in sys.argv[1:]])
