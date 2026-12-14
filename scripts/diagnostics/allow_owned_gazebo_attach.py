#!/usr/bin/env python3
"""Process-scoped opt-in ptracer permission, then exec only the pinned SDK server."""
import argparse,ctypes,hashlib,json,os,sys
from pathlib import Path
SDK=Path('/opt/ros/jazzy/lib/ros_gz_sim/gzserver')
CONTROL_BRIDGE=Path('/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge')

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--owner-pid',type=int,required=True)
    parser.add_argument('--role',choices=('sdk','control_bridge'),default='sdk')
    parser.add_argument('command',nargs=argparse.REMAINDER);args=parser.parse_args()
    command=args.command[1:] if args.command[:1]==['--'] else args.command
    executable=SDK if args.role=='sdk' else CONTROL_BRIDGE
    if sys.platform!='linux' or args.owner_pid<=1 or not command or Path(command[0]).resolve()!=executable.resolve():
        parser.error('only the pinned Linux executable with an ancestor owner is permitted')
    ancestor=os.getppid();seen=set()
    while ancestor>1 and ancestor not in seen and ancestor!=args.owner_pid:
        seen.add(ancestor);fields=Path(f'/proc/{ancestor}/stat').read_text().rsplit(')',1)[1].split();ancestor=int(fields[1])
    if ancestor!=args.owner_pid:parser.error('diagnostic owner is not an actual ancestor')
    if args.role=='control_bridge' and '__node:=gazebo_bridge' not in command:
        os.execv(str(executable),[str(executable)]+command[1:])
    libc=ctypes.CDLL(None,use_errno=True)
    if libc.prctl(0x59616d61,args.owner_pid,0,0,0)!=0:raise OSError(ctypes.get_errno(),'PR_SET_PTRACER owner failed')
    fields=Path('/proc/self/stat').read_text().rsplit(')',1)[1].split()
    marker='PANDA_GAZEBO_ATTACHABLE' if args.role=='sdk' else 'PANDA_CONTROL_BRIDGE_ATTACHABLE'
    print(marker+' '+json.dumps(dict(pid=os.getpid(),pgid=os.getpgrp(),owner_pid=args.owner_pid,
        start_ticks=int(fields[19]),executable=str(executable.resolve()),
        sha256=hashlib.sha256(executable.read_bytes()).hexdigest())),flush=True)
    os.execv(str(executable),[str(executable)]+command[1:])
if __name__=='__main__':main()
