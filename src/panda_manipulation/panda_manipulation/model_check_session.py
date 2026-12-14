"""One immutable robot model per generation. Each request still reads a fresh private scene."""
from hashlib import sha256
from contextvars import ContextVar
import os
from pathlib import Path
import select
import subprocess
import time


_current=ContextVar('readonly_model_session',default=None)


def bound_checker(binary,params):
    s=_current.get()
    if s is not None and not hasattr(binary,'check') and Path(binary).resolve()==s.binary:
        if Path(params).resolve()!=s.params:raise ValueError('live checker parameters differ')
        return s
    return binary


class GenerationSession:
    @classmethod
    def from_install(cls,params,root):
        from ament_index_python.packages import get_package_prefix
        binary=Path(get_package_prefix('panda_manipulation_cpp'))/'lib/panda_manipulation_cpp/check_loaded_endpoint'
        if not binary.is_file():raise FileNotFoundError('installed check_loaded_endpoint not found: '+str(binary))
        return cls(binary,params,root)

    def __init__(self,binary,params,root):
        self.root=Path(root).resolve();self.params=Path(params).resolve();self.binary=Path(binary).resolve()
        self.params_sha=sha256(self.params.read_bytes()).digest();self.process=None;self.log=None;self.jobs=0;self.buffer=b''

    def _line(self,expected,timeout):
        deadline=time.monotonic()+timeout
        while True:
            while b'\n' in self.buffer:
                line,self.buffer=self.buffer.split(b'\n',1)
                if line==expected:return
                if line.startswith(b'GENERATION_'):raise ValueError('generation response identity differs')
            wait=deadline-time.monotonic()
            if wait<=0 or not select.select([self.process.stdout],[],[],wait)[0]:raise TimeoutError('generation checker timed out')
            block=os.read(self.process.stdout.fileno(),4096)
            if not block:raise RuntimeError('generation checker exited before reply')
            self.buffer+=block
            if len(self.buffer)>262144:raise ValueError('unbounded generation output')

    def __enter__(self):
        self.log=(self.root/'generation_session.log').open('xb')
        try:
            env=dict(os.environ,ROS_AUTOMATIC_DISCOVERY_RANGE='OFF')
            for key in ('ROS_STATIC_PEERS','ROS_LOCALHOST_ONLY'):env.pop(key,None)
            self.process=subprocess.Popen([str(self.binary),'--generation-session',str(self.root),'--ros-args','--params-file',str(self.params)],
                stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,bufsize=0,env=env)
            self._line(b'GENERATION_READY',10.)
        except BaseException:
            self.close(False);raise
        return self

    def check(self,params,directory,listing,log,mode,timeout):
        d=Path(directory).resolve();rel=d.relative_to(self.root);parts=(str(rel),listing.name,log.name,mode or 'none')
        if (self.jobs>=32 or any(any(c.isspace() for c in p) for p in parts) or listing.parent.resolve()!=d or
                log.parent.resolve()!=d or log.exists() or Path(params).resolve()!=self.params or
                sha256(self.params.read_bytes()).digest()!=self.params_sha):raise ValueError('unbound generation query')
        self.process.stdin.write((' '.join(parts)+'\n').encode());self._line(f'GENERATION_DONE {self.jobs}'.encode(),timeout)
        self.jobs+=1

    def close(self,success):
        p=self.process
        try:
            if p is not None:
                if p.poll() is None and success:
                    p.stdin.write(b'STOP\n')
                    if p.wait(timeout=5.)!=0:raise RuntimeError('generation checker did not exit cleanly')
                elif success:raise RuntimeError('generation checker died early')
        finally:
            if p is not None:
                if p.poll() is None:p.kill()
                p.wait();p.stdin.close();p.stdout.close()
            if self.log is not None:self.log.close()

    def bind(self):
        if _current.get() is not None:raise ValueError('another model session is bound')
        self.__enter__();self.token=_current.set(self)

    def unbind(self,success):
        _current.reset(self.token);self.close(success)

    def __exit__(self,kind,*_):self.close(kind is None)
