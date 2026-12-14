"""Linux-native hot logging; only a closed owned writer can produce an archive."""
from hashlib import sha256
from pathlib import Path
import re
import tempfile

POLICY = 'linux_native_closed_writer_capture_log_v1'
NATIVE_FILESYSTEMS = frozenset(('ext2','ext3','ext4','tmpfs','overlay','xfs','btrfs','zfs'))


def filesystem_at(path, mountinfo=None):
    path=Path(path).resolve()
    text=Path('/proc/self/mountinfo').read_text() if mountinfo is None else mountinfo
    candidates=[]
    for line in text.splitlines():
        left,separator,right=line.partition(' - ')
        if not separator:continue
        fields=left.split();details=right.split()
        if len(fields)<5 or not details:continue
        mount=Path(re.sub(r'\\([0-7]{3})',lambda value:chr(int(value[1],8)),fields[4]))
        if path.is_relative_to(mount):candidates.append((len(mount.parts),details[0]))
    if not candidates:raise ValueError('capture log filesystem could not be identified')
    return max(candidates)[1]


class NativeCaptureLog:
    def __init__(self, destination, *, temporary_root=Path('/tmp')):
        self.destination=Path(destination)
        self.temporary_root=Path(temporary_root)
        self.path=None
        self.stream=None
        self.directory=None
        self.writer_stopped=False
        self.report=dict(policy=POLICY,verified=False,errors=[],retries_added=0,
                         writer_group_closed=False,writer_stream_closed=False,copy_after_close=False)

    def __enter__(self):
        kind=filesystem_at(self.temporary_root)
        if kind not in NATIVE_FILESYSTEMS:raise ValueError('capture hot log requires a Linux-native filesystem')
        if self.destination.exists():raise ValueError('capture log archive cannot be overwritten')
        self.directory=Path(tempfile.mkdtemp(prefix='panda_capture_log_',dir=self.temporary_root))
        self.path=self.directory/'launch.log'
        self.stream=self.path.open('w',encoding='utf-8')
        self.report.update(filesystem_type=kind,hot_log_path=str(self.path),archive_path=str(self.destination))
        return self

    def confirm_writer_stopped(self, verified):
        if type(verified) is not bool:raise ValueError('writer closure requires a boolean observation')
        self.writer_stopped=verified

    @property
    def read_path(self):
        archived=self.report.get('archive_sha256')
        return self.destination if archived and archived==self.report.get('hot_log_sha256') else self.path

    def __exit__(self, exception_type, exception, traceback):
        try:
            self.stream.close()
            self.report['writer_stream_closed']=True
            self.report['writer_group_closed']=self.writer_stopped
            if not self.writer_stopped:raise RuntimeError('owned writer group closure not confirmed; hot log retained')
            data=self.path.read_bytes()
            self.report.update(copy_after_close=True,hot_log_sha256=sha256(data).hexdigest(),bytes=len(data))
            with self.destination.open('xb') as archive:
                archive.write(data)
            actual=self.destination.read_bytes()
            self.report['archive_sha256']=sha256(actual).hexdigest()
            if actual!=data:raise ValueError('closed capture log archive differs from hot log')
            if self.directory.resolve().parent!=self.temporary_root.resolve() or not self.directory.name.startswith('panda_capture_log_'):
                raise ValueError('owned capture temporary directory identity differs')
            self.path.unlink()
            self.directory.rmdir()
            self.report['temporary_removed']=True
            self.report['verified']=True
        except Exception as error:
            self.report['verified']=False
            self.report['temporary_removed']=False
            self.report['errors'].append(type(error).__name__+': '+str(error))
        return False


def readback_errors(report, archive):
    try:
        if (not isinstance(report,dict) or report.get('policy')!=POLICY or report.get('verified') is not True
                or report.get('errors')!=[] or type(report.get('retries_added')) is not int or report['retries_added']!=0
                or report.get('filesystem_type') not in NATIVE_FILESYSTEMS
                or any(report.get(key) is not True for key in ('writer_group_closed','writer_stream_closed','copy_after_close','temporary_removed'))
                or type(report.get('bytes')) is not int or report['bytes']!=len(archive)
                or report.get('hot_log_sha256')!=sha256(archive).hexdigest()
                or report.get('archive_sha256')!=sha256(archive).hexdigest()):
            raise ValueError('native hot log/closed-writer archive evidence differs')
        return []
    except (ValueError,TypeError) as error:
        return ['capture log storage: '+str(error)]
