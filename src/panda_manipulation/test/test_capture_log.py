"""Real temporary-file behavior; no robot, ROS graph or physical acceptance."""
import ast
from copy import deepcopy
import errno
from pathlib import Path
import pytest
from panda_manipulation.capture_log import NativeCaptureLog,filesystem_at,readback_errors,POLICY


def discard(log):
    if log.path.exists():log.path.unlink()
    if log.directory.exists():log.directory.rmdir()


def test_longest_mount_controls_filesystem_and_escaped_paths_are_supported():
    data='1 0 1:1 / / rw - ext4 /dev/sdd rw\n2 1 0:3 / /mnt/c rw - 9p C rw\n3 1 0:4 / /tmp/with\\040space rw - tmpfs tmpfs rw\n'
    assert filesystem_at('/tmp/hot',data)=='ext4'
    assert filesystem_at('/mnt/c/repo',data)=='9p'
    assert filesystem_at('/tmp/with space/log',data)=='tmpfs'
    with pytest.raises(ValueError):filesystem_at('/tmp','malformed')


def test_archive_is_absent_while_live_then_matches_closed_native_log(tmp_path):
    destination=tmp_path/'launch.log'
    with NativeCaptureLog(destination) as log:
        live=log.path
        log.stream.write('source startup\n');log.stream.flush()
        assert live.read_text()=='source startup\n' and not destination.exists()
        log.confirm_writer_stopped(True)
    assert destination.read_bytes()==b'source startup\n' and not live.exists() and not log.directory.exists()
    assert log.read_path==destination and not readback_errors(log.report,destination.read_bytes())


def test_unknown_writer_never_produces_archive_and_keeps_hot_evidence(tmp_path):
    destination=tmp_path/'launch.log'
    with NativeCaptureLog(destination) as log:log.stream.write('partial\n')
    assert not log.report['verified'] and not destination.exists() and log.path.read_text()=='partial\n'
    assert not log.report['writer_group_closed'] and log.read_path==log.path
    assert readback_errors(log.report,b'partial\n')
    discard(log)


def test_unexpected_body_error_is_not_suppressed_or_promoted(tmp_path):
    destination=tmp_path/'launch.log'
    with pytest.raises(RuntimeError,match='body failure'):
        with NativeCaptureLog(destination) as log:
            log.stream.write('failure evidence\n');log.confirm_writer_stopped(True)
            raise RuntimeError('body failure')
    assert log.report['verified'] and destination.read_text()=='failure evidence\n'


@pytest.mark.parametrize('fault',['archive_open','archive_read','mismatch','existing_race'])
def test_copy_and_verification_failures_are_retained_without_retry_or_overwrite(tmp_path,monkeypatch,fault):
    destination=tmp_path/'launch.log'
    original_open=Path.open;original_read=Path.read_bytes;attempts=[]
    def open_file(path,*args,**kwargs):
        if path==destination and args and args[0]=='xb':
            attempts.append('archive_open')
            if fault=='archive_open':raise OSError(errno.ENOSPC,'unit no space')
        return original_open(path,*args,**kwargs)
    def read_file(path,*args,**kwargs):
        if path==destination:
            attempts.append('archive_read')
            if fault=='archive_read':raise OSError(errno.EIO,'unit read failed')
            if fault=='mismatch':return b'not the original'
        return original_read(path,*args,**kwargs)
    monkeypatch.setattr(Path,'open',open_file);monkeypatch.setattr(Path,'read_bytes',read_file)
    with NativeCaptureLog(destination) as log:
        log.stream.write('original bytes\n');log.confirm_writer_stopped(True)
        if fault=='existing_race':destination.write_bytes(b'other owner')
    assert log.report['verified'] is False and log.report['errors'] and log.report['retries_added']==0
    assert log.path.read_text()=='original bytes\n' and log.read_path==log.path
    assert attempts.count('archive_open')==1
    if fault=='existing_race':assert original_read(destination)==b'other owner'
    discard(log)


def test_stream_close_failure_retains_live_evidence(tmp_path):
    with NativeCaptureLog(tmp_path/'launch.log') as log:
        stream=log.stream;stream.write('unclosed');stream.flush()
        class Broken:
            def close(self):raise OSError(errno.EIO,'unit close failed')
        log.stream=Broken();log.confirm_writer_stopped(True)
    assert not log.report['verified'] and not log.report['writer_stream_closed']
    assert not log.destination.exists() and log.path.read_text()=='unclosed'
    stream.close();discard(log)


def test_cleanup_failure_still_keeps_a_verified_byte_copy_available_but_fails_policy(tmp_path,monkeypatch):
    original=Path.rmdir
    def reject(path):
        if path.name.startswith('panda_capture_log_'):raise OSError(errno.EACCES,'unit directory retained')
        return original(path)
    monkeypatch.setattr(Path,'rmdir',reject)
    with NativeCaptureLog(tmp_path/'launch.log') as log:
        log.stream.write('archived');log.confirm_writer_stopped(True)
    assert log.report['verified'] is False and log.read_path==log.destination
    assert log.destination.read_text()=='archived' and readback_errors(log.report,b'archived')
    original(log.directory)


def test_windows_backed_temp_or_existing_archive_fails_before_allocating(tmp_path,monkeypatch):
    import panda_manipulation.capture_log as module
    monkeypatch.setattr(module,'filesystem_at',lambda *args:'9p')
    with pytest.raises(ValueError,match='Linux-native'):
        with NativeCaptureLog(tmp_path/'log'):pytest.fail('entered')
    monkeypatch.setattr(module,'filesystem_at',lambda *args:'ext4')
    destination=tmp_path/'log';destination.write_text('keep')
    with pytest.raises(ValueError,match='overwritten'):
        with NativeCaptureLog(destination):pytest.fail('entered')
    assert destination.read_text()=='keep'


@pytest.mark.parametrize('field,value',[('verified',False),('writer_group_closed',False),('writer_stream_closed',False),
    ('copy_after_close',False),('temporary_removed',False),('retries_added',False),('bytes',True),('filesystem_type','9p'),
    ('hot_log_sha256','a'*64),('archive_sha256','a'*64),('policy','unknown')])
def test_source_archive_replay_rejects_missing_or_changed_storage_proof(tmp_path,field,value):
    with NativeCaptureLog(tmp_path/'log') as log:
        log.stream.write('proof');log.confirm_writer_stopped(True)
    report=deepcopy(log.report);report[field]=value
    assert readback_errors(report,b'proof')


def test_both_collectors_keep_live_readers_on_the_native_path():
    root=Path(__file__).resolve().parents[3]
    source=(root/'scripts/capture_controlled_rgbd_snapshot.py').read_text()
    native=(root/'scripts/run_mtc_gazebo_smoke.py').read_text()
    assert "with NativeCaptureLog(out/'launch.log') as log:" in source
    assert 'sdk_sensor=sensor_runtime.read_owned_sdk_sensor(live_log,' in source
    scopes = [node.items for node in ast.walk(ast.parse(native)) if isinstance(node, ast.With)]
    assert any(
        any(ast.unparse(item.context_expr) == 'observer_teardown(out, node.destroy_node, rclpy.try_shutdown)'
            for item in items[:i])
        and ast.unparse(item.context_expr) == "NativeCaptureLog(out / 'launch_raw.log')"
        and isinstance(item.optional_vars, ast.Name) and item.optional_vars.id == 'log'
        for items in scopes for i, item in enumerate(items))
    assert 'sensor_observer.tick(live_log,' in native and 'wait_native_terminal_exit(live_log,' in native
    assert 'log.confirm_writer_stopped(cleanup.get(\'residual_owned_group\') is False)' in source
    assert 'log.confirm_writer_stopped(cleanup.get(\'residual_owned_group\') is False)' in native
    assert "'native_launch_log_sanitization_v1'" in native
