"""Read-only evidence must not certify an acknowledged but unconfirmed Stop."""
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts'))
import run_mtc_gazebo_smoke as runner


def proc_fixture(tmp_path, state='S', pgid=77, executable='gzserver', threads=2):
    proc = tmp_path / 'proc'
    base = proc / '123'
    base.mkdir(parents=True)
    binary = tmp_path / executable
    binary.touch()
    (base / 'exe').symlink_to(binary)
    fields = [state, '1', str(pgid)] + ['0'] * 16 + ['999']
    (base / 'stat').write_text('123 (name (with spaces)) ' + ' '.join(fields))
    for tid in range(threads):
        task = base / 'task' / str(123 + tid)
        task.mkdir(parents=True)
        (task / 'comm').write_text('gzserver\n')
        (task / 'wchan').write_text('futex_wait_queue\n')
    log = tmp_path / 'launch.log'
    log.write_text('[INFO] [gzserver-1]: process started with pid [123]\n')
    return proc, base, log


def test_captures_owned_wait_channels_without_claiming_stack_or_root_cause(tmp_path):
    proc, _, log = proc_fixture(tmp_path)
    result = runner.server_wait_diagnostic(log, 77, proc)
    assert result['read_only'] is True and result['root_cause_verified'] is False
    assert result['observed_live'] is True and result['identity_stable'] is True
    assert result['identity']['start_ticks'] == 999
    assert len(result['threads']) == 2
    assert result['threads'][0]['wchan'] == 'futex_wait_queue'


@pytest.mark.parametrize('change', ['pgid', 'executable', 'duplicate', 'missing_owner', 'missing_proc'])
def test_rejects_unowned_ambiguous_or_missing_identity(tmp_path, change):
    proc, _, log = proc_fixture(tmp_path, pgid=78 if change == 'pgid' else 77,
                                executable='unrelated' if change == 'executable' else 'gzserver')
    if change == 'duplicate':
        log.write_text(log.read_text() * 2)
    result = runner.server_wait_diagnostic(log, None if change == 'missing_owner' else 77,
                                          tmp_path / 'absent' if change == 'missing_proc' else proc)
    assert 'error' in result and not result.get('observed_live', False)
    assert result['threads'] == []


@pytest.mark.parametrize('state', ['Z', 'X'])
def test_terminated_server_is_not_live(tmp_path, state):
    proc, _, log = proc_fixture(tmp_path, state=state)
    assert runner.server_wait_diagnostic(log, 77, proc)['observed_live'] is False


def test_thread_count_is_bounded_and_missing_channels_are_retained(tmp_path):
    proc, base, log = proc_fixture(tmp_path, threads=257)
    (base / 'task/123/wchan').unlink()
    result = runner.server_wait_diagnostic(log, 77, proc)
    assert result['observed_thread_count'] == 257 and result['truncated'] is True
    assert len(result['threads']) == 256
    assert 'wchan_error' in result['threads'][0]


def test_ack_without_exit_retains_diagnostic_but_remains_unconfirmed(monkeypatch, tmp_path):
    log = tmp_path / 'launch.log'
    log.write_text('no exit marker\n')
    monkeypatch.setattr(runner.subprocess, 'run', lambda *_, **__: SimpleNamespace(
        returncode=0, stdout='data: true', stderr=''))
    ticks = iter([0., 6.])
    monkeypatch.setattr(runner.time, 'monotonic', lambda: next(ticks))
    calls = []
    def diagnostic(path, group):
        calls.append((path, group))
        return dict(read_only=True, observed_live=True, root_cause_verified=False)
    monkeypatch.setattr(runner, 'server_wait_diagnostic', diagnostic)
    report = runner.stop_gazebo_service({'GZ_PARTITION': 'owned'}, log, 77)
    assert report['acknowledged'] is True and report['clean_exit_observed'] is False
    assert report['unconfirmed_exit_diagnostic']['observed_live'] is True
    assert calls == [(log, 77)]


def test_controller_readiness_preserves_budget_and_requires_actual_active_reply():
    source = (ROOT / 'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    body = source.split('  void wait_for_active_controllers(', 1)[1].split('  void verify_motion_end', 1)[0]
    header = (ROOT / 'src/panda_manipulation_cpp/include/panda_manipulation_cpp/controller_readiness.hpp').read_text()
    assert 'panda_manipulation_cpp::wait_for_controller_readiness(client' in body
    assert 'return rclcpp::ok();' in body
    assert 'default:return {5,20,200}' in header and 'started + std::chrono::seconds(limits.read_s)' in header
    assert 'attempts < limits.attempts' in header and 'future.wait_for(read_budget)' in header
    assert 'std::chrono::seconds(limits.discovery_s)' in header and 'std::chrono::seconds(1)' in header
    assert 'std::chrono::milliseconds(100)' in header
    assert 'client->remove_pending_request(future)' in header
    assert 'controller.state == "active"' in header
    assert 'if (active && Clock::now() < deadline)' in header
    assert 'readiness budget; reads=' in header
    assert body.index('wait_for_controller_readiness(') < body.index('controllers_active_verified')


def test_pid_reuse_during_diagnostic_cannot_be_live_evidence(monkeypatch, tmp_path):
    proc, base, log = proc_fixture(tmp_path)
    original = Path.read_text
    reads = []
    def read(path, *args, **kwargs):
        value = original(path, *args, **kwargs)
        if path == base / 'stat':
            reads.append(path)
            if len(reads) == 2:
                return value[:-3] + '1000'
        return value
    monkeypatch.setattr(Path, 'read_text', read)
    report = runner.server_wait_diagnostic(log, 77, proc)
    assert report['identity_stable'] is False and report['observed_live'] is False
