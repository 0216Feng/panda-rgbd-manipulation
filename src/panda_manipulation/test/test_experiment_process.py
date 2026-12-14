import os
from pathlib import Path

import pytest

from panda_manipulation import experiment_process as process


@pytest.fixture
def proc(tmp_path):
    root = tmp_path/'proc'
    (root/'sys/kernel/random').mkdir(parents=True)
    (root/'sys/kernel/random/boot_id').write_text('boot-a')
    entry = root/'900'
    entry.mkdir()
    (entry/'status').write_text(f'Uid:\t{os.getuid()}\n')
    (entry/'environ').write_bytes(f'{process.TAG}=fixture\0'.encode())
    return root, entry


def stat(entry, state, start=12):
    fields = [state, '1', '900'] + ['0']*16 + [str(start)]
    (entry/'stat').write_text('900 (test process) '+' '.join(fields))


@pytest.mark.parametrize('state', ('Z', 'X'))
def test_terminal_process_needs_no_environment_access(proc, monkeypatch, state):
    root, entry = proc
    stat(entry, state)
    read = Path.read_bytes

    def refused(path):
        if path == entry/'environ':
            raise AssertionError('a terminal process cannot hold the owned runtime')
        return read(path)

    monkeypatch.setattr(Path, 'read_bytes', refused)
    assert process.owned_processes('fixture', proc_root=root) == []
    assert process.visibility_proof(proc_root=root)['preexisting_opaque'] == []


@pytest.mark.parametrize('check', ('owned', 'baseline'))
def test_same_birth_that_exits_during_environment_read_is_terminal(proc, monkeypatch, check):
    root, entry = proc
    stat(entry, 'S')
    read = Path.read_bytes

    def exits(path):
        if path == entry/'environ':
            stat(entry, 'Z')
            raise PermissionError('observed procfs exit transition')
        return read(path)

    monkeypatch.setattr(Path, 'read_bytes', exits)
    if check == 'owned':
        assert process.owned_processes('fixture', proc_root=root) == []
    else:
        assert process.visibility_proof(proc_root=root)['preexisting_opaque'] == []


def test_live_opaque_or_reused_birth_is_not_treated_as_exit(proc, monkeypatch):
    root, entry = proc
    read = Path.read_bytes

    def refused(path):
        if path == entry/'environ':
            raise PermissionError('live but not readable')
        return read(path)

    monkeypatch.setattr(Path, 'read_bytes', refused)
    stat(entry, 'S')
    with pytest.raises(ValueError, match='identity is unreadable'):
        process.owned_processes('fixture', proc_root=root)
    proof = process.visibility_proof(proc_root=root)
    stat(entry, 'S', start=13)
    with process.ownership_scope(proof), pytest.raises(ValueError, match='identity is unreadable'):
        process.owned_processes('fixture', proc_root=root)
