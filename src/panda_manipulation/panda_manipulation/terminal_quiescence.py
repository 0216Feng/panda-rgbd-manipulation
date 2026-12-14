"""Explicit post-success exit for a single independently observed diagnostic."""

from hashlib import sha256
import json
from pathlib import Path


POLICY = 'post_terminal_owned_file_quiescence_v2'
ENV = 'PANDA_TERMINAL_QUIESCENCE'
REQUEST_ENV = 'PANDA_TERMINAL_QUIESCENCE_REQUEST'
REQUEST_FILENAME = 'terminal_quiescence_request.json'
READY = 'terminal quiescence ready: '
ACCEPTED = 'terminal quiescence accepted: '


def request_path(value):
    path = Path(value)
    if not (path.is_absolute() and path.name == REQUEST_FILENAME and path.parent.is_dir() and
            path.parent.resolve() == path.parent and not path.is_symlink()):
        raise ValueError('terminal quiescence requires a private absolute request path')
    return path


class TerminalQuiescence:
    def __init__(self):
        self.digest = None
        self.requested = False

    def observe(self, final_state, payload, *, idle):
        if final_state != 'SUCCESS' or not idle:
            return None
        if self.digest is not None:
            raise ValueError('duplicate successful terminal for single-task quiescence')
        self.digest = sha256(payload.encode('utf-8')).hexdigest()
        return self.digest

    def request(self, *, idle):
        if self.digest is None or not idle or self.requested:
            return None
        self.requested = True
        return self.digest

    def read_request(self, path, *, idle):
        if self.digest is None or not idle or self.requested:
            return None
        if path.is_symlink():
            raise ValueError('terminal quiescence request is not an owned file')
        try:
            data = json.loads(path.read_bytes())
        except FileNotFoundError:
            return None
        if data != dict(policy=POLICY, terminal_sha256=self.digest):
            raise ValueError('terminal quiescence request does not match the successful terminal')
        return self.request(idle=idle)


def observers_ready(physical, perception, home, *, result_complete):
    return bool(result_complete and
        (physical or {}).get('final_state') == 'SUCCESS' and
        (physical or {}).get('pipeline_state') == 'SUCCESS' and
        (perception or {}).get('final_state') == 'SUCCESS' and
        (home or {}).get('final_state') == 'SUCCESS')
