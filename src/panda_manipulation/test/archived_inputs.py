"""Raw-capture replay is available only with the original private evidence store."""
import os
from pathlib import Path
import pytest

ROOT = Path(__file__).resolve().parents[3]


def original(folder):
    base = os.environ.get('PANDA_REPLAY_BASELINES')
    store = Path(base) if base else ROOT/'artifacts/baselines'
    if not base and not (store/folder).exists():
        # Only the explicit publication layout can omit declared raw evidence.
        import json
        public = ROOT/'docs/releases/v1.1.0-private-fixtures.json'
        if public.is_file() and folder in json.loads(public.read_bytes())['not_distributed']:
            pytest.skip('requires original private capture: '+folder)
    return store/folder
