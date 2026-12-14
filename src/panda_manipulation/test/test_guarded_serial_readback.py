import json

import pytest

from panda_manipulation.controller_start import ORDER, serial_readback, verify_configured_serial_start
from panda_manipulation.reconcile_start import CONTROLLER_TYPES, LOAD_POLICY


def guarded_lines():
    out = []
    for index, name in enumerate(ORDER, 1):
        pid = 500 + index
        tag = f'spawner-{index}'
        report = dict(policy=LOAD_POLICY, name=name, type=CONTROLLER_TYPES[name],
                      load_disposition='confirmed_unconfigured_after_missing_reply' if index == 1 else 'acknowledged',
                      load_dispatches=1, verified_active=True)
        out.extend((f'[INFO] [{tag}]: process started with pid [{pid}]',
                    f'[{tag}] [INFO] [0] [spawner_{name}]: PANDA_CONTROLLER_START {json.dumps(report)}',
                    f'[{tag}] [INFO] [0] [spawner_{name}]: Configured and activated {name}',
                    f'[INFO] [{tag}]: process has finished cleanly [pid {pid}]'))
    return out


CONFIG = dict(controller_start_order='serial_broadcaster_arm_hand', serial_controller_load_policy=LOAD_POLICY)


def test_reports_reconciled_load_and_verified_serial_activation():
    lines = guarded_lines()
    assert serial_readback('\n'.join(lines),require_guarded=True) == list(ORDER)
    verify_configured_serial_start('\n'.join(lines), CONFIG)


def test_existing_legacy_evidence_not_promoted_to_guarded():
    old = '\n'.join(line for line in guarded_lines() if 'PANDA_CONTROLLER_START' not in line)
    assert serial_readback(old) == list(ORDER)
    with pytest.raises(ValueError,match='lifecycles required'):
        verify_configured_serial_start(old,CONFIG)


@pytest.mark.parametrize('field,value',[
    ('load_dispatches',2),('load_dispatches',True),('verified_active',False),
    ('type','other/Controller'),('load_disposition','unknown'),
])
def test_refuses_invalid_startup_receipt(field,value):
    lines = guarded_lines()
    header, payload = lines[1].split('PANDA_CONTROLLER_START ',1)
    proof = dict(json.loads(payload), **{field:value})
    lines[1] = header + 'PANDA_CONTROLLER_START ' + json.dumps(proof)
    with pytest.raises(ValueError,match='receipt differs'):
        verify_configured_serial_start('\n'.join(lines),CONFIG)


def test_refuses_readback_after_activation_marker():
    lines = guarded_lines()
    lines[1], lines[2] = lines[2], lines[1]
    with pytest.raises(ValueError,match='startup order differs'):
        verify_configured_serial_start('\n'.join(lines), CONFIG)


def test_guarded_policy_requires_serial_configuration():
    with pytest.raises(ValueError,match='unknown serial controller startup policy'):
        verify_configured_serial_start('',dict(CONFIG,controller_start_order='parallel'))
