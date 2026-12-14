import json
import subprocess
import sys
import pytest
from panda_manipulation.observer_teardown import observer_teardown
from panda_manipulation.controller_start import ORDER,phase_readback,serial_readback


def test_controller_order_requires_three_named_activations_and_closed_processes():
    lines=[]
    for i,name in enumerate(ORDER):
        lines.extend([f'[INFO] [spawner-{i}]: process started with pid [{200+i}]',
                      f'[spawner-{i}] [INFO] [0] [spawner_{name}]: Configured and activated {name}',
                      f'[INFO] [spawner-{i}]: process has finished cleanly [pid {200+i}]'])
    assert serial_readback('\n'.join(lines))==list(ORDER)
    for invalid in (lines[:-1],lines[:2]+lines[3:4]+lines[2:3]+lines[4:],lines+lines[-1:]):
        with pytest.raises(ValueError):serial_readback('\n'.join(invalid))


def test_order_and_exception_propagation(tmp_path):
    events=[]
    with pytest.raises(ValueError,match='original'):
        with observer_teardown(tmp_path,lambda:events.append('destroy'),lambda:events.append('shutdown')):
            events.append('seal log')
            raise ValueError('original')
    assert events==['seal log','destroy','shutdown']
    assert json.loads((tmp_path/'observer_teardown.json').read_text())['state']=='COMPLETED'


def test_blocked_destruction_exits_without_normal_terminal(tmp_path):
    code="""from pathlib import Path
import time,sys
from panda_manipulation.observer_teardown import observer_teardown
p=Path(sys.argv[1])
with observer_teardown(p,lambda:time.sleep(30),lambda:None,timeout=.2):
    (p/'writer-closed').touch()
(p/'normal-terminal').touch()
"""
    r=subprocess.run([sys.executable,'-c',code,str(tmp_path)],timeout=10,check=False)
    assert r.returncode!=0 and (tmp_path/'writer-closed').exists() and not (tmp_path/'normal-terminal').exists()
    assert json.loads((tmp_path/'observer_teardown_started.json').read_text())['state']=='STARTED'
    assert not (tmp_path/'observer_teardown.json').exists()
    assert 'Timeout' in (tmp_path/'observer_teardown_trace.log').read_text()


def test_readback_cannot_reuse_preplan_active_response():
    pre=dict(event='controller_lifecycle_read',attempt=1,outcome='active',elapsed_s=.1,phase='preplan',
             controllers=[dict(name=name,state='active') for name in ORDER])
    dispatch=dict(pre,phase='predispatch')
    entries=[pre,dict(event='preplan_controllers_active_verified'),dispatch,dict(event='controllers_active_verified'),
             dict(event='controller_command')]
    assert phase_readback(entries)==dict(preplan_reads=1,predispatch_reads=1)
    for invalid in (entries[:2]+entries[3:],entries[:2]+[dict(dispatch,elapsed_s=1.)]+entries[3:],
                    entries[:2]+[dict(dispatch,controllers=[])]+entries[3:]):
        with pytest.raises(ValueError):phase_readback(invalid)
