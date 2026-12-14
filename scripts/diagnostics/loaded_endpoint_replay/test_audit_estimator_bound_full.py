import json

import pytest

from audit_estimator_bound_full import descent_stop


def test_stop_audit_requires_matching_trace_and_no_release(tmp_path):
    terminal = tmp_path/'gazebo_descent_terminal.json'
    trace = tmp_path/'gazebo_descent_trace.json'
    reason = 'paired_feedback_timeout'
    row = dict(reason=reason,status=5,moveit_error=-7,cancel_acknowledged=True,
               descent_commanded=True,release_commanded=False)
    terminal.write_text(json.dumps(row))
    trace.write_text(json.dumps(dict(reason=reason,rows=[dict(elapsed_ns=1097000000)])))
    assert descent_stop(tmp_path)['cancel_acknowledged']
    assert descent_stop(tmp_path)['last_sample_sim_ns']==1097000000
    row['release_commanded'] = True
    terminal.write_text(json.dumps(row))
    with pytest.raises(ValueError,match='command scope'):
        descent_stop(tmp_path)
