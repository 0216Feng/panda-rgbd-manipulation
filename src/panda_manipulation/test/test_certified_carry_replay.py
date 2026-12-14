from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts/diagnostics'))
from replay_certified_carry_pair import path_budget, verified_nodes


def known_graph():
    return ['reader','payload_prediction_server','moveit','moveit_51',
            'payload_prediction_server_private_900','transform_listener_impl_123abc']


def test_expected_readonly_graph_is_accepted_in_any_order():
    assert verified_nodes(known_graph(),'reader')
    assert verified_nodes(reversed(known_graph()),'reader')


@pytest.mark.parametrize('name', ['foreign_controller','moveit_99','payload_prediction_server','transform_listener_impl_abc'])
def test_graph_rejects_other_processes_and_duplicate_helpers(name):
    assert not verified_nodes(known_graph()+[name],'reader')


def test_graph_rejects_missing_audit_node():
    assert not verified_nodes(known_graph()[:-1],'reader')


def test_connection_and_carry_share_the_original_duration_and_arc_caps():
    from panda_manipulation.carry_time_law import set_time
    from panda_manipulation.transfer_dispatch_guard import rejection_reasons
    from test_carry_time_law import fixture
    bridge,carry=fixture(),fixture()
    set_time(bridge.joint_trajectory.points[-1],10_000_000_000)
    set_time(carry.joint_trajectory.points[-1],30_000_000_000)
    assert not rejection_reasons(path_budget(bridge,carry))
    set_time(carry.joint_trajectory.points[-1],30_000_000_001)
    assert rejection_reasons(path_budget(bridge,carry))==['retimed transfer exceeds 40 simulated seconds']
    set_time(carry.joint_trajectory.points[-1],30_000_000_000)
    bridge.joint_trajectory.points[-1].positions=[1.4]*7
    carry.joint_trajectory.points[-1].positions=[.5]*7
    assert rejection_reasons(path_budget(bridge,carry))==['retimed transfer exceeds 4.5 rad joint path limit']
