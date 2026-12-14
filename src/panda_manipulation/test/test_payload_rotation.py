"""Known rigid motion and relative motion fixtures, not physical grasp trials."""
from copy import deepcopy
import csv
import json
from math import sin,cos,pi
from pathlib import Path

import pytest
from panda_manipulation.geometry import Quaternion,quaternion_multiply
from panda_manipulation.payload_rotation import (PayloadRotationObserver,rotation_fields,relative_quaternion,
    rotation_distance_degrees,rotation_summary_errors,rotation_file_errors)
from panda_manipulation.transfer_diagnostics import csv_fields

HAND=(1.,0.,0.,0.)
OBJECT=(0.,0.,0.,1.)


def multiply(a,b):
    value=quaternion_multiply(Quaternion(*a),Quaternion(*b))
    return (value.x,value.y,value.z,value.w)


def observer():
    value=PayloadRotationObserver()
    value.pose((.52,0.,.76),OBJECT,1000000000,1000000000)
    return value


def sample(value,t,hand=HAND,obj=OBJECT,left=True,right=True):
    value.contact(left,right,t-1000000,t-1000000)
    value.pose((.52,0.,.80),obj,t,t)
    pose,error=value.select(t,t+10000000,t+10000000)
    assert error is None
    return value.observe(pose,hand,t,t+10000000,t+10000000)


def test_world_rotation_without_relative_motion_is_not_labelled_slip():
    value=observer()
    sample(value,2000000000)
    q=(0.,sin(pi/12),0.,cos(pi/12))
    row=sample(value,2100000000,multiply(q,HAND),multiply(q,OBJECT))
    assert row['rotation_world_tilt_deg']==pytest.approx(30.)
    assert row['rotation_relative_deg']==pytest.approx(0.,abs=1e-5)
    assert row['rotation_hand_delta_deg']==pytest.approx(30.)
    assert row['rotation_object_delta_deg']==pytest.approx(30.)
    assert value.summary()['root_cause_verified'] is False


def test_object_rotation_in_stationary_hand_is_measured_in_hand_frame():
    value=observer();sample(value,2000000000)
    q=(0.,sin(pi/12),0.,cos(pi/12))
    row=sample(value,2100000000,HAND,q)
    assert row['rotation_relative_deg']==pytest.approx(30.)
    assert row['rotation_hand_delta_deg']==pytest.approx(0.,abs=1e-5)


def test_quaternion_sign_does_not_create_rotation():
    assert rotation_distance_degrees(OBJECT,tuple(-v for v in OBJECT))==0.
    assert rotation_distance_degrees(relative_quaternion(HAND,OBJECT),relative_quaternion(tuple(-v for v in HAND),OBJECT))==0.


@pytest.mark.parametrize('damage',['future_tf','stale_tf','old_pose','wrong_tf_stamp','reused','bad_hand','old_contact'])
def test_missing_or_stale_alignment_is_not_filled_from_latest(damage):
    value=observer();t=2000000000
    value.contact(True,True,t-1000000 if damage!='old_contact' else 1000000000,t-1000000 if damage!='old_contact' else 1000000000)
    value.pose((.52,0.,.80),OBJECT,t,t)
    if damage=='future_tf':
        pose,error=value.select(t+20000000,t+10000000,t+10000000);assert pose is None and error;return
    if damage=='stale_tf':
        pose,error=value.select(1000000000,t+10000000,t+10000000);assert pose is None and error;return
    if damage=='old_pose':
        pose,error=value.select(t,t+300000000,t+300000000);assert pose is None and error;return
    pose,error=value.select(t,t+10000000,t+10000000)
    assert error is None
    if damage=='reused':
        assert value.observe(pose,HAND,t,t+10000000,t+10000000)['rotation_status']=='valid'
    row=value.observe(pose,(0.,0.,0.,0.) if damage=='bad_hand' else HAND,
                      t-1 if damage=='wrong_tf_stamp' else t,t+10000000,t+10000000)
    assert row['rotation_status']!='valid'


def test_baseline_requires_real_bilateral_elevated_contact():
    value=observer()
    assert sample(value,2000000000,left=False)['rotation_baseline_ready'] is False
    assert value.baseline is None
    row=sample(value,2100000000)
    assert row['rotation_baseline_ready'] is True
    assert value.summary()['baseline']['pose_sequence']==row['rotation_pose_sequence']


def test_legacy_csv_schema_unchanged_and_rotation_fields_are_explicit():
    base=csv_fields();extended=csv_fields(True)
    assert extended[:len(base)]==base
    assert extended[len(base):]==rotation_fields()
    assert len(extended)==len(set(extended))


def write_capture(tmp_path,damage=None):
    value=observer()
    for i in range(25): sample(value,2000000000+i*50000000)
    summary=value.summary()
    assert not rotation_summary_errors(summary)
    rows=deepcopy(value.rows)
    if damage=='angle': rows[1]['rotation_relative_deg']=12.
    elif damage=='stamp': rows[1]['rotation_tf_returned_ros_ns']+=1
    elif damage=='baseline': rows[0]['rotation_baseline_ready']=False
    elif damage=='count': summary['valid_samples']+=1
    elif damage=='max': summary['maximum_bilateral_relative_rotation_deg']=12.
    elif damage=='ratio': summary['bilateral_elevated_ratio']=0.
    path=tmp_path/'samples.csv'
    with path.open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=rotation_fields());writer.writeheader();writer.writerows(rows)
    meta=tmp_path/'summary.json';meta.write_text(json.dumps(dict(payload_rotation_diagnostic=summary)))
    return path,meta


@pytest.mark.parametrize('damage',[None,'angle','stamp','baseline','count','max','ratio'])
def test_summary_is_recomputed_from_original_csv(tmp_path,damage):
    path,meta=write_capture(tmp_path,damage)
    errors=rotation_file_errors(path,meta)
    assert bool(errors)==(damage is not None)


def test_invalid_inputs_and_uncertain_baseline_cannot_pass_audit():
    value=observer()
    value.pose((.52,0.,.80),(float('nan'),0.,0.,1.),2000000000,2000000000)
    assert value.invalid_inputs==1 and rotation_summary_errors(value.summary())


def test_startup_without_clock_is_disclosed_not_restamped():
    value=PayloadRotationObserver()
    value.pose((.52,0.,.76),OBJECT,0,1000000000)
    value.contact(True,True,0,1000000000)
    assert not value.poses and not value.contacts and value.invalid_inputs==0
    assert value.summary()['rejections']['startup_clock_unavailable']==1


def test_node_uses_receipt_time_lookup_without_latest_fallback():
    root=Path(__file__).resolve().parents[3]
    source=(root/'src/panda_manipulation/panda_manipulation/transfer_diagnostics.py').read_text()
    method=source.split('def observe_rotation(self, now_ns):',1)[1].split('@staticmethod',1)[0]
    assert "Time(nanoseconds=pose['ros_ns'])" in method
    assert 'Time()' not in method
    model=(root/'src/panda_manipulation/panda_manipulation/payload_rotation.py').read_text()
    assert 'ActionClient' not in model and 'ApplyPlanningScene' not in model
