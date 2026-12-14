"""Verify a real Gazebo target displacement and its observation-only refusal."""
import argparse
from math import dist, isfinite
from pathlib import Path

from audit_live_silhouette import GATE_M, MIN_PAIRS, audit as audit_silhouette
from audit_overhead_reference import digest, read
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from simulator_target_shift import ENTITY, SERVICE, SHIFT_M, offset_pose, position, shifted_as_requested


def validate_shift(req, reply, approach, endpoint_floor):
    before = req['before']
    samples = reply['samples']
    if (req['entity']!=ENTITY or req['service']!=SERVICE or req['simulation_only'] is not True
            or req['pose']!=offset_pose(before['pose']) or reply['acknowledged'] is not True
            or reply['used_for_control'] or len(samples)!=3 or samples[-1]!=approach['gazebo_after']):
        raise ValueError('target shift request and readback are not bound')
    if dist(position(before['pose']),position(approach['gazebo_before']['pose']))>GATE_M:
        raise ValueError('target moved before the explicit shift')
    receipts = [before['received_monotonic_s']]+[s['received_monotonic_s'] for s in samples]
    if receipts!=sorted(set(receipts)) or not all(isfinite(t) for t in receipts):
        raise ValueError('target shift readback is not fresh')
    if not all(shifted_as_requested(before['pose'],s['pose']) for s in samples):
        raise ValueError('target shift changes more than the signed Y displacement')
    state = req['stationary']
    finger = {'panda_finger_joint1','panda_finger_joint2'}
    if (set(state['velocities'])!=set(ARM)|finger or set(state['positions'])!=set(ARM)|finger
            or not all(isfinite(v) and abs(v)<=(.02 if k in ARM else .002)
                       for k,v in state['velocities'].items())
            or not all(isfinite(q) for q in state['positions'].values())
            or any(abs(state['positions'][k]-.04)>.00005 for k in finger)
            or not approach['final']['stamp_s']<=state['stamp_s']<reply['verified_ros_ns']*1e-9
            or not reply['verified_ros_ns']<endpoint_floor):
        raise ValueError('shift lacks stopped open-hand feedback and a later sensor window')
    return {axis:samples[-1]['pose']['position'][axis]-before['pose']['position'][axis] for axis in 'xyz'}


def audit(run, source):
    plan,result = (read(run/f'{name}.json') for name in ('plan','result'))
    if (plan.get('target_shift_sim') is not True or plan['backoff_sim']
            or result['errors']!=['ValueError: independent Gazebo target moved after open approach']):
        raise ValueError('expected a simulator target shift and original guard refusal')
    comparison = audit_silhouette(run,source,expect_shift=True)
    request, reply = (read(run/f'target_shift_{name}.json') for name in ('request','readback'))
    end = comparison['depth']['stages']['endpoint']
    movement = validate_shift(request,reply,result['execution']['approach'],end['pairing']['floor_ns'])
    pairs = [p for p in comparison['endpoint_pairs'] if p['depth_valid']]
    pre = comparison['pre_approach_pairs']
    stable_baseline = (comparison['pre_approach_rgb_stable'] and len(pre)>=MIN_PAIRS
        and all(p['rgb_accepted'] and p['depth_valid'] and p['distance_to_pre_rgb_m'] is not None
                and p['distance_to_pre_rgb_m']<=GATE_M for p in pre))
    disagreement = (stable_baseline and len(pairs)>=MIN_PAIRS and not comparison['comparison_passed'] and all(
        p['distance_to_pre_rgb_m'] is not None and p['distance_to_pre_rgb_m']>GATE_M for p in pairs))
    return dict(policy='live_simulator_displacement_refusal_v1',
                commanded_shift_y_m=SHIFT_M, measured_delta_xyz_m=movement,
                payloads_sha256={name:digest(run/name) for name in
                    ('target_shift_request.json','target_shift_readback.json','plan.json','result.json')},
                valid_endpoint_triples=len(pairs), stable_unshifted_baseline=stable_baseline,
                shifted_reference_disagreement_confirmed=disagreement,
                comparison=comparison, used_for_control=False,closure_authorized=False,qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','source','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run,args.source)
    atomic(args.output,report)
    print({k:report[k] for k in ('measured_delta_xyz_m','valid_endpoint_triples',
                                  'shifted_reference_disagreement_confirmed')})
    print(report['comparison']['refusal_reasons'])
