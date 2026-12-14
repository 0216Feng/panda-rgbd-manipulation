"""Bind and audit a one-factor, simulator-only hand-policy comparison."""
from hashlib import sha256

from .resumable_experiment import read

STOCK='shared_hand_execution_v1'
EFFORT='shared_hand_effort_execution_v2'


def effort_command(stock_command, effort_dir):
    result=list(stock_command)
    for name in ('--output-dir','--gripper-execution-policy','--controlled-target-snapshot-file',
                 '--controller-clock-profile','--held-gc-boundary'):
        if result.count(name)!=1:
            raise ValueError('paired command needs exactly one '+name)
    output,policy=(result.index(name)+1 for name in ('--output-dir','--gripper-execution-policy'))
    if result[policy]!=STOCK or '--slow-checked-carry' in result:
        raise ValueError('hand comparison must preserve the stock carry timing and start from the stock hand profile')
    result[output]=str(effort_dir)
    result[policy]=EFFORT
    return result


def read_member(directory, snapshot_id, clock_sha, policy):
    from .held_dispatch import readback_errors as held_errors, loaded_phase
    from .outside_route import readback_errors as route_errors

    result=read(directory/'result.json')
    cfg=read(directory/'experiment_config.json')
    observed=read(directory/'selected_sensor_runtime.json')
    task=result['pipeline_result']
    if (cfg['controlled_target_snapshot']['snapshot_id']!=snapshot_id
            or task['controlled_target_snapshot']['snapshot_id']!=snapshot_id or not observed['verified']
            or observed['observed_sdk']['diagnostic_maps']['sha256']!=clock_sha
            or cfg['gripper_execution_policy']!=policy or task['gripper_execution_policy']!=policy
            or task.get('held_gc_boundary') is not True or task.get('slow_checked_carry',False)):
        raise ValueError('captured hand comparison does not match the assigned input, mapped clock or policy')
    if not result['strict_shutdown_verified']:
        raise ValueError('normal shutdown not verified for '+policy)
    errs=held_errors(task)+route_errors(task,directory=directory/'outside_timing')
    arbiter=task['arm_action_deadline_events']
    loaded=[a for a in arbiter if loaded_phase(a['stage']) is not None and a['transport_attempted']]
    physical=result['physical_row']
    home=physical.get('home_feedback') or {}
    runtime=task.get('hand_effort_runtime') or {}
    return dict(policy=policy,loaded_completed=[a['stage'] for a in loaded if a['outcome']=='SUCCESS'],
                loaded_attempted=len(loaded),terminal=result['final_state'],reason=task.get('failure_reason'),
                failed_stage=next((a['stage'] for a in reversed(arbiter) if a['outcome']=='FAILED'),None),
                measured_lift_m=physical.get('lift_delta_m'),physical_placement_error_m=physical.get('place_error_m'),
                final_tilt_deg=physical.get('final_tilt_deg'),home_verified=home.get('final_state')=='SUCCESS',
                clock_conflicts=[e for e in runtime.get('events',[]) if e.get('kind')=='controller_state_conflict'],
                original_errors=result.get('errors',[]),replay_errors=errs,strict_shutdown=True,
                result_sha256=sha256((directory/'result.json').read_bytes()).hexdigest())


def audit_pair(stock_dir, effort_dir, snapshot_id, clock_sha):
    world=(stock_dir/'world.sdf').read_bytes()
    if world!=(effort_dir/'world.sdf').read_bytes():
        raise ValueError('hand comparison requires byte-identical worlds')
    stock=read_member(stock_dir,snapshot_id,clock_sha,STOCK)
    effort=read_member(effort_dir,snapshot_id,clock_sha,EFFORT)
    return dict(snapshot_id=snapshot_id,world_sha256=sha256(world).hexdigest(),controller_clock_sha256=clock_sha,
                stock=stock,effort=effort,replay_consistent=not (stock['replay_errors'] or effort['replay_errors']),
                scope='one matched diagnostic pair; not a reliability or qualification trial',formal_slots=0)
