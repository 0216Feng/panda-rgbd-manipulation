"""One new source/task for raw telemetry capability, never release qualification."""
from copy import deepcopy
from . import native_refresh_diagnostic as parent

POLICY = 'passive_calibration_contact_source_v1'
canonical = parent.canonical
envelope = parent.envelope


def plan(commit, run_id):
    original = parent.plan(commit, run_id)
    body = original['body']
    return envelope(dict(policy=POLICY, source_commit=commit, run_id=run_id,
        parent_diagnostic_plan=original, sources=deepcopy(body['sources'][:1]),
        tasks=deepcopy(body['tasks'][:1]), stress_profile='refresh_y015nm_050ms_v1',
        placement_goal_xy=body['placement_goal_xy'], qualification_input_allowed=False,
        passive_observer_enabled=True, controlled_intervention=True, unmodified_operation=False,
        new_physical_task_count=1, replacements_allowed=False), 'plan_id')


def source_capture_binding(frozen, scene_id):
    body = frozen['body']
    if canonical(frozen) != canonical(plan(body['source_commit'], body['run_id'])):
        raise ValueError('passive capability probe declaration changed')
    if scene_id != body['sources'][0]['scene_id']:
        raise ValueError('undeclared passive capability probe source')
    return dict(parent.source_capture_binding(body['parent_diagnostic_plan'], scene_id),
        policy=POLICY, plan_id=frozen['plan_id'], controlled_intervention=True,
        unmodified_operation=False, passive_observer_enabled=True)


def validate_binding(binding, row, commit, sensor, frozen):
    if canonical(binding['acquisition_binding']) != canonical(source_capture_binding(frozen, row['scene_id'])):
        raise ValueError('passive probe source purpose differs')
    value = deepcopy(binding)
    value['acquisition_binding'] = parent.source_capture_binding(frozen['body']['parent_diagnostic_plan'], row['scene_id'])
    parent.validate_binding(value, row, commit, sensor, frozen['body']['parent_diagnostic_plan'])
