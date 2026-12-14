from copy import deepcopy

from diagnostics import run_fixed_pad_pair as pair


def test_only_the_declared_model_change_can_be_excluded_from_paired_start(monkeypatch):
    models=dict(urdf={pair.STOCK:'a'*64,pair.FLAT:'b'*64})
    field='robot_description_sha256'
    starts=[{field:models['urdf'][p],'world_sha256':'f'*64} for p in pair.PROFILES]
    rows=[dict(profile=p,integrity_errors=[],selected_candidate='same',
               emitted_prefix=[dict(step='cartesian_lift',phase='ATTACHED_LIFT',digest='c'*64)])
          for p in pair.PROFILES]
    untouched=deepcopy(starts)
    monkeypatch.setattr(pair,'paired_admission_errors',lambda a,b:[] if a==b else ['different measured scene'])
    assert pair.paired_errors(rows,starts,models)==[]
    assert starts==untouched
    starts[1]['world_sha256']='e'*64
    assert pair.paired_errors(rows,starts,models)==['different measured scene']
    starts[1][field]='c'*64
    assert 'actual models do not match' in pair.paired_errors(rows,starts,models)[0]


def test_matching_grasp_does_not_substitute_for_matching_command_paths():
    rows=[dict(profile=p,integrity_errors=[],selected_candidate='same',
               emitted_prefix=[dict(step='cartesian_lift',phase='ATTACHED_LIFT',digest=str(i)*64)])
          for i,p in enumerate(pair.PROFILES)]
    errors=pair.paired_errors(rows,[{},{}],dict(urdf={}))
    assert 'emitted commands through main lift were not byte-equivalent' in errors


def test_outside_readback_rebuilds_branch_inventory_using_the_admitted_pad_model(monkeypatch):
    from panda_manipulation import admission_model, outside_grasp, outside_route

    def queue(contract, admission, xml, *, contact_profile, **options):
        assert (xml,contact_profile)==(pair.FLAT,pair.FLAT)
        return [],{'checked_model':xml}

    monkeypatch.setattr(admission_model,'installed_descriptions',lambda profile:(profile,'srdf'))
    monkeypatch.setattr(outside_grasp,'branch_queue',queue)
    task=dict(online_outside_connection=True,outside_release_midpoints=True,stock_pitch_compensation=True,
              outside_branch_receipt={'checked_model':pair.FLAT},private_prediction_events=[],shared_grasp_contract={},
              start_scene_admission={},grasp_candidate_prevalidation_results=[],outside_live_events=[],arm_timing_events=[],
              final_state='FAILED',fixed_pad_diagnostic=True,fixed_pad_scene=pair.SCENE,finger_contact_profile=pair.FLAT,
              enable_held_dispatch=True,batched_held_tail=True,compact_held_read=True,held_gc_boundary=True,
              gripper_execution_policy='shared_hand_effort_execution_v2',hand_effort_runtime={'release_waveform':'quintic_release_v1'})
    assert outside_route.readback_errors(task)==[]
    task['fixed_pad_scene']='obstacle.center_tall_barrier.01'
    assert 'guarded nominal simulation' in outside_route.readback_errors(task)[0]
