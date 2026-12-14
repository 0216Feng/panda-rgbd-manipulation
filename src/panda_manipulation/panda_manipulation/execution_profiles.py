"""Explicit calibration configurations; no task counts, limits or control logic."""
LEGACY='translation_v1'
FULL_POSE='full_pose_v2'
FULL_SETTLED='full_pose_settled_v3'
FULL_RESET='full_pose_settled_reset_v4'
PROFILES=(LEGACY,FULL_POSE,FULL_SETTLED,FULL_RESET)
NATIVE_POSE='native_measured_attachment_pose_suffix_v2'
PYTHON_POSE='python_owned_attachment_pose_calibration_v2'


def require(profile):
    if profile not in PROFILES:
        raise ValueError('unknown execution profile')
    return profile


def settling_policy(profile):
    require(profile)
    return {FULL_SETTLED:'shared_payload_settling_v1',
            FULL_RESET:'shared_payload_settling_reset_v2'}.get(profile,'none')


def manifest(profile):
    require(profile)
    if profile==LEGACY:
        return dict(name=LEGACY)
    body=dict(name=FULL_POSE,native_calibration_policy=NATIVE_POSE,python_calibration_policy=PYTHON_POSE,
        sampling_policy='shared_measured_fk_sampling_v2',measurement_source='simulator_pose_delta_plus_initial_orientation_prior',
        visual_6d_pose=False,maximum_translation_delta_m=.02,maximum_rotation_delta_deg=30.,
        maximum_observation_translation_m=.002,maximum_observation_rotation_deg=1.,
        changes_to_physical_limits=False,changes_to_trial_counts=False,framework_ranking_supported=False)
    if profile in (FULL_SETTLED,FULL_RESET):
        from .payload_settling import contract
        body.update(name=profile,payload_settling=contract(settling_policy(profile)))
    return body


def machine_filename(profile):
    require(profile)
    return {LEGACY:'random_regression_v1.json',FULL_POSE:'random_regression_pose_v2.json',
            FULL_SETTLED:'random_regression_settled_v3.json',
            FULL_RESET:'random_regression_settled_reset_v4.json'}[profile]


def command(arguments,backend,profile=LEGACY):
    require(profile)
    if backend not in ('native','python'):
        raise ValueError('unknown execution backend')
    result=list(arguments)
    if profile!=LEGACY:
        key='--native-payload-calibration-policy' if backend=='native' else '--owned-attachment-calibration-policy'
        if backend=='native':
            if (result.count(key)!=1 or result.index(key)+1>=len(result)
                    or result[result.index(key)+1]!='native_measured_attachment_suffix_v1'):
                raise ValueError('native base command calibration differs')
            result[result.index(key)+1]=NATIVE_POSE
        else:
            if key in result:
                raise ValueError('Python base command already overrides calibration')
            result += [key,PYTHON_POSE]
        if profile in (FULL_SETTLED,FULL_RESET):
            if '--payload-settling-policy' in result:raise ValueError('base command already overrides settling')
            result += ['--payload-settling-policy',settling_policy(profile)]
    return result


def expected_config(backend,profile=LEGACY):
    require(profile)
    if backend not in ('native','python'):
        raise ValueError('unknown execution backend')
    if profile==LEGACY:
        return {}
    result=({'native_payload_calibration_policy':NATIVE_POSE} if backend=='native' else
            {'owned_attachment_calibration_policy':PYTHON_POSE})
    if profile in (FULL_SETTLED,FULL_RESET):result['payload_settling_policy']=settling_policy(profile)
    return result


def readback_errors(config,task,backend,profile=LEGACY,*,allow_native_refresh=False,allow_post_lift_refresh=False,allow_upright_grasp=False,
                    registered_centered=False,registered_bounded_hand=False):
    if not registered_centered and any(rec.get(key) for rec in (config,task) for key in ('outside_branch_proposals','native_center_stock_pinch')):
        return ['outside grasp development policy cannot be counted as frozen qualification']
    if any(record.get(key) for record in (config,task) for key in (
            'enable_scene_ranked_pregrasp','scene_pregrasp_ranking')):
        return ['scene-ranked pre-grasp cannot be counted as frozen qualification']
    if any(record.get(key) for record in (config,task) for key in (
            'grip_compare_ik_prior','grip_compare_seed_only','grip_compare_candidate_admission')):
        return ['grip comparison cannot be counted as frozen qualification']
    if config.get('enable_low_attitude_transfer') or task.get('enable_low_attitude_transfer'):
        return ['low-attitude transfer cannot be counted as frozen qualification']
    if config.get('enable_calibrated_suffix') or task.get('enable_calibrated_suffix'):
        return ['calibrated suffix cannot be counted as frozen qualification']
    if config.get('enable_lazy_pregrasp') or task.get('enable_lazy_pregrasp'):
        return ['ordered lazy pre-grasp cannot be counted as frozen qualification']
    if config.get('enable_neutral_pre_place') or task.get('enable_neutral_pre_place'):
        return ['neutral pre-place cannot be counted as frozen qualification']
    if config.get('enable_tilted_grasp_standoff') or task.get('enable_tilted_grasp_standoff'):
        return ['tilted grasp standoff cannot be counted as frozen qualification']
    if config.get('enable_transfer_duration_guard') or task.get('enable_transfer_duration_guard'):
        return ['transfer duration guard cannot be counted as frozen qualification']
    if config.get('enable_continuous_loaded_descent') or task.get('enable_continuous_loaded_descent'):
        return ['continuous loaded descent cannot be counted as frozen qualification']
    from .grasp_selection_bias import FIRST_COMPLETE
    if (FIRST_COMPLETE in (config.get('grasp_selection_policy'),task.get('grasp_selection_policy'))
            or task.get('first_complete_suffix_stop') is not None):
        return ['first-complete selection cannot be counted as frozen qualification']
    if (config.get('pregrasp_probe_policy','none')!='none' or task.get('pregrasp_probe_policy','none')!='none'
            or any('pregrasp_probe' in call for call in task.get('numeric_planning_calls', []))):
        return ['pre-grasp probe experiment cannot be counted as frozen qualification']
    if config.get('upright_ik_prior') is not None or task.get('upright_ik_prior') is not None:
        return ['historical IK initial guesses require explicit diagnostic admission; never a frozen cohort']
    bounded='shared_hand_effort_execution_v2'
    if registered_bounded_hand:
        if (not registered_centered or profile!=FULL_RESET
                or any(row.get('gripper_execution_policy')!=bounded for row in (config,task))):
            return ['registered bounded hand requires the centered full-pose reset profile and matching hand policy']
    elif (any(row.get('gripper_execution_policy')==bounded for row in (config,task))
            or task.get('hand_effort_runtime') is not None or task.get('native_bounded_hand_runtime') is not None):
        return ['hand effort full tasks require separate explicit diagnostic admission; never a frozen legacy cohort']
    if (config.get('endpoint_survey_policy','none')!='none' or task.get('endpoint_survey_policy','none')!='none'
            or task.get('endpoint_survey_reports') or task.get('endpoint_survey_completed')):
        return ['read-only endpoint survey requires its separate diagnostic reader; never manipulation qualification']
    upright=config.get('upright_grasp_policy','none');effective=task.get('upright_grasp_policy','none')
    if (upright!='none' or effective!='none' or task.get('upright_grasp_screen_events')
            or task.get('upright_grasp_execution_checks') or task.get('upright_grasp_inventory') is not None):
        from .upright_grasp import POLICY as UPRIGHT_POLICY,SEED_FIRST_POLICY,YAW90_POLICY,readback_errors as upright_errors
        if not (allow_upright_grasp and backend=='python' and profile==FULL_RESET and upright==effective
                and upright in (UPRIGHT_POLICY,SEED_FIRST_POLICY,YAW90_POLICY)):
            return ['upright grasp policy requires separate diagnostic reader admission']
        errors=upright_errors(task)
        if errors:return errors
    elif allow_upright_grasp:return ['requested upright grasp policy missing']
    post=config.get('post_lift_refresh_policy','none')
    actual=task.get('post_lift_refresh_policy','none')
    if post!='none' or actual!='none' or task.get('post_lift_refresh_events'):
        from .post_lift_refresh import POLICY as POST_LIFT_POLICY,readback_errors as post_errors
        if not (allow_post_lift_refresh and backend=='python' and profile==FULL_RESET
                and post==actual==POST_LIFT_POLICY):
            return ['post-lift model refresh requires separate diagnostic reader admission']
        errors=post_errors(task)
        if errors:return errors
    elif allow_post_lift_refresh:return ['requested post-lift refresh is missing']
    expected=expected_config(backend,profile)
    settling=settling_policy(profile)
    if config.get('payload_settling_policy','none')!=settling or task.get('payload_settling_policy','none')!=settling:
        return ['requested/effective payload settling profile differs']
    if profile==LEGACY:
        key='native_payload_calibration_policy' if backend=='native' else 'owned_attachment_calibration_policy'
        policy='native_measured_attachment_suffix_v1' if backend=='native' else 'python_owned_attachment_calibration_v1'
        request=policy if backend=='native' else 'auto'
        if config.get(key,request)!=request or task.get(key,policy)!=policy:
            return ['legacy execution request/effective calibration differs']
        return []
    errors=[]
    if profile in (FULL_SETTLED,FULL_RESET):
        from .payload_settling import readback_errors as settling_errors
        errors.extend(settling_errors(task,backend=='native',allow_native_refresh=allow_native_refresh))
    if any(config.get(key)!=value or task.get(key)!=value for key,value in expected.items()):
        errors.append('full-pose requested/effective calibration differs')
    if task.get('calibration_sampling_policy')!='shared_measured_fk_sampling_v2':
        errors.append('full-pose dual-link measured FK policy missing')
    if backend=='native':
        from .native_payload_calibration import readback_errors as calibration_errors
        from .execution_scene_readback import guard_errors
        from .shared_payload_contact import native_readback_errors
        errors.extend(calibration_errors(task,requested_policy=NATIVE_POSE,allow_refresh=allow_native_refresh))
        errors.extend(guard_errors(task))
        errors.extend(native_readback_errors(task))
    else:
        from .shared_payload_contact import python_readback_errors
        errors.extend(python_readback_errors(task))
    return errors
