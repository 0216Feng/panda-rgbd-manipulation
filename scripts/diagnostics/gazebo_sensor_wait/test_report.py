from hashlib import sha256
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from diagnostics.gazebo_sensor_wait_report import HEADER, STEP_NS, compare, compare_shadow_pair, explore_near_limit, read_waits
from diagnostics.smoke_gazebo_sensor_wait import DEFERRAL_MARKER, deferral_stats
from panda_manipulation.sensor_runtime import SENSOR_NAME, verify_full_capture_sensor, verify_wait_launch, wait_world_evidence


def test_deferral_treatment_distinguishes_finalized_observation_from_baseline():
    transcript = DEFERRAL_MARKER + ' deferred=7 expired=1 max_deferred_age_ns=4000000\n'
    assert deferral_stats('default SDK startup', expected=False) is None
    assert deferral_stats(transcript, expected=True) == dict(
        deferred_steps=7, blocking_fallbacks=1, max_deferred_age_ns=4_000_000)
    assert deferral_stats('[gzserver-4] ' + transcript, expected=True) == deferral_stats(transcript, expected=True)
    with pytest.raises(ValueError, match='unregistered'):
        deferral_stats(transcript, expected=False)
    for bad in ('', transcript * 2, transcript.replace('4000000', '20000000'),
                transcript.replace('expired=1', 'expired=8')):
        with pytest.raises(ValueError):
            deferral_stats(bad, expected=True)


@pytest.mark.parametrize('fault', [None, 'pid', 'overflow', 'no_footer', 'late_lock', 'old_iteration', 'trailing'])
def test_wait_reader_rejects_unclosed_or_wrong_sdk_trace(tmp_path, fault):
    rows = ['1,1000000,0,100,110,120', '1,1000000,1,130,140,150', '2,2000000,0,180,190,200']
    if fault == 'late_lock':
        rows[1] = '1,1000000,1,130,160,150'
    if fault == 'old_iteration':
        rows[2] = '1,2000000,0,180,190,200'
    if fault != 'no_footer':
        rows.append('#status,%d,3,%d' % (81 if fault == 'pid' else 80, int(fault == 'overflow')))
    if fault == 'trailing':
        rows.append('unsealed')
    file = tmp_path / 'waits.csv'
    file.write_text('\n'.join([','.join(HEADER), *rows]) + '\n')
    if fault:
        with pytest.raises(ValueError):
            read_waits(file, 80)
    else:
        rows = read_waits(file, 80)
        assert rows[1_000_000][1] == (1, 130, 140, 150)
        assert rows[2_000_000][0] == (2, 180, 190, 200)


def sample(long_edges=5, *, condition_wait=True, duration_ns=60_000_000, wait_ns=52_000_000):
    lanes = {'world_step': {}, 'gazebo_contact_receipt': {}}
    waits = {}
    ns = 200_000_000
    for k in range(9):
        step, iteration = STEP_NS * k, k + 81
        lanes['world_step'][step] = (iteration, ns, ns)
        lanes['gazebo_contact_receipt'][step] = (iteration+14, ns+2_000, ns)
        stop = ns + (wait_ns if k < long_edges else 30_000)
        waits[step] = {
            0: (iteration, ns-20_000, ns-15_000, ns-10_000),
            1: (iteration, ns+100, ns+200 if condition_wait else stop-100, stop),
        }
        ns += duration_ns if k < long_edges else 1_000_000
    return lanes, waits


@pytest.mark.parametrize('long_edges,condition_wait,summary', [
    (5, True, 'condition_waits_dominate_in_this_capture'),
    (4, True, 'inconclusive_insufficient_coincident_gaps'),
    (5, False, 'preregistered_condition_wait_dominance_not_observed'),
])
def test_step_alignment_scores_only_wall_overlap_and_separates_mutex(long_edges, condition_wait, summary):
    lanes, waits = sample(long_edges, condition_wait=condition_wait)
    result = compare(lanes, waits, earliest_ns=0, exposure_ns=8*STEP_NS)
    assert result['conclusion'] == summary
    assert result['matched_intervals'] == 8 and result['coincident_over_50ms'] == long_edges
    first = result['edges'][0]
    assert first['step_ns'] == first['contact_ns'] == 60_000_000
    assert first['waits']['ecm_update'] == dict(mutex_ns=5_000, condition_ns=5_000)
    assert first['waits']['render_available']['condition_ns'] == (51_999_800 if condition_wait else 100)
    assert result['formal_slots'] == 0


@pytest.mark.parametrize('fault', ['missing', 'anchor', 'overrun', 'contact'])
def test_step_alignment_refuses_incomplete_or_impossible_coverage(fault):
    lanes, waits = sample()
    if fault == 'missing':
        del waits[STEP_NS]
    if fault == 'anchor':
        _, a, b, c = waits[STEP_NS][0]
        waits[STEP_NS][0] = (81, a, b, c)
    if fault == 'overrun':
        i, a, b, _ = waits[STEP_NS][0]
        waits[STEP_NS][0] = (i, a, b, lanes['world_step'][2*STEP_NS][1]+1)
    if fault == 'contact':
        del lanes['gazebo_contact_receipt'][STEP_NS]
    with pytest.raises(ValueError):
        compare(lanes, waits, earliest_ns=0, exposure_ns=8*STEP_NS)


@pytest.mark.parametrize('fault', [None, 'geometry', 'owner', 'trace', 'library', 'flag'])
def test_full_load_wait_binding_only_changes_sdk_sensor_and_refuses_tampering(tmp_path, fault):
    output = tmp_path / 'artifacts/runs/diagnostic'
    canonical = output / 'python/world.sdf'
    library = output / 'sensor' / SENSOR_NAME
    original = str(tmp_path / 'stable' / SENSOR_NAME)
    source = f'''<sdf version="1.9"><world name="panda_table">
      <plugin name="gz::sim::systems::Sensors" filename="{original}"><render_engine>ogre2</render_engine></plugin>
      <physics><max_step_size>0.001</max_step_size></physics>
      <model name="obstacle"><pose>1 0 0 0 0 0</pose></model>
    </world></sdf>'''.encode()
    canonical.parent.mkdir(parents=True)
    library.parent.mkdir()
    canonical.write_bytes(source)
    library.write_bytes(b'private observer')
    owner = 'f'*64
    binding, data = wait_world_evidence(canonical, original, sha256(library.read_bytes()).hexdigest(), owner)
    sdk_world = Path(binding['world'])
    sdk_world.write_bytes(data)
    xml = ET.fromstring(data)
    plugin = xml.find('.//plugin')
    assert plugin.get('filename') == str(library) and plugin.findtext('panda_wait_trace') == binding['trace']
    plugin.set('filename', original)
    plugin.remove(plugin.find('panda_wait_trace'))
    assert ET.tostring(xml) == ET.tostring(ET.fromstring(source)) and canonical.read_bytes() == source
    if fault == 'geometry':
        sdk_world.write_bytes(data.replace(b'1 0 0', b'2 0 0'))
    elif fault == 'owner':
        owner = 'a'*64
    elif fault == 'trace':
        Path(binding['trace']).touch()
        assert verify_wait_launch(canonical, json.dumps(binding), owner, starting=False) == binding
    elif fault == 'library':
        library.write_bytes(b'unknown binary')
    elif fault == 'flag':
        binding['qualification'] = True
    if fault:
        with pytest.raises(ValueError):
            verify_wait_launch(canonical, json.dumps(binding), owner)
    else:
        assert verify_wait_launch(canonical, json.dumps(binding), owner) == binding


def test_qualification_never_accepts_a_private_sensor_wait_binding():
    for config, result in (({'native_sensor_wait_binding': {}}, {}), ({}, {'native_sensor_wait_binding': {}})):
        assert verify_full_capture_sensor(config, result, b'', b'', {}, {}) == [
            'sensor runtime/world replay: private sensor wait evidence is not qualification evidence',
        ]


def test_near_limit_report_never_changes_or_counts_registered_gaps():
    scope = dict(earliest_ns=0, exposure_ns=8*STEP_NS)
    lanes, waits = sample(duration_ns=46_000_000, wait_ns=40_000_000)
    verdict = compare(lanes, waits, **scope)
    near = explore_near_limit(lanes, waits, **scope)
    assert verdict['coincident_over_50ms'] == 0 and verdict['formal_slots'] == near['formal_slots'] == 0
    assert near['intervals_in_band'] == near['render_condition_share_at_least_80pct'] == 5
    assert near['omitted_registered_over_50ms'] == 0 and 'conclusion' not in near
    lanes, waits = sample()
    near = explore_near_limit(lanes, waits, **scope)
    assert near['intervals_in_band'] == 0 and near['omitted_registered_over_50ms'] == 5


def test_shadow_analysis_uses_equal_exposure_and_counts_over_50_in_over_40():
    reference = sample()
    lanes, waits = sample(long_edges=4, duration_ns=46_000_000, wait_ns=40_000_000)
    for stream in (*lanes.values(), waits):
        del stream[8*STEP_NS]
        del stream[7*STEP_NS]
    a, b = compare_shadow_pair([reference, (lanes, waits)], earliest_ns=0, exposure_ns=6*STEP_NS)
    assert a['matched_intervals'] == b['matched_intervals'] == 6
    assert a['coincident_over_40ms'] == a['coincident_over_50ms'] == 5
    assert b['coincident_over_40ms'] == 4 and b['coincident_over_50ms'] == 0


def test_comparison_never_credits_time_after_the_frozen_window():
    sample_pair = [sample(), sample()]
    a, b = compare_shadow_pair(sample_pair, earliest_ns=2*STEP_NS, latest_ns=6*STEP_NS,
                               exposure_ns=4*STEP_NS)
    assert a == b
    assert (a['begin_sim_ns'], a['end_sim_ns'], a['matched_intervals']) == (2*STEP_NS, 6*STEP_NS, 4)
    with pytest.raises(ValueError, match='insufficient matched'):
        compare_shadow_pair(sample_pair, earliest_ns=2*STEP_NS, latest_ns=5*STEP_NS, exposure_ns=4*STEP_NS)


@pytest.mark.parametrize('a,b,heavy_a,heavy_b,complete,errors,outcome', [
    (50,25,2,2,True,[],'shadow_off_met_directional_diagnostic_target'),
    (50,26,2,2,True,[],'preregistered_shadow_improvement_not_observed'),
    (50,25,2,3,True,[],'preregistered_shadow_improvement_not_observed'),
    (49,2,2,0,True,[],'inconclusive_shadow_baseline_below_50_events'),
    (100,5,4,2,False,[],'inconclusive_shadow_cases_not_comparable_or_complete'),
    (100,5,4,2,True,['branch'],'inconclusive_shadow_cases_not_comparable_or_complete'),
])
def test_shadow_verdict_is_not_awarded_by_workload_gap_counts_alone(a,b,heavy_a,heavy_b,complete,errors,outcome):
    from diagnostics.run_pad_sensor_wait_capture import shadow_verdict
    rows = [dict(coincident_over_40ms=value, coincident_over_50ms=heavy)
            for value, heavy in ((a, heavy_a), (b, heavy_b))]
    assert shadow_verdict(rows,[True,complete],errors)==outcome


@pytest.mark.parametrize('key,cases,field', [
    ('shadow_case', [('shadows_on','true'),('shadows_off','false')], './world/scene/shadows'),
    ('pacing_case', [('pacing_nominal','1.0'),('pacing_055','0.55')], './world/physics/real_time_factor'),
])
def test_private_pair_changes_only_its_registered_world_field(tmp_path,key,cases,field):
    pair = tmp_path / 'artifacts/runs/diagnostic'
    observer = pair / 'sensor' / SENSOR_NAME
    observer.parent.mkdir(parents=True)
    observer.write_bytes(b'same diagnostic')
    original = str(tmp_path / 'stable' / SENSOR_NAME)
    source = f'''<sdf version="1.9"><world name="panda_table">
      <plugin name="gz::sim::systems::Sensors" filename="{original}"><render_engine>ogre2</render_engine></plugin>
      <scene><shadows>true</shadows></scene>
      <physics><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
      <model name="camera"><link name="base"><sensor type="camera" name="rgb"><update_rate>15</update_rate></sensor></link></model>
    </world></sdf>'''.encode()
    normalized = []
    for i,(name,switch) in enumerate(cases):
        canonical = pair / name / 'python/world.sdf'
        canonical.parent.mkdir(parents=True)
        canonical.write_bytes(source)
        owner = 'f'*64
        binding,data = wait_world_evidence(canonical, original, sha256(observer.read_bytes()).hexdigest(),
                                           owner, **{key:name})
        Path(binding['world']).write_bytes(data)
        assert verify_wait_launch(canonical,json.dumps(binding),owner)==binding
        assert binding['observer']==str(observer) and canonical.read_bytes()==source
        xml=ET.fromstring(data)
        assert xml.findtext(field)==switch
        xml.find(field).text='normalized'
        xml.find('.//panda_wait_trace').text='normalized'
        normalized.append(ET.tostring(xml))
        binding[key]=cases[1-i][0]
        with pytest.raises(ValueError):
            verify_wait_launch(canonical,json.dumps(binding),owner)
        if key=='pacing_case':
            with pytest.raises(ValueError):
                wait_world_evidence(canonical,original,sha256(observer.read_bytes()).hexdigest(),owner,
                                    pacing_case=name,shadow_case='shadows_on')
            canonical.write_bytes(source.replace(b'>1.0<',b'>0.80<'))
            with pytest.raises(ValueError,match='original 1.0 real-time factor'):
                wait_world_evidence(canonical,original,sha256(observer.read_bytes()).hexdigest(),owner,pacing_case=name)
    assert normalized[0]==normalized[1]


@pytest.mark.parametrize('rtf,baseline_events,treatment_events,treatment_over_50,complete,errors,expected',[
    (.55,50,25,2,True,[],'pacing_055_met_directional_diagnostic_target'),
    (.57,100,2,0,True,[],'inconclusive_registered_pacing_not_observed'),
    (.49,100,2,0,True,[],'inconclusive_registered_pacing_not_observed'),
    (.55,49,2,0,True,[],'inconclusive_pacing_baseline_below_50_events'),
    (.55,50,26,2,True,[],'preregistered_pacing_improvement_not_observed'),
    (.55,50,10,3,True,[],'preregistered_pacing_improvement_not_observed'),
    (.55,100,2,0,False,[],'inconclusive_pacing_cases_not_comparable_or_complete'),
    (.55,100,2,0,True,['branch'],'inconclusive_pacing_cases_not_comparable_or_complete'),
])
def test_pacing_verdict_needs_actual_pace_and_unchanged_physical_gates(
        rtf,baseline_events,treatment_events,treatment_over_50,complete,errors,expected):
    from diagnostics.run_pad_sensor_wait_capture import pacing_verdict
    rows=[dict(measured_rtf=.733,coincident_over_40ms=baseline_events,coincident_over_50ms=2),
          dict(measured_rtf=rtf,coincident_over_40ms=treatment_events,coincident_over_50ms=treatment_over_50)]
    assert pacing_verdict(rows,[True,complete],errors)==expected


def test_central_deferral_binds_native_refusal_and_preserves_both_slots(monkeypatch,tmp_path):
    from diagnostics import run_pad_sensor_wait_capture as capture
    from panda_manipulation.rgbd_bridge_partition import EXIT_RUNTIME_KEY,ORDERED_RGBD_EXIT,ORDERED_ACQUISITION_EXIT
    monkeypatch.setattr(capture,'PRIVATE',tmp_path)
    monkeypatch.setattr(capture,'task_argv',lambda scene,out,snapshot,runtime:['task',scene,str(out)])
    monkeypatch.setattr(capture,'source_argv',lambda out,scene,runtime:['source',scene])
    out=tmp_path/'central'
    mode=capture.PAIR_MODES[capture.CENTRAL_DEFERRAL_PAIR_POLICY]
    runtime={capture.regression_scene.PACING_KEY:capture.regression_scene.PACED_055,
             EXIT_RUNTIME_KEY:dict(policy=ORDERED_RGBD_EXIT,bridge_sha256='a'*64)}
    ref=dict(scene_id=mode.scene,result_sha256='sealed',first_observed_gap='world_step_gap_observed',
        analysis=dict(stage='cartesian_pre_place_transfer_stage_2_of_4',controller_commanded=False,
                      bracket_contacts_bilateral=True,publication_gap_already_over_limit=True,formal_slots=0))
    plan=dict(policy=capture.CENTRAL_DEFERRAL_PAIR_POLICY,scene=mode.scene,retries=0,formal_slots=0,
        order=list(mode.cases),metric=mode.metric,runtime=runtime,reference=ref,reference_sha256='sealed',
        acquire=capture.source_argv(out,mode.scene,runtime),observer_sha256='baseline',
        treatment_observer_sha256='treatment',smoke_sha256='s1',treatment_smoke_sha256='s2',
        step_sha256='step',tasks={name:capture.task_argv(mode.scene,out/name/'python',out/'source/snapshot.json',runtime)
                                  for name in mode.cases})
    baseline,treatment=(capture.slot_plan(out,plan,name) for name in mode.cases)
    assert baseline['scene']==treatment['scene']==capture.SCENE
    assert baseline['observer_sha256']=='baseline' and treatment['observer_sha256']=='treatment'
    assert baseline['runtime']==treatment['runtime']==runtime
    with pytest.raises(ValueError,match='sealed paced central'):
        capture.require_pair(out,dict(plan,reference=dict(ref,first_observed_gap='dds')))
    wrong=dict(runtime,**{EXIT_RUNTIME_KEY:dict(runtime[EXIT_RUNTIME_KEY],policy=ORDERED_ACQUISITION_EXIT)})
    with pytest.raises(ValueError,match='sealed paced central'):
        capture.require_pair(out,dict(plan,runtime=wrong))
    with pytest.raises(ValueError,match='not the frozen comparison'):
        capture.require_pair(out,dict(plan,replication_block='ab'))


def test_pacing_plan_requires_original_descent_refusal_and_unchanged_command(monkeypatch,tmp_path):
    from diagnostics import run_pad_sensor_wait_capture as capture
    monkeypatch.setattr(capture,'PRIVATE',tmp_path)
    monkeypatch.setattr(capture,'task_argv',lambda scene,out,snapshot,runtime:['same',scene,str(out),str(snapshot)])
    mode=capture.PAIR_MODES[capture.PACING_PAIR_POLICY]
    out=tmp_path/'pair'
    module=capture.sensor_runtime
    reference=dict(scene_id=module.PACING_SCENE,result_sha256='sealed',
                   analysis=dict(stage='cartesian_place_descent_stage_2_of_6',controller_commanded=False,
                                 bracket_contacts_bilateral=True,publication_gap_already_over_limit=True,formal_slots=0))
    plan=dict(policy=capture.PACING_PAIR_POLICY,scene=mode.scene,retries=0,formal_slots=0,order=list(mode.cases),
              metric=mode.metric,runtime={},reference=reference,reference_sha256='sealed',
              observer_sha256='observer',step_sha256='step',tasks={
                  name:capture.task_argv(mode.scene,out/name/'python',out/'source/snapshot.json',{}) for name in mode.cases})
    slot=capture.slot_plan(out,plan,'pacing_055')
    assert slot['pacing_case']=='pacing_055' and 'shadow_case' not in slot
    with pytest.raises(ValueError,match='pacing reference hash differs'):
        capture.require_pair(out,dict(plan,reference_sha256='different'))
    with pytest.raises(ValueError,match='not the frozen comparison'):
        capture.require_pair(out,dict(plan,tasks=dict(plan['tasks'],pacing_055=['altered timeout'])))
    with pytest.raises(ValueError,match='sealed positive-Y'):
        capture.require_pair(out,dict(plan,reference=dict(reference,scene_id='other')))


@pytest.mark.parametrize('events,near,far,complete,expected', [
    (10,30,5,True,'bounded_render_deferral_met_directional_target'),
    (10,31,5,True,'preregistered_deferral_improvement_not_observed'),
    (10,15,6,True,'preregistered_deferral_improvement_not_observed'),
    (4,15,0,True,'inconclusive_deferral_baseline_below_5_events'),
    (10,15,0,False,'inconclusive_deferral_cases_not_comparable_or_complete'),
])
def test_deferral_verdict_uses_registered_exposure_and_complete_runs(events,near,far,complete,expected):
    from diagnostics.run_pad_sensor_wait_capture import deferral_verdict
    rows=[dict(coincident_over_40ms=30,coincident_over_50ms=events),
          dict(coincident_over_40ms=near,coincident_over_50ms=far)]
    assert deferral_verdict(rows,[True,complete],[],{'deferred_steps':1}) == expected
    assert deferral_verdict(rows,[True,True],[],{'deferred_steps':0}) == 'inconclusive_deferral_not_exercised'


def test_deferral_switches_only_the_private_library_and_trace(tmp_path):
    from panda_manipulation.sensor_runtime import DEFERRAL_CASES
    pair=tmp_path/'artifacts/runs/diagnostic'
    original=str(tmp_path/'stable'/SENSOR_NAME)
    source=(f'<sdf><world name="panda_table"><plugin name="gz::sim::systems::Sensors" filename="{original}"/>'
            '<physics><real_time_factor>0.55</real_time_factor><max_step_size>0.001</max_step_size></physics>'
            '<model name="rgbd"><link name="link"><sensor name="camera" type="rgbd_camera">'
            '<update_rate>10</update_rate></sensor></link></model></world></sdf>').encode()
    normalized=[]
    for name in DEFERRAL_CASES:
        canonical=pair/name/'python/world.sdf'
        canonical.parent.mkdir(parents=True)
        canonical.write_bytes(source)
        observer=pair/name/'sensor'/SENSOR_NAME
        observer.parent.mkdir()
        observer.write_text(name)
        owner='d'*64
        sha=sha256(observer.read_bytes()).hexdigest()
        proof,data=wait_world_evidence(canonical,original,sha,owner,deferral_case=name)
        assert proof['observer']==str(observer)
        assert proof['qualification'] is False and proof['deferral_case']==name
        Path(proof['world']).write_bytes(data)
        assert verify_wait_launch(canonical,json.dumps(proof),owner)==proof
        wrong=DEFERRAL_CASES[1-DEFERRAL_CASES.index(name)]
        with pytest.raises(ValueError):
            verify_wait_launch(canonical,json.dumps(dict(proof,deferral_case=wrong)),owner)
        xml=ET.fromstring(data)
        plugin=xml.find('.//plugin')
        plugin.set('filename',original)
        plugin.remove(plugin.find('panda_wait_trace'))
        normalized.append(ET.tostring(xml))
    assert normalized[0]==normalized[1]==ET.tostring(ET.fromstring(source))


def test_deferral_plan_rejects_duplicated_observer_or_unpaced_input(monkeypatch,tmp_path):
    from diagnostics import run_pad_sensor_wait_capture as capture
    monkeypatch.setattr(capture,'PRIVATE',tmp_path)
    monkeypatch.setattr(capture,'task_argv',lambda scene,out,snapshot,runtime:['same',scene,str(out),str(snapshot)])
    mode=capture.PAIR_MODES[capture.DEFERRAL_PAIR_POLICY]
    out=tmp_path/'pair'
    runtime={capture.regression_scene.PACING_KEY:capture.regression_scene.PACED_055}
    ref=dict(scene_id=mode.scene,result_sha256='sealed',
             analysis=dict(stage='cartesian_place_descent_stage_1_of_6',controller_commanded=False,
                           bracket_contacts_bilateral=True,publication_gap_already_over_limit=True,formal_slots=0))
    plan=dict(policy=capture.DEFERRAL_PAIR_POLICY,scene=mode.scene,retries=0,formal_slots=0,
              order=list(mode.cases),metric=mode.metric,runtime=runtime,reference=ref,reference_sha256='sealed',
              observer_sha256='baseline',treatment_observer_sha256='treatment',
              smoke_sha256='baseline smoke',treatment_smoke_sha256='treatment smoke',step_sha256='step',
              acquire=capture.source_argv(out,mode.scene,runtime),tasks={
                  name:capture.task_argv(mode.scene,out/name/'python',out/'source/snapshot.json',runtime) for name in mode.cases})
    assert capture.slot_plan(out,plan,mode.cases[0])['observer_sha256']=='baseline'
    assert capture.slot_plan(out,plan,mode.cases[1])['observer_sha256']=='treatment'
    with pytest.raises(ValueError,match='observer pair'):
        capture.require_pair(out,dict(plan,treatment_observer_sha256='baseline'))
    with pytest.raises(ValueError,match='acquisition differs'):
        capture.require_pair(out,dict(plan,acquire=plan['acquire'][:-2]))
    with pytest.raises(ValueError,match='sealed paced negative-Y'):
        capture.require_pair(out,dict(plan,runtime={}))
    reverse=dict(plan,replication_block='ba',order=list(mode.cases[::-1]))
    assert capture.slot_plan(out,reverse,mode.cases[0])['observer_sha256']=='baseline'
    with pytest.raises(ValueError,match='not the frozen comparison'):
        capture.require_pair(out,dict(reverse,order=list(mode.cases)))
    treated=mode.cases[1]
    home=dict(plan,home_check=True,order=[treated],tasks={treated:plan['tasks'][treated]})
    home_slot=capture.slot_plan(out,home,treated)
    assert home_slot['observer_sha256']=='treatment' and home_slot['home_check'] is True
    assert capture.slot_plan(out,dict(home,executor_witness=True),treated)['executor_witness'] is True
    deferred_gc=dict(home,executor_witness=True,defer_close_hold_gc=True)
    assert capture.slot_plan(out,deferred_gc,treated)['defer_close_hold_gc'] is True
    with pytest.raises(ValueError,match='requires the single Home executor'):
        capture.require_pair(out,dict(home,defer_close_hold_gc=True))
    with pytest.raises(ValueError,match='restricted to the single Home'):
        capture.require_pair(out,dict(plan,executor_witness=True))
    with pytest.raises(ValueError,match='slot was not authorized'):
        capture.slot_plan(out,home,mode.cases[0])
    with pytest.raises(ValueError,match='single treatment slot'):
        capture.require_pair(out,dict(home,replication_block='ba'))


@pytest.mark.parametrize('second,verdict', [
    ({},'replicated_directional_target_met'),
    ({'above_50ms':[0,0]},'inconclusive_insufficient_prospective_baseline_gaps'),
    ({'above_50ms':[3,4]},'registered_replication_target_not_met'),
    ({'above_40ms':[20,21]},'registered_replication_target_not_met'),
    ({'complete':[True,False]},'inconclusive_incomplete_or_unmatched_blocks'),
    ({'errors':['invalid order']},'inconclusive_incomplete_or_unmatched_blocks'),
])
def test_replication_keeps_each_prospective_block_and_does_not_promote(second,verdict):
    from diagnostics.run_pad_deferral_replication import score
    a=dict(above_50ms=[3,0],above_40ms=[20,0],complete=[True,True],deferral_exercised=True,errors=[])
    b=dict(a,**second)
    result=score([a,b])
    assert result['conclusion']==verdict
    assert not result['promote_runtime'] and result['formal_slots']==0
    assert score([a])['conclusion']=='inconclusive_incomplete_or_unmatched_blocks'
