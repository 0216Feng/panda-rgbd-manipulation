"""Shared explicit sensor selection and read-only owned SDK file identity."""
from copy import deepcopy
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import time
from math import isfinite
import xml.etree.ElementTree as ET

SDK = Path('/opt/ros/jazzy/lib/ros_gz_sim/gzserver')
STOCK_SENSOR = Path('/opt/ros/jazzy/opt/gz_sim_vendor/lib/gz-sim-8/plugins/libgz-sim-sensors-system.so')
SENSOR_NAME = 'libgz-sim-sensors-system.so'
SENSOR_LIBRARY_PATTERN = re.compile(r'libgz-sim(?:8)?-sensors-system\.so(?:\.\d+)*')
WAIT_ENV = 'PANDA_NATIVE_SENSOR_WAIT_BINDING'
WAIT_POLICY = 'private_native_sensor_wait_world_v1'
SHADOW_CASES = ('shadows_on', 'shadows_off')
PACING_CASES = ('pacing_nominal', 'pacing_055')
PACING_SCENE = 'obstacle.positive_y_barrier.01'
DEFERRAL_CASES = ('render_serial', 'render_deferred')
DEFERRAL_SCENE = 'obstacle.negative_y_barrier.01'
BOUNDED_RENDER_KEY = 'serialized_sensor_render_policy'
BOUNDED_RENDER_POLICY = 'panda_serialized_bounded_periodic_render_20ms_v1'


class SensorRuntimePending(ValueError):
    """A direct SDK or its sensor library has not appeared during startup yet."""

def select_sensor_library(root, implementation, *, stock_sensor=STOCK_SENSOR):
    if implementation not in ('stock', 'serialized'):raise ValueError('unknown sensor implementation')
    root = Path(root).resolve()
    path = (stock_sensor if implementation == 'stock' else
            root / 'install/panda_gazebo_sensors/lib/panda_gazebo_sensors' / SENSOR_NAME).resolve(strict=True)
    if not path.is_file():raise ValueError('sensor library is not a regular file')
    return dict(policy='sdk_sensor_selection_v2', implementation=implementation,
                library_path=str(path), sha256=sha256(path.read_bytes()).hexdigest())


def sensor_environment(environment, selection):
    result = environment.copy()
    directory = str(Path(selection['library_path']).parent)
    inherited = result.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '').split(os.pathsep)
    result['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join([directory] + [value for value in inherited if value and value != directory])
    return result


def verify_selected_sensor(mapped_paths, selection):
    expected = Path(selection['library_path'])
    sensors = {path for path in mapped_paths if SENSOR_LIBRARY_PATTERN.fullmatch(path.name)}
    if sensors != {expected}:
        raise ValueError(f'actual mapped sensor libraries {sorted(str(path) for path in sensors)!r} differ from expected {str(expected)!r}')
    if sha256(expected.read_bytes()).hexdigest() != selection['sha256']:
        raise ValueError('selected sensor library changed after preflight')
    return dict(selection)


def bind_sensor_world(source, selection):
    root = ET.fromstring(source, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    worlds = root.findall('./world')
    sensors = [element for element in root.findall('.//plugin') if element.get('name') == 'gz::sim::systems::Sensors']
    if (root.tag != 'sdf' or len(worlds) != 1 or len(sensors) != 1
            or sensors[0] not in worlds[0].findall('./plugin')
            or sensors[0].get('filename') != 'gz-sim-sensors-system'):
        raise ValueError('world must have exactly one original world-level Sensors plugin')
    selected = Path(selection['library_path'])
    if not selected.is_absolute():raise ValueError('sensor binding requires an absolute library path')
    sensor = sensors[0]; attributes = dict(sensor.attrib)
    normalized_base = ET.tostring(root, encoding='utf-8')
    sensor.set('filename', str(selected))
    derived = ET.tostring(root, encoding='utf-8', xml_declaration=True)
    sensor.attrib.clear(); sensor.attrib.update(attributes)
    if ET.tostring(root, encoding='utf-8') != normalized_base:
        raise ValueError('non-plugin world content changed while binding sensor')
    return derived, dict(policy='sdk_absolute_sensor_world_v1', base_world_sha256=sha256(source).hexdigest(),
        derived_world_sha256=sha256(derived).hexdigest(), normalized_base_xml_sha256=sha256(normalized_base).hexdigest(),
        original_sensor_filename=attributes['filename'], selected_sensor_filename=str(selected),
        only_sensor_plugin_filename_changed=True, world_geometry_changed=False)


def prepare_sensor_world(source, selection, binding=None):
    method = binding or ('absolute_sdf' if selection['implementation'] == 'serialized' else 'search_path')
    if method == 'absolute_sdf':
        world, record = bind_sensor_world(source, selection)
        return world, record, method
    if method != 'search_path':raise ValueError('unknown sensor world binding')
    return source, None, method


def bind_wait_world(source, original, observer, trace, *, shadow_case=None, pacing_case=None):
    root = ET.fromstring(source, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    worlds = root.findall('./world')
    sensors = [p for p in root.findall('.//plugin') if p.get('name') == 'gz::sim::systems::Sensors']
    if (root.tag != 'sdf' or len(worlds) != 1 or worlds[0].get('name') != 'panda_table'
            or len(sensors) != 1 or sensors[0] not in worlds[0].findall('plugin')
            or sensors[0].get('filename') != original or root.findall('.//panda_wait_trace')
            or not Path(original).is_absolute() or not observer.is_absolute() or not trace.is_absolute()):
        raise ValueError('unexpected source world or observer paths')
    if shadow_case is not None and pacing_case is not None:
        raise ValueError('wait diagnostic allows only one world intervention')
    sensors[0].set('filename', str(observer))
    ET.SubElement(sensors[0], 'panda_wait_trace').text = str(trace)
    if shadow_case is not None:
        shadows = worlds[0].findall('./scene/shadows')
        if shadow_case not in SHADOW_CASES or len(shadows) != 1 or shadows[0].text != 'true':
            raise ValueError('shadow pair requires one original enabled scene shadow flag')
        if shadow_case == 'shadows_off':
            shadows[0].text = 'false'
    if pacing_case is not None:
        factors = worlds[0].findall('./physics/real_time_factor')
        if pacing_case not in PACING_CASES or len(factors) != 1 or factors[0].text != '1.0':
            raise ValueError('pacing pair requires the original 1.0 real-time factor')
        if pacing_case == 'pacing_055':
            factors[0].text = '0.55'
    return ET.tostring(root, encoding='utf-8', xml_declaration=True)


def wait_world_evidence(canonical, original, observer_sha, owner, *, shadow_case=None, pacing_case=None,
                        deferral_case=None):
    """Derive only the SDK input; the checked planning world and snapshot stay untouched."""
    canonical = Path(canonical)
    cases = [(name, names) for name, names in ((shadow_case, SHADOW_CASES), (pacing_case, PACING_CASES),
                                             (deferral_case, DEFERRAL_CASES)) if name is not None]
    if len(cases) > 1:
        raise ValueError('wait diagnostic allows only one world intervention')
    case, case_names = cases[0] if cases else (None, ())
    root_index = 3 if cases else 2
    if (not canonical.is_absolute() or len(canonical.parents)<=root_index+1 or canonical.name != 'world.sdf'
            or canonical.parent.name != 'python' or canonical.parents[root_index].name != 'runs'
            or canonical.parents[root_index+1].name != 'artifacts' or canonical.resolve(strict=True) != canonical
            or (case is not None and (case not in case_names or canonical.parents[1].name != case))
            or not re.fullmatch('[0-9a-f]{64}', owner or '')):
        raise ValueError('sensor wait observer requires an owned private task directory')
    observer = canonical.parents[1 if deferral_case is not None else root_index-1] / 'sensor' / SENSOR_NAME
    trace = canonical.with_name('sensor-wait.csv')
    derived = canonical.with_name('sensor-wait-world.sdf')
    if observer.resolve(strict=True) != observer or observer == Path(original):
        raise ValueError('observer must be a separate regular private library')
    if sha256(observer.read_bytes()).hexdigest() != observer_sha:
        raise ValueError('sensor wait library fingerprint differs')
    source = canonical.read_bytes()
    data = bind_wait_world(source, original, observer, trace, shadow_case=shadow_case, pacing_case=pacing_case)
    record = dict(policy=WAIT_POLICY, owner=owner, original=original, observer=str(observer),
                  observer_sha256=observer_sha, canonical_sha256=sha256(source).hexdigest(),
                  world=str(derived), world_sha256=sha256(data).hexdigest(), trace=str(trace),
                  qualification=False)
    if shadow_case is not None:
        record['shadow_case'] = shadow_case
    if pacing_case is not None:
        record['pacing_case'] = pacing_case
    if deferral_case is not None:
        record['deferral_case'] = deferral_case
    return record, data


def verify_wait_launch(canonical, envelope, owner, *, starting=True):
    requested = json.loads(envelope)
    expected, data = wait_world_evidence(canonical, requested['original'], requested['observer_sha256'], owner,
                                         shadow_case=requested.get('shadow_case'), pacing_case=requested.get('pacing_case'),
                                         deferral_case=requested.get('deferral_case'))
    path = Path(expected['world'])
    if (requested != expected or path.resolve(strict=True) != path or path.read_bytes() != data
            or (starting and Path(expected['trace']).exists())):
        raise ValueError('derived SDK world or wait trace differs from its private binding')
    return expected


def _render_policy(library, implementation):
    if BOUNDED_RENDER_POLICY.encode('ascii') + b'\0' not in library:
        return None
    if (implementation != 'serialized' or b'panda_wait_trace\0' in library
            or b'PANDA_PERIODIC_RENDER_DEFER' in library):
        raise ValueError('bounded pad sensor requires an uninstrumented serialized library')
    return BOUNDED_RENDER_POLICY


def freeze_sensor_runtime(selection, *, sdk=SDK):
    selected = deepcopy(selection)
    if selected.get('policy') != 'sdk_sensor_selection_v2' or selected.get('implementation') not in ('stock', 'serialized'):
        raise ValueError('selected sensor policy differs')
    path = Path(selected['library_path']).resolve(strict=True)
    library = path.read_bytes()
    if str(path) != selected['library_path'] or sha256(library).hexdigest() != selected['sha256']:
        raise ValueError('selected sensor changed before runtime freeze')
    executable = Path(sdk).resolve(strict=True)
    frozen = dict(policy='pinned_sdk_sensor_runtime_v1', sdk_path=str(executable),
                  sdk_sha256=sha256(executable.read_bytes()).hexdigest(), selected_sensor=selected)
    render = _render_policy(library, selected['implementation'])
    if render is not None:
        frozen[BOUNDED_RENDER_KEY] = render
    return frozen


def bounded_pad_sensor_runtime(root, source_world, *, sdk=SDK):
    """Select the separately built pad runtime without changing the frozen v2 identity."""
    from .sensor_regression import SPEC

    selection = select_sensor_library(root, 'serialized')
    frozen = freeze_sensor_runtime(selection, sdk=sdk)
    if BOUNDED_RENDER_KEY not in frozen:
        return None
    if (frozen['sdk_sha256'] != SPEC['sdk_sha256'] or sha256(source_world).hexdigest() != SPEC['base_world_sha256']
            or selection['sha256'] == SPEC['sensor_sha256']):
        raise ValueError('bounded pad sensor requires the original SDK and unbound world, and a distinct library')
    derived, _, _ = prepare_sensor_world(source_world, selection, SPEC['sensor_binding'])
    return {BOUNDED_RENDER_KEY: BOUNDED_RENDER_POLICY, 'selected_sensor_runtime': frozen,
            'base_runtime_reference_world_sha256': sha256(derived).hexdigest()}


def runtime_file_errors(runtime):
    try:
        if runtime['policy'] != 'pinned_sdk_sensor_runtime_v1':raise ValueError('runtime policy differs')
        if sha256(Path(runtime['sdk_path']).read_bytes()).hexdigest() != runtime['sdk_sha256']:
            raise ValueError('SDK executable changed')
        selection = runtime['selected_sensor']
        library = Path(selection['library_path']).read_bytes()
        if sha256(library).hexdigest() != selection['sha256']:
            raise ValueError('selected sensor file changed')
        render = _render_policy(library, selection['implementation'])
        if ((BOUNDED_RENDER_KEY in runtime) != (render is not None) or runtime.get(BOUNDED_RENDER_KEY) != render):
            raise ValueError('frozen sensor render policy differs from the installed library')
        return []
    except (KeyError, OSError, TypeError, ValueError) as error:return [str(error)]


def read_owned_sdk_sensor(log_path, group, environment, runtime, *, proc_root=Path('/proc'), observe_maps=None,
                          worker_profile='stock'):
    """No debugger, attach permission, process signal or ROS request is involved."""
    matches = re.findall(r'\[INFO\] \[gzserver-\d+\]: process started with pid \[(\d+)\]', log_path.read_text())
    if not matches:raise SensorRuntimePending('direct native SDK process not yet logged')
    if len(matches) != 1:raise ValueError('unique direct native SDK process missing')
    pid = int(matches[0]); base = proc_root / str(pid)

    def identity():
        fields = (base / 'stat').read_text().rsplit(')', 1)[1].split()
        tracers = re.findall(r'^TracerPid:\s*(\d+)\s*$', (base / 'status').read_text(), re.MULTILINE)
        if tracers != ['0']:raise ValueError('SDK is traced or trace identity is missing')
        return dict(pid=pid, state=fields[0], parent=int(fields[1]), group=int(fields[2]),
                    start_ticks=int(fields[19]), executable=str((base / 'exe').resolve(strict=True)), tracer_pid=0)

    before = identity()
    if (before['parent'] != group or before['group'] != group or before['state'] in ('Z', 'X', 'T', 't')
            or before['executable'] != runtime['sdk_path']
            or os.fsencode('GZ_PARTITION=' + environment['GZ_PARTITION']) not in (base / 'environ').read_bytes().split(b'\0')):
        raise ValueError('native SDK ownership/executable/partition differs')
    if runtime_file_errors(runtime):raise ValueError('frozen SDK/sensor files changed')
    mapped = set()
    lines = (base / 'maps').read_text().splitlines()
    for line in lines:
        fields = line.split(None, 5)
        if len(fields) != 6:continue
        path = fields[5]
        if SENSOR_LIBRARY_PATTERN.fullmatch(Path(path.removesuffix(' (deleted)')).name):
            if path.endswith(' (deleted)'):raise ValueError('SDK sensor map references deleted file')
            mapped.add(Path(path).resolve(strict=True))
    if not mapped:raise SensorRuntimePending('SDK sensor library not yet mapped')
    selection = verify_selected_sensor(mapped, runtime['selected_sensor'])
    extra = {} if observe_maps is None else {'diagnostic_maps': observe_maps(lines)}
    if worker_profile!='stock':
        from .sdk_render_workers import EIGHT,observe,verify
        if worker_profile!=EIGHT:raise ValueError('unknown SDK raster worker profile')
        receipt=observe(base)
        verify(receipt,before['pid'])
        extra['raster_workers']=receipt
    after = identity()
    if any(before[key] != after[key] for key in ('pid', 'parent', 'group', 'start_ticks', 'executable')) or after['state'] in ('Z', 'X', 'T', 't'):
        raise ValueError('native SDK identity changed while reading maps')
    if runtime_file_errors(runtime):raise ValueError('frozen SDK/sensor files changed during map read')
    return dict(policy='owned_sdk_sensor_maps_v1', identity=before, selected_sensor=selection,
                sdk_sha256=runtime['sdk_sha256'], observed_monotonic_s=time.monotonic(),
                actual_process_maps=True, read_only=True, debugger_involved=False, process_signals_sent=False, **extra)


class SensorRuntimeObserver:
    """One runtime map observation in an existing loop, not a motion interlock."""
    def __init__(self, runtime, *, observe_maps=None, worker_profile='stock'):
        self.runtime = deepcopy(runtime)
        self.observation = None
        self.errors = []
        self.next_poll = 0.
        self.observe_maps = observe_maps
        self.worker_profile = worker_profile

    def tick(self, log_path, group, environment, now):
        if self.observation is not None or self.errors or now < self.next_poll:return
        self.next_poll = now + .2
        try:
            kwargs = {} if self.observe_maps is None else {'observe_maps': self.observe_maps}
            if self.worker_profile!='stock':kwargs['worker_profile']=self.worker_profile
            self.observation = read_owned_sdk_sensor(log_path, group, environment, self.runtime, **kwargs)
        except SensorRuntimePending:
            pass
        except (OSError, ValueError, TypeError, KeyError, IndexError) as error:
            self.errors.append(str(error))

    def report(self):
        file_errors = runtime_file_errors(self.runtime)
        errors = self.errors[:] + file_errors
        if self.observation is None:errors.append('owned selected SDK sensor observation missing')
        return dict(policy='full_capture_sensor_runtime_v1', frozen_runtime=self.runtime,
                    observed_sdk=self.observation, errors=errors, files_unchanged=not file_errors,
                    verified=not errors, scope='one untraced pre-stop SDK map observation, not a motion admission interlock')


def prepare_capture_sensor(root, source, implementation=None, binding=None):
    if implementation is None:
        if binding is not None:raise ValueError('sensor binding requires an explicit implementation')
        return source, None, None, None
    selection = select_sensor_library(root, implementation)
    frozen = freeze_sensor_runtime(selection)
    world, record, method = prepare_sensor_world(source, selection, binding)
    return world, record, method, frozen


def verify_full_capture_sensor(config, result, derived, base, spec, expected_runtime):
    """Independently replay v2 selection/world evidence without touching live files."""
    try:
        if 'native_sensor_wait_binding' in config or 'native_sensor_wait_binding' in result:
            raise ValueError('private sensor wait evidence is not qualification evidence')
        if expected_runtime is None:raise ValueError('frozen cohort sensor runtime missing')
        frozen=config['selected_sensor_runtime_before'];report=result['selected_sensor_runtime']
        if frozen!=expected_runtime or frozen['policy']!='pinned_sdk_sensor_runtime_v1':
            raise ValueError('capture sensor runtime differs from frozen cohort')
        selection=frozen['selected_sensor']
        if (selection['policy']!='sdk_sensor_selection_v2' or selection['implementation']!=spec['sensor_implementation']
                or selection['sha256']!=spec['sensor_sha256'] or frozen['sdk_sha256']!=spec['sdk_sha256']
                or frozen.get(BOUNDED_RENDER_KEY)!=spec.get(BOUNDED_RENDER_KEY)
                or config['sensor_implementation']!=spec['sensor_implementation'] or config['sensor_binding']!=spec['sensor_binding']):
            raise ValueError('explicit sensor policy/file pin differs')
        if (report['policy']!='full_capture_sensor_runtime_v1' or report['frozen_runtime']!=frozen
                or report['verified'] is not True or report['files_unchanged'] is not True or report['errors']!=[]):
            raise ValueError('sensor observation incomplete or files changed')
        observed=report['observed_sdk'];identity=observed['identity']
        if (observed['policy']!='owned_sdk_sensor_maps_v1' or observed['selected_sensor']!=selection
                or observed['sdk_sha256']!=spec['sdk_sha256'] or observed['actual_process_maps'] is not True
                or observed['read_only'] is not True or observed['debugger_involved'] is not False
                or observed['process_signals_sent'] is not False or type(identity['tracer_pid']) is not int or identity['tracer_pid']!=0
                or identity['executable']!=frozen['sdk_path'] or identity['state'] in ('Z','X','T','t')):
            raise ValueError('actual untraced owned SDK sensor evidence differs')
        if (any(type(identity[key]) is not int or identity[key]<=0 for key in ('pid','parent','group','start_ticks'))
                or identity['parent']!=identity['group'] or type(observed['observed_monotonic_s']) not in (int,float)
                or not isfinite(observed['observed_monotonic_s']) or observed['observed_monotonic_s']<=0):
            raise ValueError('owned SDK identity/time malformed')
        binding=config['sensor_world_binding']
        if (sha256(base).hexdigest()!=spec['base_world_sha256'] or sha256(derived).hexdigest()!=spec['fixed_world_sha256']
                or binding['policy']!='sdk_absolute_sensor_world_v1' or binding['base_world_sha256']!=spec['base_world_sha256']
                or binding['derived_world_sha256']!=spec['fixed_world_sha256']
                or binding['selected_sensor_filename']!=selection['library_path']
                or binding['only_sensor_plugin_filename_changed'] is not True or binding['world_geometry_changed'] is not False):
            raise ValueError('derived world binding differs')
        parser=lambda value:ET.fromstring(value,parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
        original=parser(base);root=parser(derived)
        sensors=[node for node in root.findall('.//plugin') if node.get('name')=='gz::sim::systems::Sensors']
        if len(sensors)!=1 or sensors[0] not in root.findall('./world/plugin') or sensors[0].get('filename')!=selection['library_path']:
            raise ValueError('derived Sensors entry is ambiguous or wrong')
        sensors[0].set('filename','gz-sim-sensors-system')
        normalized=ET.tostring(original,encoding='utf-8')
        if ET.tostring(root,encoding='utf-8')!=normalized or sha256(normalized).hexdigest()!=binding['normalized_base_xml_sha256']:
            raise ValueError('non-plugin world content changed')
        return []
    except (KeyError,TypeError,ValueError,AttributeError,ET.ParseError) as error:
        return ['sensor runtime/world replay: '+str(error)]
