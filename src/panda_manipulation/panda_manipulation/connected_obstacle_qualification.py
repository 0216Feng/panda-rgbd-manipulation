"""New-purpose six-slot qualification; old centered and development inputs are not admissible."""
from . import stock_obstacle_qualification as old
from .stock_pinch_support import PALM_SHA
from .outside_grasp import CLEAR_PALM
from .outside_time_law import SHAPE_V2

POLICY='release_connected_stock_obstacle_qualification_v1'
SPEC=dict(old.SPEC,candidate=CLEAR_PALM,palm_mesh_sha256=PALM_SHA,nominal_open_floor_m=.005,
          loaded_command_floor_m=.005,shape_policy=SHAPE_V2,joint_curve_tolerance_rad=1e-5,
          python_carry_duration_limit_s=30.,python_carry_length_limit_rad=4.5,
          timing_scope='both verify canonical timing; Python may use a geometrically certified new time law only after a derivative refusal',
          released_retreat_scope='original phase-specific collision and finite clearance check, independent physical upright goal')
parent=old.parent;canonical=old.canonical;envelope=old.envelope;SOURCE_FILES=old.SOURCE_FILES
_registered=old.StockProtocol(POLICY,SPEC)
plan=_registered.plan
initial_journal=_registered.initial_journal
source_capture_binding=_registered.source_capture_binding
validate_binding=_registered.validate_binding
validate_journal=_registered.validate_journal
make_corpus=_registered.make_corpus
summary=_registered.summary


def task_command(cmd,backend):
    return old.task_command(cmd,backend)+(['--native-model-palm-clearance'] if backend=='native' else
        ['--model-palm-clearance','--online-outside-connection','--outside-shape-timing'])


def capture_errors(backend,cfg,task,*,directory):
    return old.capture_errors(backend,cfg,task,connected=True,directory=directory)
