"""Prospective, fresh-input obstacle qualification with one fixed pick geometry across layouts."""
from . import connected_obstacle_qualification as previous
from . import stock_obstacle_qualification as stock
from .outside_grasp import PITCHED

POLICY='stock_pivot40_obstacle_qualification_v1'
SPEC=dict(previous.SPEC,candidate=PITCHED,stock_pitch_deg=40,approach_half_angle_deg=20,
          release_grid='original nine plus eight midpoints; at most three Python seeds per pick',
          calibrated_native_floor_m=.005,development_capture_import=False)
parent=stock.parent;canonical=stock.canonical;envelope=stock.envelope;SOURCE_FILES=stock.SOURCE_FILES
_registered=stock.StockProtocol(POLICY,SPEC)
plan=_registered.plan
initial_journal=_registered.initial_journal
source_capture_binding=_registered.source_capture_binding
validate_binding=_registered.validate_binding
validate_journal=_registered.validate_journal
make_corpus=_registered.make_corpus
summary=_registered.summary


def task_command(cmd,backend):
    grid='--native-release-midpoints' if backend=='native' else '--outside-release-midpoints'
    return previous.task_command(cmd,backend)+[grid,'--stock-pitch-compensation']


def capture_errors(backend,cfg,task,*,directory):
    return stock.capture_errors(backend,cfg,task,directory=directory,connected=True,pitched=True)
