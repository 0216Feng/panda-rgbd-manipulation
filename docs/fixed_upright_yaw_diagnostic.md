[English](fixed_upright_yaw_diagnostic.md) | [简体中文](fixed_upright_yaw_diagnostic.zh-CN.md)

# Fixed upright grasp diagnostic

After observing payload rotation during a simulated lift, the Python task
runner can select the original upright 0 or 270 degree candidate explicitly:
`diagnostic_fixed_upright_yaw0_v1` or `diagnostic_fixed_upright_yaw270_v1`
via `--grasp-selection-policy`. Both are opt-in and require the controlled
shared-candidate, upright seed-first, final timing and clearance path.

The inventory, planning order, IK seeds, candidate poses and normal feasibility
checks remain unchanged. The diagnostic selects only the designated candidate
from the normally eligible results. It neither chooses another candidate nor
uses joint-margin fallback when the designated result is unavailable. Each
physical close rechecks the candidate ID and actual orientation. This does
not relax the attachment pose check or any contact and collision limits.

A matched diagnostic uses one RGB-D snapshot and two fresh worlds. Keep the
original verdicts even if a designated candidate never reaches lift. Random
planner output and different kinematic branches remain possible, so a two-run
diagnostic cannot establish yaw causality, reliability, or release acceptance.
