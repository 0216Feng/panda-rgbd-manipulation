[English](explicit_goal_suite.md) | [简体中文](explicit_goal_suite.zh-CN.md)

# Explicit-Goal Experiment Protocol

`run_explicit_goal_suite.py` uses separately named source/session protocols
`explicit_goal_scene_source_v1` / `explicit_goal_scene_session_v1`. The predeclared
object goal is (0.50, -0.30, 0.041) in `panda_link0`, upright. The final settled
world goal derives from table support, object dimensions and mounting transform.
Physical error is recomputed in **3D**, with the original 1e-8 arithmetic agreement.
The 0.041 release height is not substituted for the settled object's support height.

Original scene order, obstacles, 120-second source deadline, reset-v4 execution,
controller and cleanup checks, 240-second outer task deadline and numerical limits
are retained. Fixed qualification is 1 source/2 tasks, cohort 10 sources/20 tasks
with >=9/10 per backend. Obstacle qualification is 3 sources/6 tasks (all must pass),
cohort 30 sources/60 tasks with >=9/10 per barrier family per backend. No replacement
of recorded failures. Source and task attempts remain in an append-only ledger.

Run with clean committed source in the existing Ubuntu/ROS environment:

```bash
python3 scripts/run_explicit_goal_suite.py --family obstacle --mode qualification \
  --output-dir artifacts/runs/explicit_goal_qualification
python3 scripts/run_explicit_goal_suite.py \
  --output-dir artifacts/runs/explicit_goal_qualification --resume --execute
```

The first command only freezes a plan. Each RGB-D acquisition carries new plan,
run, family, mode, commit and goal binding; all sources pass before corpus freeze
and task dispatch. Both backends receive the same goal. Readers independently
reconstruct endpoint admission from the captured world/mount, compare recorded
config and actual runtime goals, and check full physical arithmetic. Old readers
reject new explicit-goal captures; old protocols/defaults never acquire this goal.

After independent qualification replay succeeds, a new cohort can be declared:

```bash
python3 scripts/run_explicit_goal_suite.py --family obstacle --mode cohort \
  --qualification-dir artifacts/runs/explicit_goal_qualification \
  --output-dir artifacts/runs/explicit_goal_cohort --execute
```

Pause/status/resume use the same flags as the [shared session rules](resumable_experiments.md),
but always this entry point. Use distinct outer logs; do not restart or overwrite
a HALTED session. Qualification cannot borrow another family/source/runtime or old
goal's inputs. `DEVELOPMENT_PASS_GOAL` is qualification only. Complete numerical
passing yields `PASS_GOAL` / `explicit_goal_suite_limits_met`, never an old gate or
stable v1.1 approval. Recovered/fixed/failed-91980f8 archives remain separate.

This is simulation with frozen RGB-D/upright prior and Gazebo-truth payload
calibration/validation. Endpoint admission does not prove robot clearance, IK,
transfer, release or retreat; existing MoveIt and physical checks remain mandatory.
Implementation/software tests alone do not prove the repaired physical task.

An upright candidate with a recorded infeasible approach can skip endpoint queries
when complete loaded-path prechecking is enabled: that branch has no reverse-approach
recovery and cannot become eligible. The original approach reason remains, endpoint
validity stays unknown and the candidate stays infeasible. Tilted recovery, feasible
candidates, independent endpoint diagnostics and in-flight seed searches keep their
checks. This is query pruning, not relaxed acceptance or a physical success-rate claim.
