[English](open_reverse_branch.md) | [简体中文](open_reverse_branch.zh-CN.md)

# Planned-Open Reverse Seed Diagnostic

`planned_open_reverse_seed_v1` is an opt-in Python planning diagnostic, not an
existing qualification profile. Default behavior remains `none`. The retained
center-barrier failure contained 17 rejected planned-open Cartesian checks; those
returned before the existing loaded reverse fallback could run. This identifies
a control-flow limitation, not proof that every rejected grasp is reachable.

Only the first tilted candidate with a replayable, source-validated private
Cartesian geometric rejection can open one extra search per task. It uses the
existing three seed patterns and the original 40-second computation ledger.
Source/RPC/diagnostic faults, malformed replies and budget exhaustion are never
reclassified as geometric retries. No candidate IDs, poses, obstacle geometry,
opening, joint margins or collision/fraction thresholds are relaxed.

Each seed uses the private `READY_WORLD` scene: planned-open grasp IK, a complete
reverse Cartesian path, and an OMPL prefix from the original measured empty-hand
state. These requests cannot publish a scene or execute a trajectory. Reverse
paths only generate a seed; they are never used as executable forward paths.
The prefix is then submitted to the ordinary full forward preclose, clearance,
loaded endpoint and loaded-path checks before normal selection can admit it.
Failed forward checks advance only within the same three-seed search. Original
preclose rejection and all later attempts remain in the terminal evidence.

The guarded development collector accepts `--open-reverse-branch-policy
planned_open_reverse_seed_v1` alongside its controlled full-pose/shared-numeric
flags and an explicit placement goal. It writes an explicitly diagnostic scope;
the existing fixed/goal cohort reader refuses it. Successful software tests or
a successful diagnostic do not award obstacle qualification, framework rankings
or stable release acceptance. Use a new source-bound declaration and output
directory; never replace recorded failures or append to a completed matrix.

The separate [private loaded placement diagnostic](private_loaded_reverse.md)
conditions the loaded descent branch and revalidates from calibrated measurements.
