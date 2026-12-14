[English](README.md) | [简体中文](README.zh-CN.md)

# Recovered Simulation Task Cohort

Sixty fixed slots and 61 attempts retain one user interruption. The same frozen
RGB-D corpus is replayed across multiple execution commits with retrospective
consumer recovery, not a newly uninterrupted experiment.

![Task outcomes and placement error](overview.png)

| Backend | Full tasks | Negative Y | Center Y | Positive Y | Mean error mm | Maximum mm | Measured n |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Native | 30/30 | 10/10 | 10/10 | 10/10 | 1.244 | 3.927 | 30 |
| Python | 29/30 | 9/10 | 10/10 | 10/10 | 2.061 | 16.748 | 29 |

Total 59/60; newly dispatched tasks 34/34.
The original `random.negative_y.01.python` failure is retained, with missing
measurements never zero-imputed. The parent remains HALTED; task 26 is read back
and imported without physical repetition. `evidence.json` separates 24 original,
two continuation/recovered and 34 new records. Six prior qualification tasks are
not pooled into the denominator.

## Verify

```bash
python3 scripts/verify_recovered_evidence.py
python3 scripts/verify_recovered_evidence.py --with-git
```

The public check verifies structure, arithmetic and file hashes; the second
command also verifies historical Git source bindings. It does not replay private
raw physics captures. Independent capture replay, exact reconstruction and
cleanup are attested by the local audit; raw machine-path-bearing data remains
in private Git notes, outside this public package. Hashes do not defend against
an administrator rewriting all records. `setup_target_xy_m` is declared world
setup, not a claim of new live target detection.

## Limits

Simulation, known upright boxes and frozen visual inputs; payload calibration
and validation use Gazebo truth. Python package-mesh checking is not native
runtime-model sidecar observation. No old v1/v2/stable gate, unbiased reliability
or causal framework ranking is awarded. Backend elapsed conventions differ;
the original 30 s target is not established. Fixed/obstacle/stop, current-source
algorithm ablations and clean-environment reproduction still require acceptance
review. Software counts bind the execution-source report; C++ unit tests were
not rerun. No automatic remote upload or stable release is performed.
