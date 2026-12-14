[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](README.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](README.zh-CN.md)

# M2 MoveIt Task Constructor Planning Smoke

This immutable artifact verifies the first native MoveIt Task Constructor (MTC)
integration in the C++ package. The task starts from a deterministic Panda home
state and asks an MTC `MoveTo` stage to reach one joint-space goal through the
named OMPL `RRTConnectkConfigDefault` configuration.

- Final state: `SUCCESS`
- Solutions: 1
- Planning elapsed time: `0.303844 s`
- Start state: fixed joint positions
- Framework: MoveIt Task Constructor
- Pipeline/planner: `ompl` / `RRTConnectkConfigDefault`
- Physical execution verified: no
- Controller commands sent: no
- Source fingerprint: `48e29bd6d54eef6ca3c05172a0687be066993aaaa277d92a849df5f379ea235f`

This is a standalone integration smoke, not an MTC pick-and-place comparison
or a reliability claim. It proves that the installed MTC runtime can load the
Panda model, resolve the requested named planner, construct a task, and produce
a solution without relying on `/joint_states`, Gazebo, or a controller.

Reproduce the headless run from the repository root after building and sourcing
the workspace:

```bash
python3 scripts/run_mtc_plan_smoke.py \
  --output-dir artifacts/runs/mtc_plan_smoke
```

Inspect the solution in RViz with:

```bash
python3 scripts/run_mtc_plan_smoke.py --rviz --hold-after-result-s 30
```

`result.json` is the machine-readable verdict. `experiment_config.json` records
the three relevant runtime package versions and binds the run to
`source_manifest.json`; `run.log` retains the planner-selection trace with
machine-specific paths removed.
