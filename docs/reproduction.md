[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](reproduction.md) [![简体中文](https://img.shields.io/badge/lang-简体中文-d73a49.svg)](reproduction.zh-CN.md)

# Reproduction and Software CI

## v1.3.0 planning study

[Release notes](releases/v1.3.0.md) · [Acceptance record](releases/v1.3.0-acceptance.md)

Use Python 3.12 from the repository root to reproduce the [acceptance decision](releases/v1.3-dual/README.md) and verify the [offline explorer](releases/v1.3-dual/explore.html?raw=1) without starting ROS.

~~~bash
python3 -B scripts/verify_v130_planning.py
python3 -B scripts/verify_v130_supplement.py
python3 -B scripts/diagnostics/plot_optimizer_study.py --check
python3 -B scripts/render_v130_planning.py --check
~~~

To try one barrier case in the ROS Jazzy environment below, enable both opt-in planning options. This example plans without execution and uses a fresh output directory. For stock RRTConnect use `--mode upstream` with a different output directory.

~~~bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --parallel-workers 2 --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DPANDA_FAST_SOFT_COST=ON -DPANDA_FEASIBLE_FIRST=ON \
  -DPANDA_SERIALIZED_SENSOR_BOUNDED_RENDER_DEFERRAL=ON \
  -DPANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX=ON -DPANDA_NATIVE_CLOCK_RECOVERY_PROBE=OFF
source install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p artifacts/runs
demo=$(mktemp -d artifacts/runs/v13-demo.XXXXXXXX)
python3 -B scripts/run_conditioned_ompl_smoke.py \
  --output "$demo/staged" --mode objective --planner-id RRTConnectkConfigDefault \
  --seed 42 --task-profile multistage --joint-fixture wide --scene-profile barrier \
  --planning-budget-s 3.0 --planner-objective path_length --planner-log-level info
grep -E 'FEASIBLE_FIRST_V1|FINAL_STAGES_V1' "$demo/staged/launch.log"
~~~

For a 3-second full planning call, allocate 2 seconds to the solver and check time and clearance on return. The command writes results and `admission.json` in a fresh directory and exits with a nonzero code if checks fail.

~~~bash
python3 -B scripts/run_budgeted_planning.py --output "$demo/timed"
~~~

[Optimizing planners and budget curves](releases/v1.3-optimizers/README.md)

## v1.2.0

The tested stack used Ubuntu 24.04.5, ROS 2 Jazzy, Gazebo Sim 8.11.0, MoveIt 2.12.4, MTC 0.1.4 and OMPL 1.7.0. Current ROS packages can differ. Prefer the signed 2026-04-13 snapshot in the Dockerfile. Native setup below assumes compatible versions.

```bash
python3 scripts/verify_release_records.py
python3 scripts/verify_v110.py
python3 scripts/verify_v120.py
docker build -t panda-v120 .
docker run --rm -v "$PWD/.git:/workspace/.git:ro" panda-v120 bash -lc 'SKIP_PHYSICAL=1 bash scripts/run_release_candidate_validation.sh'
```

For a release-profile build in the pinned environment, use these options. Demonstrations and software checks add no formal credit.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DPANDA_BUILD_MOVE_GROUP_LIFECYCLE_FIX=ON -DPANDA_SERIALIZED_SENSOR_BOUNDED_RENDER_DEFERRAL=ON -DPANDA_NATIVE_CLOCK_RECOVERY_PROBE=OFF
colcon test --base-paths src --return-code-on-test-failure
colcon test-result --verbose
source install/local_setup.bash
python3 scripts/check_ros_graph_smoke.py --timeout-s 45
```

## Run the three crossings

Use the native build above as an ordinary user in a clean checkout. Start from unused output directories. The first two Python commands verify the installed stack without arm motion. Each `next` runs one headless simulation. Stop on refusal and retain the directory. The final commands replay results and check 102 in-memory faults.

```bash
set -e
mkdir -p artifacts/runs
lock=artifacts/runs/dynamic-simulation.lock
screen=artifacts/runs/v120-screen
python3 -B scripts/run_v12_preflight.py --output artifacts/runs/v120-preflight
python3 -B scripts/run_v12_preflight.py --replay artifacts/runs/v120-preflight
python3 -B scripts/diagnostics/probe_obstacle_witness.py --directory artifacts/runs/v120-contacts
python3 -B scripts/diagnostics/probe_crossing_shutdown.py --directory artifacts/runs/v120-shutdown --lock "$lock"
python3 -B scripts/run_dynamic_series.py register --directory "$screen" --lock "$lock"
for trial in 1 2 3; do
  python3 -B scripts/run_dynamic_series.py next --directory "$screen" --lock "$lock" || break
done
python3 -B scripts/diagnostics/report_dynamic_series.py "$screen"
python3 -B scripts/diagnostics/challenge_dynamic_screen.py "$screen"
```

[Release notes](releases/v1.2.0.md) · [Acceptance](releases/v1.2.0-acceptance.md) · [Results](releases/v1.2-crossings/README.md)

## Public tests and archive replay

The v1.2 runtime passed 8,980 software checks with the complete local archives. The public checkout omits private raw captures. Unit tests use simulation geometry fixtures, selected event summaries and synthetic inputs. The 341 historical replays that require private originals explicitly report skips. Set `PANDA_REPLAY_BASELINES` to a complete local baseline store to require those replays. Missing inputs then fail. Git identity tests require a Git checkout. GitHub's generated ZIP does not contain commit objects.

`python3 scripts/verify_v110.py` checks the public inventory, denominators, group thresholds, planning failures and media digests offline. It cannot reconstruct private trajectories or substitute for the formal run.

## Supported environment

- Ubuntu 24.04 with ROS2 Jazzy installed, including WSL2 Ubuntu.
- All commands below run from the full repository root, not a forwarding-script directory.
- The installation script uses sudo for apt and initial rosdep configuration. It never changes shell startup files.
- The physical results measure motion in Gazebo Harmonic.

## Native setup

```bash
WORKSPACE_DIR="$PWD" bash scripts/setup_wsl_ros2_jazzy.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
SKIP_PHYSICAL=1 bash scripts/run_release_candidate_validation.sh
python3 scripts/check_ros_graph_smoke.py
bash scripts/run_rgbd_markerless_pick.sh
```

The first command installs dependencies and builds in the checkout. Dependency download or installation failures stop setup; fix the reported error before retrying. No successful build is claimed after a failed rosdep update.

For an external workspace, omit `WORKSPACE_DIR` to retain the existing `$HOME/robot_ws` default, or set it explicitly. The source checkout is detected from the script location; `REPO_SOURCE_DIR` remains available as an explicit override. Source that workspace's `install/setup.bash` and run repository scripts from the checkout. Existing links to other checkouts are rejected without replacement. Do not create an external workspace inside the source checkout.

## Docker and devcontainer

```bash
docker build -t panda-manipulation:dev .
docker run --rm -it panda-manipulation:dev bash
```

Inside the image, `/workspace` is the project root. Run the software validation command and source `/workspace/install/setup.bash` after building. The image installs the dependencies exercised by headless CI and does not silently ignore installation failures. `ament_python` is supplied by the ROS base packages. The optional `moveit_servo` runtime is excluded from container rosdep resolution because some public Jazzy apt snapshots do not publish `ros-jazzy-moveit-servo`; Servo demonstrations remain supported and tested in the maintained native WSL2 environment. `.dockerignore` excludes Git metadata, existing builds, local secrets, raw experiment runs/logs and ROS bags while retaining the committed baseline data required by deterministic portfolio checks.

The devcontainer binds the current checkout at `/workspace`, so edits target the visible source rather than an old image copy. It no longer requests privileged mode. The default container setup is for headless software work; GUI forwarding is not configured by these commands.

## CI scope

The workflow uses read-only repository permissions. The image uses the signed Jazzy snapshot. CI checks v1.3.0 planning, optimizer comparisons and interface deadlines, the v1.2.0 crossing results, the public v1.1.0 inventory, historical summaries, software for all four packages, the installed six-node synthetic graph and the read-only workcell verifier. Mount the Git metadata from a clean, credential-free public checkout read-only for source identity tests. CI retains diagnostics on failure. The local independent Ubuntu run and GitHub Actions are separate results.

## Simulation acceptance and planning

See the [acceptance criteria](releases/v1.1.0-acceptance.md), [formal results](../artifacts/baselines/v1.1.0/README.md) and [planning ablation](../artifacts/baselines/v1.1.0/planning/README.md). A demonstration or synthetic graph cannot replace the formal run. The 16 qualification tasks and 160 fresh formal tasks have separate denominators.

## Installed C++ consumer

The Python test suite also configures, builds and runs an independent CMake
consumer against the active installed `panda_manipulation_cpp` prefix. It checks
the public trajectory library and generated service serialization, with installed
header/interface hashes matched to source. The hand-written target export contains
`trajectory_quality`, including its public C++17 requirement; generated interfaces
retain their standard rosidl targets. Executable nodes remain installed for `ros2 run` and are
not exported as link libraries. The fixture uses package discovery, not source-tree
include paths. This is an installed-API check, not clean-OS/container evidence.

Native experiment admission handles both install layouts. A regular installed
executable must match the build executable after RPATH removal on a temporary
copy. A symlink install instead requires resolution to the exact expected
workspace build executable and equality of the original SHA256 values, recorded
as `resolved_build_symlink_v1`. A foreign link or stale installed hash is rejected;
neither route modifies the executable or loosens physical acceptance.

## Physical release gate

Physical smoke and release experiments remain separate from CI. Follow [roadmap.md](roadmap.md) for the fixed/random RGB-D runs, obstacle cases, physical outcome checks and evidence requirements. Do not use synthetic graph results in the physical success-rate table.

Validate the release infrastructure without making a reliability claim:

```bash
V1_PROFILE=smoke bash scripts/run_v1_release_validation.sh
```

The full command requires an existing commit and a clean working tree before
starting the expensive physical matrix:

```bash
bash scripts/run_v1_release_validation.sh
```

It runs fixed 10, seeded-random 20, three representative static obstacles, and
one real Gazebo wrench safe-stop trial. `evaluate_v1_release.py` rejects missing
samples, mixed package source fingerprints, unblocked obstacle paths, or an
incomplete safe-stop lifecycle, then writes one JSON/Markdown release verdict.

## Installed verifier (development)

After building and sourcing the workspace, test the read-only C++ checker without Gazebo or private run files:

```bash
ros2 run panda_manipulation_cpp check_loaded_endpoint --help
python3 scripts/check_installed_workcell_verifier.py --output "$(mktemp -d)/verifier"
```

The script loads the installed Panda URDF/SRDF and sends three checks through
`panda_manipulation.model_check_session.GenerationSession.from_install`. The
middle scene puts an obstacle in the arm; the expected outcomes are clear,
collision, clear. No controller goal or simulated pick is involved. This is
an installation and scene-isolation check, not a v1.1 qualification task.

## References

- [Docker build contexts and .dockerignore](https://docs.docker.com/build/concepts/context/)
- [OSRF Jazzy desktop-full image definition](https://github.com/osrf/docker_images/tree/master/ros/jazzy/ubuntu/noble/desktop-full)
- [GitHub checkout action](https://github.com/actions/checkout)
- [GitHub artifact upload action](https://github.com/actions/upload-artifact)
