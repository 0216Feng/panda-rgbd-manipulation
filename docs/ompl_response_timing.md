[English](ompl_response_timing.md) | [Simplified Chinese](ompl_response_timing.zh-CN.md)

# Strict OMPL Response Timing

`strict_ompl_geometry_timing_v2` makes the OMPL planning-response adapter use the
existing shared execution geometry parameters: path tolerance `0.00001`, resample
interval `0.02 s`, minimum angle change `0.000001`. Request velocity/acceleration
scales and all planning/computation budgets stay unchanged.

The supported chain is `ValidateSolution -> AddTimeOptimalParameterization ->
ValidateSolution`, optionally followed by `DisplayMotionPath`. The first check
validates the geometric result; the second checks the timed result. The private
server also retains its existing inter-waypoint collision checks. These are
discrete checks, not a continuous-collision or hardware safety guarantee.

MoveIt documents that TOTG may alter waypoints within its path tolerance and
therefore may require additional collision checking.
[Official explanation](https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html),
[adapter implementation](https://moveit.picknik.ai/main/api/html/add__time__optimal__parameterization_8cpp_source.html).
Installed Jazzy parameter headers expose `ompl.totg.path_tolerance`,
`ompl.totg.resample_dt` and `ompl.totg.min_angle_change`; the former defaults
were `0.1 / 0.1 / 0.001`, unlike the project's strict execution time law.

Observed failures included post-adapter contact with the auxiliary obstacle.
That observation does not prove timing was the sole cause: geometric sampling
can also matter. Pre/post checks help separate these failure stages. Reliability
improvement still requires new source-bound physics tests.

The private server checks effective parameters and adapter order at startup and
before each PLAN query. A changed/missing profile is a request/configuration
failure, not a geometric rejection that permits another seed. Its startup
configuration record is independently parsed by both shared-contact collectors.
The record proves configured parameters only, not execution or collision freedom.

Python Gazebo/MoveGroup and native MTC launch configurations use the same helper.
Unknown response adapters fail closed. Old source/build profiles and their
measurements remain separate; no historical success is awarded to this change.

## Explicit Edge Resolution

V2 adds a Panda-arm `longest_valid_segment_fraction` upper bound of `0.0001`.
An existing smaller fraction is preserved; malformed/nonpositive values fail
closed. The former native launch override of `0.001` no longer replaces this
shared setting. This is a dimensionless fraction of state-space extent, not a
Cartesian clearance in metres. Smaller values can increase collision-check cost;
the original planning deadlines, seed counts and length limits remain unchanged.
[MoveIt configuration semantics](https://moveit.picknik.ai/main/doc/examples/ompl_interface/ompl_interface_tutorial.html).

The private server checks the loaded planner manager's group configuration at
startup and its selected planner configuration before each PLAN call. Missing or
coarser settings are configuration failures. The configuration record reports
both the ROS parameter and the manager's group setting, not a directly sampled
internal state-space step or a continuous-collision guarantee. Both collectors
require the V2 record for new captures. V1 evidence remains historical V1 data.

This change responds to rejected connections and post-adapter collisions; their
precise cause and any reliability improvement still require new controlled
runtime evidence. It does not resolve or disable controller timestamp conflicts.
