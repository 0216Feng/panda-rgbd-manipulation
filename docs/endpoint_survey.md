[English](endpoint_survey.md) | [简体中文](endpoint_survey.zh-CN.md)

# Read-Only Loaded Endpoint Survey

Separate V2 observation: [goal-conditioned wrist seeds](wrist_seed.md).

Separate V4 observation: [all original contact-normal-aligned pitches](contact_endpoint_survey.md).

`original_face_endpoint_survey_v1` is a default-off diagnostic. Before public approach
planning, it checks the original four upright box-face headings (inventory indices
0/2/4/6) with the existing three seeds per face. It stops a face at the first valid IK
endpoint, or retains all three typed rejections. No extra seeds, candidate poses,
placement goals, collision masks or computation allowance are introduced.

The private MoveIt service still checks bounds and collisions with the nominal attached
box. All queries use READY_WORLD as their acknowledged source and ATTACHED_DESCENT as
their request-local prediction phase. The original 40-second ledger is shared; the
service's existing 0.2-second IK solve and six-second deadline remain unchanged.
The object is the original 50 x 50 x 80 mm box, with the original 24 mm finger positions.
RGB-D provides the position; upright box orientation remains a prior, not visual 6D pose.

The ordinary guarded controller configuration is retained for comparability, but all
four action clients reject sends before contacting MoveGroup, ExecuteTrajectory, arm or
hand controllers. Attempted sends are recorded and invalidate the diagnostic. No grasp,
calibration application, transport, physics-object writer or private reverse search runs.
Only the normal initial READY scene setup precedes the read-only requests.

```text
--endpoint-survey-policy original_face_endpoint_survey_v1
```

Use a fresh `python_endpoint_survey_source_v1` declaration. Do not mix upright execution
or post-lift refresh policies. A completed survey deliberately terminates the ordinary
task as FAILED with `placement_endpoint_survey completed; no manipulation commanded`.
Its dedicated observation verdict is separate. Normal physical-task readers refuse this
policy; no task success, reliability, full-path feasibility or stable release is awarded.

Independent replay checks the unchanged full inventory and screening, exact hand/object
placement transform, original seeds and fingers, source ownership, all query sequences,
budget, IK callback observations and retained solution payloads. Valid endpoint observations
are not a complete path. Zero IK callback proposals or collision-rejected finite samples
are not a proof of global unreachability.
