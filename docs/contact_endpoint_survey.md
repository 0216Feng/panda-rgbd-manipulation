[English](contact_endpoint_survey.md) | [简体中文](contact_endpoint_survey.zh-CN.md)

# Contact-Face Endpoint Survey

`original_contact_face_endpoint_survey_v4` is a separate default-off, read-only
diagnostic. The original [V1-V3](endpoint_survey.md) policies are unchanged.
Those observations only covered four tool-down faces; tool-down was an
experimental restriction, not the complete task requirement.

V4 retains the exact shared 24-candidate inventory. It admits the 12 original
poses whose finger closing axis is aligned with an upright box face, including
the original 0/-20/+20 degree palm pitches. It does not create poses, tilt the
object goal, alter the object-in-hand transform, or admit diagonal corner grips.

Each admitted pose uses the original measured/home/elbow seed sequence, at most
three calls and stops at its first valid endpoint. At most 36 IK calls share the
unchanged 40-second cumulative task budget. No wrist conditioning or consistency
window is applied. All bounds, FCL geometry, collision permissions, payload
dimensions and finger positions remain unchanged.

Use a fresh `python_contact_face_endpoint_source_v4` declaration with the
isolated guarded reset-v4 diagnostic and explicit placement goal. All action
routes remain blocked before SDK dispatch. A complete observation deliberately
retains the original FAILED task and null physical metrics. The independent
observation verdict does not award path feasibility, contact stability,
execution, reliability or release acceptance. A valid endpoint still needs
fresh measured whole-path validation and physical grasp/place/home validation.
