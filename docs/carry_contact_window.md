[English](carry_contact_window.md) | [简体中文](carry_contact_window.zh-CN.md)

# Passive contact window for watched carry

`--observe-carry-contacts` is default-off and requires the existing watched
transfer and rotation diagnostics in the guarded Python collector. It reuses
the separate diagnostic node's existing Gazebo contact subscription. It does
not publish motion, change grip effort, write the scene, or change a physics
verdict. Extra serialization can affect scheduling; an instrumented run is
not a reliability or timing-comparison cohort.

For each accepted alignment or transfer goal, the recorder retains a bounded
raw contact window, up to 0.75 s before and 0.25 s after the watchdog trigger
or action terminal. The result binds the window to the exact goal UUID and
recorded monotonic clocks. The v2 ring holds up to 1,024 packets and 16 MiB
per stage, evicts oldest receipts under pressure, and records the most recent
eviction and both counts. Any eviction overlapping the requested window
invalidates it. Missing coverage cannot be interpreted as missing contact.
Windows with no observed action remain unscored. The original v1 capture
retains its incomplete-window verdict.

`carry_contacts.json` retains collision identifiers, available point/normal/
depth arrays, raw body wrenches and message headers. Nonfinite values are
tagged, not replaced with zeros. The collector separately reports diagnostic
completeness and the trace digest. Receipt alignment does not supply source
acquisition times, complete delivery, or continuous contact. No world wrench
frame or moment reference is assumed; the report does not establish slip
causality, physical safety, or release qualification.

## Stationary hold contrast

`--loaded-hold-probe-policy stationary_loaded_hold_v1` is a separate,
default-off diagnostic requiring watched carry and passive contact capture.
After the measured attachment check and any necessary start alignment, the
task observes a 1.5 s stationary hold under the existing grip target and
controller settings. It does not issue a new arm or hand command, alter grip
effort, or extend the task computation budget. Measured motion, payload drift,
owner changes or missing fresh samples refuse subsequent transfer.

The v3 contact report can include the full hold interval, identified by
scene owner and measured start/end clocks rather than a fabricated goal UUID.
Action-only v1/v2 reports remain independently readable. A hold versus moving
transfer from one task is diagnostic, not a matched friction experiment;
neither closed-loop effort nor contact force is assumed constant.
