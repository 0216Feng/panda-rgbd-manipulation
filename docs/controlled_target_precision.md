[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](controlled_target_precision.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](controlled_target_precision.zh-CN.md)

# Exact Controlled-Target JSON Decoding

Source-bound repair verification:
source 77131ee passes 3639 Python and 336 C++ cases. Thirty original inputs pass
exactly and 180 adjacent-double values are rejected offline. A fresh visual source
at the failed setup yields the same exact XYZ, and its new native physical task
passes. This does not resume/regrade the old cohort or pass the formal random gate.

The retained incomplete random cohort
contains a native pre-motion rejection of a valid controlled visual target.
The original Python Y bits are `bfa59950ea424880`; default RapidJSON parsing
produces `bfa59950ea42487f`, one ULP away. Full-precision parsing reproduces the
original bits. Offline replay of all thirty captured inputs finds two original
validator rejections and no full-precision round-trip mismatch. Offline codec
coverage is not a physical cohort and does not upgrade its failed/UNRUN rows.

The native validator now uses `rapidjson::kParseFullPrecisionFlag`. It retains
the original numeric equality checks against both the selected pose and the
last original observation. No epsilon, rounded coordinate, rewritten snapshot,
timestamp change, pose shortcut, controller tolerance or planning-budget change.
Unchanged provenance, frame, envelope and finite-number checks remain in force.

C++ regression fixtures include the actual long decimals with independent
hexadecimal double literals. Original values must pass; each axis moved by one
adjacent double in either direction must fail. A selected/last-observation
disagreement must still fail. These fixtures are unit tests, not new robot trials.

The original failure also shows a separate collector limitation: an early native
terminal failure without complete downstream physical evidence can wait to the
outer deadline. This parsing change does not claim to repair that wait behavior,
nor the unrelated old source errno 61. Nonzero process exits remain failures.

After rebuilding the actual native executable, recheck software and the captured
corpus offline, then run a fresh same-source, exact-world visual acquisition and
physical diagnostic for the failing scene. Such a diagnostic does not replace
formal qualification or the original sixty-position cohort. New qualification
and a new full cohort remain required before a random gate can pass. Wider,
OMPL, clean-reproduction and final-release gates stay OPEN.
