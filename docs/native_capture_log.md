[![English](https://img.shields.io/badge/lang-English-2563eb.svg)](native_capture_log.md) [![Simplified Chinese](https://img.shields.io/badge/lang-zh--CN-d73a49.svg)](native_capture_log.zh-CN.md)

# Linux-Native Hot Capture Logs

Runtime evidence, audited 2026-10-24:
source 1819e62 passes 3704 Python cases, six independent acquisitions and a separate
three-source/six-task qualification. A matching owned-label refusal is collected
in 14.67 s while retaining FAILED and zero controller commands. The incompatible
prefix fixture's 240.17 s wait and the interrupted original driver remain recorded.

The observed source errno 61
has a Python stack at `read_startup_log` / `Path.read_text()` / `f.read()` while
the Windows-mounted log is actively appended. This localizes an I/O operation;
it does not identify a kernel/DrvFS defect. The retained failed source and unrun
native diagnostic are not overwritten.

`linux_native_closed_writer_capture_log_v1` creates a private hot log in `/tmp`
on an identified Linux-native filesystem, not the Windows mount. Source/native
collectors send child stdout there and use that live path for startup evidence,
SDK ownership/maps, terminal/Stop and fault/debugger observations. Writers are
not redirected to the final repository file while capture is active.

After existing Stop and owned-group cleanup, the caller explicitly confirms
writer-group closure. The utility closes its stream, reads the closed hot file,
creates the archive exclusively, verifies byte equality and hashes, then removes
only its owned file and empty temporary directory. Existing output cannot be
overwritten. Unknown writer closure, close/read/write/verification/cleanup error
keeps the policy FAILED, records an error and retains available evidence. No
retry, deadline reset, extra source attempt or motion command is added.

The source archives `launch.log` unchanged and includes the storage receipt in
`result.json`. Native capture preserves `launch_raw.log`, then produces the
existing sanitized `launch.log`, with an explicit raw/normalized hash record.
The reader verifies both closed-copy identity and the exact sanitization result;
sanitization is not misrepresented as identical raw bytes. Raw hashes, byte count,
filesystem type and closure/copy/temporary-cleanup facts are recorded. A valid
storage receipt proves storage only, never task, physical or clean-node success.

The normal source reader requires this receipt. Existing fixed-reader historical
behavior remains unchanged for old captures without the new policy, while new
native-policy captures must replay their raw/normalized proofs. The eight-file
random source inventory still covers this proof through its existing result/log
hashes; no old machine protocol identity, input ID or cohort verdict changes.

Programmatic parent-only shutdown also requires explicit launch signal forwarding;
see [noninteractive shutdown](noninteractive_shutdown.md) for terminal/background behavior.

Tests cover live reads with no early archive, unknown closure, original exception
propagation, filesystem rejection, exclusive-copy races, close/copy/read/mismatch/
cleanup errors, typed metadata rejection, source failure despite healthy SDK
cleanup, and native raw/normalized tampering. Fixtures are not physical trials.
The utility does not suppress errors or claim all filesystem I/O is repaired.

These observations demonstrate the new storage path for the recorded cases;
universal filesystem reliability and retrospective old-result repair are not
established. The formal random cohort
was interrupted after 25 registered sources with all 60 tasks UNRUN. A new complete
cohort, wider/safety, OMPL, clean reproduction and stable gates remain OPEN.
