#!/usr/bin/env python3
"""Validate tracked release records and optionally their local annotated tags."""

import argparse
import json
from pathlib import Path
import re
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
MANIFEST_DIR = ROOT / "docs" / "releases" / "manifests"
VERSION_RE = re.compile(
    r"^(?P<major>[0-9]+)\.(?P<minor>[0-9]+)\.(?P<patch>[0-9]+)"
    r"(?:-rc\.(?P<rc>[1-9][0-9]*))?$"
)
COMMIT_RE = re.compile(r"^[0-9a-f]{40}$")


def git(*args: str) -> str:
    result = subprocess.run(
        ["git", "-c", f"safe.directory={ROOT}", *args],
        cwd=ROOT,
        capture_output=True,
        text=True,
        timeout=20,
    )
    if result.returncode != 0:
        raise ValueError(result.stderr.strip() or "git command failed")
    return result.stdout.strip()


def version_key(version: str) -> tuple[int, int, int, int, int]:
    match = VERSION_RE.fullmatch(version)
    if match is None:
        raise ValueError(f"invalid semantic version {version!r}")
    rc = match.group("rc")
    return (
        int(match.group("major")),
        int(match.group("minor")),
        int(match.group("patch")),
        1 if rc is None else 0,
        0 if rc is None else int(rc),
    )


def validate_manifest(path: Path, require_tags: bool) -> dict:
    data = json.loads(path.read_text(encoding="utf-8"))
    version = data.get("version", "")
    if not VERSION_RE.fullmatch(version):
        raise ValueError(f"{path.name}: invalid semantic version {version!r}")
    if data.get("tag") != f"v{version}":
        raise ValueError(f"{path.name}: tag/version mismatch")
    if data.get("status") not in {"stable", "release_candidate"}:
        raise ValueError(f"{path.name}: invalid status")
    if not COMMIT_RE.fullmatch(data.get("source_boundary_commit", "")):
        raise ValueError(f"{path.name}: invalid source boundary")
    validation = data.get("validation", {})
    if validation.get("tests_total", 0) <= 0 or validation.get("tests_failed") != 0:
        raise ValueError(f"{path.name}: release software gate is not passing")

    for field in ("evidence", "release_notes"):
        entries = data.get(field)
        if not entries:
            raise ValueError(f"{path.name}: missing {field}")
        for relative in entries:
            if not (ROOT / relative).is_file():
                raise ValueError(f"{path.name}: missing tracked file {relative}")

    if require_tags:
        tag = data["tag"]
        if git("cat-file", "-t", tag) != "tag":
            raise ValueError(f"{path.name}: {tag} is not an annotated tag")
        tagged_commit = git("rev-parse", f"{tag}^{{commit}}")
        recorded = data.get("tagged_commit")
        if recorded != "resolved_by_annotated_tag" and recorded != tagged_commit:
            raise ValueError(f"{path.name}: tagged commit mismatch")
        git("merge-base", "--is-ancestor", data["source_boundary_commit"], tagged_commit)
        if data.get("manifest_in_tag", True):
            manifest_at_tag = f"{tag}:{path.relative_to(ROOT).as_posix()}"
            git("cat-file", "-e", manifest_at_tag)
    return data


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--require-tags",
        action="store_true",
        help="also require every recorded local tag to be annotated and complete",
    )
    parser.add_argument('--require-current-tag', action='store_true',
                        help='verify the current annotated public release tag without requiring local RC tags')
    args = parser.parse_args()
    manifests = sorted(
        MANIFEST_DIR.glob("v*.json"),
        key=lambda path: version_key(path.stem.removeprefix("v")),
    )
    if not manifests:
        raise ValueError("no release manifests found")
    records = [validate_manifest(path, args.require_tags) for path in manifests]
    current = (ROOT / "VERSION").read_text(encoding="utf-8").strip()
    if current != records[-1]["version"]:
        raise ValueError(
            f"VERSION={current!r} does not match latest manifest {records[-1]['version']!r}"
        )
    if args.require_current_tag:
        validate_manifest(manifests[-1], True)
    print(
        json.dumps(
            {
                "final_state": "SUCCESS",
                "current_version": current,
                "release_records": len(records),
                "tags_verified": args.require_tags,
                **({"current_tag_verified": True} if args.require_current_tag else {}),
            },
            sort_keys=True,
        )
    )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, json.JSONDecodeError, subprocess.SubprocessError) as exc:
        print(f"release record validation failed: {exc}", file=sys.stderr)
        raise SystemExit(1)
