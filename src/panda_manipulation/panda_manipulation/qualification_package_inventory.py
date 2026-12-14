"""Freeze the Debian package inventory of the flat-pad experiment host."""

from hashlib import sha256
from pathlib import Path
import re
import subprocess


KEY = "dpkg_package_inventory"
POLICY = "dpkg_package_inventory_v1"
STATUS = Path("/var/lib/dpkg/status")
_STABLE = {"installed", "config-files", "not-installed"}
_PACKAGE = re.compile(r"[a-z0-9][a-z0-9+.-]*(?::[a-z0-9-]+)?")
_VERSION = re.compile(r"[0-9][a-zA-Z0-9.+:~\-]*")
_FORMAT = "${binary:Package}\t${Version}\t${db:Status-Status}\n"


def _record(listing):
    rows = {}
    installed = 0
    if not listing.endswith("\n"):
        raise ValueError("incomplete dpkg package inventory")
    for line in listing[:-1].split("\n"):
        fields = line.split("\t")
        if len(fields) != 3 or not _PACKAGE.fullmatch(fields[0]):
            raise ValueError("malformed dpkg package inventory row")
        name, version, status = fields
        if name in rows:
            raise ValueError(f"duplicate dpkg package: {name}")
        if status not in _STABLE:
            raise ValueError(f"unstable dpkg package state: {name} ({status})")
        if not _VERSION.fullmatch(version) and (status != "not-installed" or version):
            raise ValueError(f"invalid dpkg package version: {name}")
        rows[name] = line
        installed += status == "installed"
    if not installed:
        raise ValueError("dpkg package inventory has no installed packages")
    ordered = [rows[name] for name in sorted(rows)]
    digest = sha256(("\n".join(ordered) + "\n").encode("ascii")).hexdigest()
    return dict(policy=POLICY, sha256=digest, package_count=len(ordered), rows=ordered)


def _status_identity():
    s = STATUS.stat()
    return s.st_dev, s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns


def capture():
    before = _status_identity()
    try:
        result = subprocess.run(
            ["/usr/bin/dpkg-query", f"--admindir={STATUS.parent}", "-W", f"--showformat={_FORMAT}"],
            capture_output=True, encoding="ascii", check=True, timeout=10,
        )
    except subprocess.TimeoutExpired as error:
        raise ValueError("dpkg package inventory query timed out") from error
    except subprocess.CalledProcessError as error:
        if error.returncode < 0:
            # The experiment supervisor handles pause signals during metadata calls.
            raise
        raise ValueError(f"dpkg package inventory query failed (exit {error.returncode})") from error
    if before != _status_identity():
        raise ValueError("dpkg status database changed during inventory query")
    return _record(result.stdout)


def require_match(sealed_runtime, actual_runtime):
    if KEY not in sealed_runtime:  # Historical sessions predate this field.
        return
    sealed = sealed_runtime[KEY]
    actual = actual_runtime.get(KEY)
    if not isinstance(sealed, dict) or not isinstance(actual, dict):
        raise ValueError("sealed/current dpkg package inventory missing or invalid")
    if sealed != actual:
        raise ValueError(
            f"dpkg package inventory changed; continuation refused "
            f"(sealed SHA-256 {sealed.get('sha256')}, current {actual.get('sha256')})"
        )


def verify(runtime):
    if KEY in runtime:
        require_match(runtime, {KEY: capture()})
