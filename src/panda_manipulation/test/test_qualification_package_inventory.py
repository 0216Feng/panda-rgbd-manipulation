import subprocess
from types import SimpleNamespace

import pytest

from panda_manipulation import qualification_package_inventory as packages


INSTALLED = "libssl3t64:amd64\t3.0.13-0ubuntu3.18\tinstalled\n"
REMOVED = "sample-tool\t1:2.0~rc1-1\tconfig-files\n"


def test_inventory_hash_is_order_independent_and_preserves_exact_versions():
    inventory = packages._record(INSTALLED + REMOVED)
    assert inventory == packages._record(REMOVED + INSTALLED)
    assert inventory["policy"] == packages.POLICY
    assert inventory["package_count"] == 2
    assert inventory["rows"] == [INSTALLED[:-1], REMOVED[:-1]]
    changed = packages._record(INSTALLED.replace("3.18", "3.19") + REMOVED)
    assert changed["sha256"] != inventory["sha256"]


@pytest.mark.parametrize(("listing", "reason"), [
    ("", "incomplete"),
    (INSTALLED[:-1], "incomplete"),
    (INSTALLED + "broken\n", "malformed"),
    (INSTALLED + INSTALLED, "duplicate"),
    (INSTALLED.replace("installed", "half-configured"), "unstable"),
    (INSTALLED.replace("installed", "triggers-pending"), "unstable"),
    ("broken\t\tinstalled\n", "invalid.*version"),
    (REMOVED, "no installed packages"),
])
def test_incomplete_unstable_or_ambiguous_inventory_is_refused(listing, reason):
    with pytest.raises(ValueError, match=reason):
        packages._record(listing)


def test_capture_refuses_a_database_replacement_during_query(monkeypatch):
    identities = iter([(101, 1), (101, 2)])
    monkeypatch.setattr(packages, "_status_identity", lambda: next(identities))
    monkeypatch.setattr(subprocess, "run", lambda *args, **kw: SimpleNamespace(stdout=INSTALLED))
    with pytest.raises(ValueError, match="changed during inventory query"):
        packages.capture()


def test_legacy_readback_does_not_query_package_database(monkeypatch):
    monkeypatch.setattr(packages, "capture", lambda: pytest.fail("legacy readback queried dpkg"))
    packages.verify({})
