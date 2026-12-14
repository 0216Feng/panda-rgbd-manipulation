#!/usr/bin/env python3
"""Exercise the installed witness with and without a real physics contact."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import secrets
import subprocess
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from diagnostics.obstacle_witness import grade, overlay, require, world_bytes


def control_world(template, plugin, token, expected):
    # Retain the production obstacle, collision, sensor, physics and observer.
    root = ET.fromstring(world_bytes(template, plugin, token))
    world = root.find("world")
    for child in list(world):
        if child.tag in ("physics", "gravity"):
            continue
        if child.tag == "plugin" and child.get("name") in (
            "gz::sim::systems::Physics",
            "gz::sim::systems::Contact",
        ):
            continue
        if child.tag == "model" and child.get("name") == "dynamic_obstacle":
            continue
        world.remove(child)
    model = world.find("model")
    model.find("pose").text = "0 0 0 0 0 0"
    for plugin_tag in model.findall("plugin"):
        if plugin_tag.get("name") != "panda::ObstacleWitness":
            model.remove(plugin_tag)
    if expected == "UNOBSERVED":
        link = model.find("link")
        link.remove(link.find("sensor"))
    probe = ET.fromstring(
        """<model name="probe"><pose>0 0 0.185 0 0 0</pose>
        <link name="probe_link"><collision name="probe_box">
        <geometry><box><size>0.05 0.05 0.05</size></box></geometry>
        </collision></link></model>"""
    )
    if expected == "CLEAR":
        probe.find("pose").text = "0.3 0 0.185 0 0 0"
    world.append(probe)
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def check(folder):
    template, plugin = overlay()
    summary = dict(plugin_sha256=sha256(plugin.read_bytes()).hexdigest(), cases={})
    for expected in ("CLEAR", "CONTACT", "UNOBSERVED"):
        path = folder / expected
        sdf = path.with_suffix(".sdf")
        trace = path.with_suffix(".steps")
        token = secrets.token_hex(16)
        with sdf.open("xb") as stream:
            stream.write(control_world(template, plugin, token, expected))
        env = dict(
            os.environ,
            PANDA_OBSTACLE_TRACE=str(trace),
            GZ_IP="127.0.0.1",
            GZ_PARTITION="panda_contacts_" + token,
        )
        with path.with_suffix(".log").open("xb") as stream:
            subprocess.run(
                ["gz", "sim", "-s", "-r", "--iterations", "100", str(sdf)],
                env=env,
                check=True,
                timeout=30,
                stdout=stream,
                stderr=subprocess.STDOUT,
            )
        measured = grade(trace.read_bytes(), token, 100_000_000)
        require(measured["state"] == expected and measured["steps"] == 100, expected)
        if expected == "CONTACT":
            require(
                1 < measured["first_contact"] <= 100
                and any("probe_box" in name for name in measured["contact_pairs"]),
                "missing falling test cube",
            )
        if expected == "UNOBSERVED":
            require(
                measured["covered"] == 0 and measured["missing_ranges"] == [[1, 100]],
                "incomplete missing-sensor control",
            )
        summary["cases"][expected] = measured
    return summary


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--directory", type=Path, required=True)
    folder = cli.parse_args().directory.resolve()
    folder.mkdir(parents=True)
    result = check(folder)
    with (folder / "result.json").open("x") as stream:
        json.dump(result, stream, indent=2, sort_keys=True, allow_nan=False)
    print(json.dumps({k: v["contact_steps"] for k, v in result["cases"].items()}))
