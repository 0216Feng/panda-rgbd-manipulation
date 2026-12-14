"""Install a trial-local obstacle witness and replay the complete physics stream."""

from hashlib import sha256
from pathlib import Path
import re
import secrets
import xml.etree.ElementTree as ET


def require(value, message):
    if not value:
        raise ValueError("obstacle witness: " + message)


def world_bytes(template, plugin, token):
    root = ET.fromstring(template)
    world = root.find("world")
    require(world is not None and world.get("name") == "panda_table", "wrong world")
    require(float(world.findtext("physics/max_step_size")) == 0.001, "changed step duration")
    obstacles = world.findall("model[@name='dynamic_obstacle']")
    require(len(obstacles) == 1, "expected one dynamic obstacle")
    model = obstacles[0]
    link = model.find("link[@name='dynamic_obstacle_link']")
    require(link is not None and not link.findall("sensor"), "unexpected obstacle sensors")
    size = link.findtext("collision[@name='collision']/geometry/box/size", "")
    require(list(map(float, size.split())) == [0.12, 0.12, 0.3], "changed collision shape")
    sensor = ET.SubElement(link, "sensor", name="obstacle_contact", type="contact")
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = "0"
    ET.SubElement(ET.SubElement(sensor, "contact"), "collision").text = "collision"
    system = ET.SubElement(model, "plugin", filename=str(plugin), name="panda::ObstacleWitness")
    ET.SubElement(system, "witness_id").text = token
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def overlay():
    from ament_index_python.packages import get_package_prefix, get_package_share_directory

    share = Path(get_package_share_directory("panda_manipulation"))
    prefix = Path(get_package_prefix("panda_gazebo_sensors"))
    return (
        share / "worlds/panda_table.sdf"
    ).read_bytes(), prefix / "lib/panda_gazebo_sensors/libpanda_obstacle_witness.so"


def selected_runtime():
    from ament_index_python.packages import get_package_prefix
    from panda_manipulation import sensor_runtime as sdk

    prefix = Path(get_package_prefix("panda_gazebo_sensors"))
    selected = sdk.select_sensor_library(prefix.parent.parent, "serialized")
    require(Path(selected["library_path"]).is_relative_to(prefix), "foreign sensor overlay")
    return sdk.freeze_sensor_runtime(selected)


def verify_runtime(report, runtime, log_text):
    """Match the pre-stop mapping to this launch and this exact installed SDK."""
    require(
        report["verified"] is True
        and report["files_unchanged"] is True
        and report["errors"] == []
        and report["frozen_runtime"] == runtime,
        "unverified sensor runtime",
    )
    observed = report["observed_sdk"]
    identity = observed["identity"]
    pids = re.findall(r"\[INFO\] \[gzserver-\d+\]: process started with pid \[(\d+)\]", log_text)
    require(
        observed["policy"] == "owned_sdk_sensor_maps_v1"
        and observed["actual_process_maps"] is True
        and observed["read_only"] is True
        and observed["process_signals_sent"] is False
        and observed["debugger_involved"] is False
        and identity["tracer_pid"] == 0
        and identity["parent"] == identity["group"] > 0
        and identity["start_ticks"] > 0
        and pids == [str(identity["pid"])]
        and identity["executable"] == runtime["sdk_path"]
        and observed["sdk_sha256"] == runtime["sdk_sha256"]
        and observed["selected_sensor"] == runtime["selected_sensor"]
        and observed["selected_sensor"]["implementation"] == "serialized",
        "sensor mapping or launch identity differs",
    )
    return observed["selected_sensor"]["sha256"]


def bound_world(template, plugin, token, runtime):
    from panda_manipulation.sensor_runtime import bind_sensor_world

    source = world_bytes(template, plugin, token)
    if runtime is None:
        return source
    return bind_sensor_world(source, runtime["selected_sensor"])[0]


def prepare(log, env, runtime=None, *, template_transform=None):
    template, plugin = overlay()
    if template_transform is not None:
        template = template_transform(template)
    token = secrets.token_hex(16)
    world = log.with_suffix(".sdf").absolute()
    trace = log.with_suffix(".steps").absolute()
    require(not trace.exists() and not trace.is_symlink(), "trace already exists")
    require(plugin.is_file(), "missing observer plugin")
    with world.open("xb") as out:
        out.write(bound_world(template, plugin, token, runtime))
    env["PANDA_OBSTACLE_TRACE"] = str(trace)
    return world, token


def grade(raw, token, home_ns):
    require(type(home_ns) is int and home_ns > 0, "no measured home time")
    require(isinstance(token, str) and re.fullmatch("[0-9a-f]{32}", token), "bad trial id")
    lines = raw.splitlines()
    require(len(lines) >= 3 and raw.endswith(b"\n"), "truncated physics stream")
    header = lines[0].split()
    require(
        len(header) == 3 and header[:2] == [b"OBSTACLE1", token.encode()] and int(header[2]) > 0,
        "foreign physics stream",
    )
    total = len(lines) - 2
    require(lines[-1] == f"END {total}".encode(), "missing or inconsistent final count")
    # The SDK may perform a startup iteration at time zero. The first
    # physics sample must still be exactly 1 ms, followed by every step.
    require(lines[1].split()[:1] in ([b"1"], [b"2"]), "unexpected first iteration")
    first_iteration = int(lines[1].split()[0])
    missing_ranges = []
    missing, contacts, first, objects = 0, 0, None, set()
    for index, line in enumerate(lines[1:-1], 1):
        fields = line.split(maxsplit=3)
        if (
            len(fields) < 3
            or int(fields[0]) != first_iteration + index - 1
            or int(fields[1]) != index * 1_000_000
        ):
            raise ValueError(f"obstacle witness: discontinuity at step {index}")
        if fields[2] == b"0" and len(fields) == 3:
            continue
        if fields[2] == b"-1" and len(fields) == 3:
            if missing_ranges and missing_ranges[-1][1] == index - 1:
                missing_ranges[-1][1] = index
            else:
                missing_ranges.append([index, index])
            missing += 1
            continue
        require(int(fields[2]) > 0 and len(fields) == 4, "malformed contact record")
        contacts += 1
        if first is None:
            first = index
        pairs = fields[3].split()
        require(len(pairs) == int(fields[2]), "wrong contact count")
        for pair in pairs:
            ids = pair.split(b":", 2)
            require(
                len(ids) == 3
                and header[2] in ids[:2]
                and ids[0] != ids[1]
                and ids[2]
                and all(int(x) > 0 for x in ids[:2]),
                "unbound contact pair",
            )
            objects.add(pair.decode())
    require(total * 1_000_000 >= home_ns, "observation ended before home")
    return dict(
        state="CONTACT" if contacts else "UNOBSERVED" if missing else "CLEAR",
        steps=total,
        first_iteration=first_iteration,
        missing_ranges=missing_ranges,
        covered=total - missing,
        missing=missing,
        contact_steps=contacts,
        first_contact=first,
        contact_pairs=sorted(objects),
        last_sim_ns=total * 1_000_000,
        trace_sha256=sha256(raw).hexdigest(),
    )


def evidence(log, token, home, runtime=None):
    template, plugin = overlay()
    sdf = log.with_suffix(".sdf").read_bytes()
    require(sdf == bound_world(template, plugin, token, runtime), "world changed")
    summary = grade(log.with_suffix(".steps").read_bytes(), token, home["samples"][-1]["stamp_ns"])
    return dict(
        summary,
        trial=token,
        world_sha256=sha256(sdf).hexdigest(),
        plugin_sha256=sha256(plugin.read_bytes()).hexdigest(),
    )
