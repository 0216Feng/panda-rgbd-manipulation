"""Run the original fixed-joint smoke with an additional OMPL planner registry."""

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    source = (
        Path(get_package_share_directory("panda_manipulation")) / "launch/mtc_plan_smoke.launch.py"
    )
    spec = spec_from_file_location("_panda_reference_base", source)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    model = module.planning_model_config
    nodes = module.launch_nodes
    ids = {k + "kConfigDefault": "geometric::" + k for k in ("InformedRRTstar", "BITstar")}

    def config(*args, **kwargs):
        cfg = model(*args, **kwargs)
        ompl = cfg.planning_pipelines["ompl"]
        ompl["planning_plugins"] = ["panda_optimizer_reference/Manager"]
        for planner, kind in ids.items():
            ompl["planner_configs"][planner] = {"type": kind}
            ompl["panda_arm"]["planner_configs"].append(planner)
        return cfg

    def plan_only(context):
        get = lambda key: LaunchConfiguration(key).perform(context)
        if (
            get("planner_id") not in ids
            or get("task_profile") != "multistage"
            or get("conditioned_ompl") != "false"
            or get("planner_objective") != "path_length"
            or get("execute_task") != "false"
            or get("start_state_source") != "fixed_joint_positions"
        ):
            raise ValueError("requires a fixed, plan-only optimizer reference")
        return nodes(context)

    module.planning_model_config = config
    module.launch_nodes = plan_only
    return module.generate_launch_description()
