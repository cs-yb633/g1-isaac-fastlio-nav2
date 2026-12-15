"""Validate all V1 & V2 YAML configs, RViz configs, and launch files."""

import ast
import importlib.util
from pathlib import Path
import yaml


BRINGUP_DIR = Path(__file__).resolve().parent.parent
CONFIG_DIR = BRINGUP_DIR / "config"
LAUNCH_DIR = BRINGUP_DIR / "launch"


def test_all_yaml_and_rviz_files_parse():
    expected = [
        "g1_extrinsics.yaml",
        "pointcloud_to_laserscan.yaml",
        "g1_scan_filter.yaml",
        "fast_lio_mid360.yaml",
        "slam_toolbox_mapping.yaml",
        "slam_toolbox_localization.yaml",
        "nav2_params.yaml",
        "nav2_mppi_stvl_params.yaml",
        "mapping.rviz",
        "navigation.rviz",
        "mapping_3d.rviz",
        "navigation_3d.rviz",
    ]
    for name in expected:
        path = CONFIG_DIR / name
        assert path.is_file(), f"Missing config: {path}"
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        assert isinstance(data, dict) and data, f"Empty or invalid YAML: {path}"


def test_frame_and_topic_alignment_across_v1_and_v2():
    extrinsics = yaml.safe_load((CONFIG_DIR / "g1_extrinsics.yaml").read_text())
    for profile in ("g1_29dof_rev_1_0_inverted", "g1_29dof_rev_1_0_upright"):
        assert extrinsics["profiles"][profile]["parent_frame"] == "robot_center"
        assert extrinsics["profiles"][profile]["child_frame"] == "livox_frame"

    fastlio = yaml.safe_load((CONFIG_DIR / "fast_lio_mid360.yaml").read_text())["/**"]["ros__parameters"]
    assert fastlio["common"]["lid_topic"] == "/utlidar/cloud_livox_mid360"
    assert fastlio["preprocess"]["lidar_type"] == 4

    for nav_file in ("nav2_params.yaml", "nav2_mppi_stvl_params.yaml"):
        nav2 = yaml.safe_load((CONFIG_DIR / nav_file).read_text())
        assert nav2["bt_navigator"]["ros__parameters"]["robot_base_frame"] == "base_footprint"
        assert nav2["bt_navigator"]["ros__parameters"]["odom_topic"] == "/odom"
        assert nav2["controller_server"]["ros__parameters"]["odom_topic"] == "/odom"
        assert nav2["collision_monitor"]["ros__parameters"]["cmd_vel_in_topic"] == "/cmd_vel_smoothed"
        assert nav2["collision_monitor"]["ros__parameters"]["cmd_vel_out_topic"] == "/cmd_vel"

    v2 = yaml.safe_load((CONFIG_DIR / "nav2_mppi_stvl_params.yaml").read_text())
    assert v2["controller_server"]["ros__parameters"]["FollowPath"]["plugin"] == "nav2_mppi_controller::MPPIController"
    assert v2["controller_server"]["ros__parameters"]["FollowPath"]["motion_model"] == "Omni"
    assert v2["planner_server"]["ros__parameters"]["GridBased"]["plugin"] == "nav2_smac_planner/SmacPlanner2D"
    lc = v2["local_costmap"]["local_costmap"]["ros__parameters"]
    assert lc["stvl_layer"]["plugin"] == "spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer"
    assert lc["stvl_layer"]["mid360_3d_obstacles"]["topic"] == "/g1/obstacle_cloud"
    assert v2["controller_server"]["ros__parameters"]["FollowPath"]["CostCritic"]["consider_footprint"] is True
    assert v2["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"] is False
    assert "footprint" in lc and "robot_radius" not in lc
    gc = v2["global_costmap"]["global_costmap"]["ros__parameters"]
    assert "footprint" in gc and "robot_radius" not in gc


def test_launch_files_are_valid_python_and_define_generate_launch_description():
    for name in (
        "sensing.launch.py",
        "mapping.launch.py",
        "navigation.launch.py",
        "mapping_3d.launch.py",
        "navigation_3d.launch.py",
    ):
        path = LAUNCH_DIR / name
        assert path.is_file()
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        funcs = {node.name for node in tree.body if isinstance(node, ast.FunctionDef)}
        assert "generate_launch_description" in funcs


def test_v1_and_v2_launch_contexts_resolve_cleanly(tmp_path):
    from launch import LaunchContext

    def _load(name):
        spec = importlib.util.spec_from_file_location(name, LAUNCH_DIR / f"{name}.launch.py")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod

    # V1 sensing
    sensing = _load("sensing")
    ctx = LaunchContext()
    ctx.launch_configurations["extrinsic_profile"] = "g1_29dof_rev_1_0_inverted"
    ctx.launch_configurations["publish_sensor_tf"] = "true"
    assert len(sensing._resolve_sensor_tf_actions(ctx)) == 2

    # V1 navigation (AMCL + SLAM Toolbox)
    nav = _load("navigation")
    dummy_map = tmp_path / "map.yaml"
    dummy_map.write_text("image: map.pgm\nresolution: 0.05\n", encoding="utf-8")
    ctx_amcl = LaunchContext()
    ctx_amcl.launch_configurations.update({
        "localization_mode": "amcl",
        "map": str(dummy_map),
        "slam_map": "",
        "use_collision_monitor": "true",
    })
    assert len(nav._build_localization_and_nav_nodes(ctx_amcl)) >= 12

    # V2 3D mapping
    m3d = _load("mapping_3d")
    ctx_m3d = LaunchContext()
    ctx_m3d.launch_configurations.update({
        "extrinsic_profile": "g1_29dof_rev_1_0_inverted",
        "pcd_output_path": str(tmp_path / "map_3d.pcd"),
    })
    assert len(m3d._build_3d_mapping_nodes(ctx_m3d)) >= 6

    # V2 3D navigation (FAST-LIO2 + 3D ICP + STVL + MPPI)
    n3d = _load("navigation_3d")
    dummy_pcd = tmp_path / "map_3d.pcd"
    dummy_pcd.write_text("# dummy", encoding="utf-8")
    ctx_n3d = LaunchContext()
    ctx_n3d.launch_configurations.update({
        "extrinsic_profile": "g1_29dof_rev_1_0_inverted",
        "map": str(dummy_map),
        "pcd_map": str(dummy_pcd),
        "odom_source": "fast_lio",
        "use_collision_monitor": "true",
    })
    assert len(n3d._build_v2_nav_nodes(ctx_n3d)) >= 16


def test_omni_envelope_covers_rotating_footprint_and_scan():
    import math
    cm = yaml.safe_load((CONFIG_DIR / "nav2_mppi_stvl_params.yaml").read_text())["collision_monitor"]["ros__parameters"]
    stop, slow = [cm[name]["points"] for name in ("PolygonStop", "PolygonSlow")]
    for axis in (0, 1):
        radius = math.hypot(.24, .30)
        assert min(slow[axis::2]) < min(stop[axis::2]) < -radius
        assert max(slow[axis::2]) > max(stop[axis::2]) > radius
    for cfg, key in [("pointcloud_to_laserscan", "range_min"), ("g1_scan_filter", "min_range")]:
        assert yaml.safe_load((CONFIG_DIR / (cfg + ".yaml")).read_text())[cfg]["ros__parameters"][key] < .24
    params = yaml.safe_load((CONFIG_DIR / "fast_lio_mid360.yaml").read_text())["/**"]["ros__parameters"]
    assert params["mapping"]["extrinsic_est_en"] is False
