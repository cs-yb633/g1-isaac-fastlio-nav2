"""Offline contract checks. No Docker daemon, ROS installation, or robot required."""

import asyncio
import configparser
import importlib.util
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[2]
ORIN = ROOT / "deploy/orin_arm64"
FOX = ROOT / "deploy/foxglove"
BRINGUP = ROOT / "src/g1_nav_bringup"
COMPOSE = yaml.safe_load((ORIN / "compose.orin.yaml").read_text())
BRIDGE = yaml.safe_load((ORIN / "foxglove_bridge_params.yaml").read_text())["foxglove_bridge"]["ros__parameters"]
spec = importlib.util.spec_from_file_location("gateway", FOX / "wireless_gateway.py")
gateway = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gateway)


def test_source_locks_match_by_repository():
    root = (ROOT / "docker/Dockerfile").read_text()
    arm = (ORIN / "Dockerfile.arm64").read_text()
    lock = (ROOT / "docs/DEPENDENCY_LOCK.md").read_text()
    upstream = dict(re.findall(r"`([a-f0-9]{40})` \| https://github.com/([^\s|]+)", lock))
    arg = r"^ARG (\w+_REV)=([0-9a-f]{40})$"
    pins = re.findall(arg, root, re.M)
    assert len(pins) == len(upstream) == 6
    assert sorted(re.findall(arg, arm, re.M)) == sorted(pins)
    assert {sha for _, sha in pins} == upstream.keys()
    assert set(re.findall(r"\b[0-9a-f]{40}\b", arm)) == upstream.keys()
    for key, sha in pins:
        clone = arm.split(f"github.com/{upstream[sha]}.git", 1)[1].split("git clone", 1)[0]
        assert re.search(r"checkout[^\n]*\$\{?" + key + r"\b", clone), f"wrong checkout: {key}"
    version, = re.findall(r"CycloneDDS Python \| `([^\x60]+)`", lock)
    for dockerfile in (root, arm):
        assert re.findall(r"cyclonedds==([\d.]+)", dockerfile) == [version]


def test_arm_build_dependencies_and_memory():
    arm = (ORIN / "Dockerfile.arm64").read_text()
    assert "ros:humble-ros-base-jammy" in arm
    assert "CYCLONEDDS_HOME" in arm and "cmake" in arm
    assert "CMAKE_BUILD_PARALLEL_LEVEL=1" in arm and "--executor sequential" in arm
    assert "$(nproc)" not in arm
    for package in ("nav2-mppi-controller", "spatio-temporal-voxel-layer",
                    "nav2-collision-monitor", "foxglove-bridge", "rmw-cyclonedds-cpp"):
        assert "ros-humble-" + package in arm
    assert "websockets==15.0.1" in arm


def test_systemd_and_resolved_launch_safety():
    unit = configparser.ConfigParser(interpolation=None)
    unit.read(ORIN / "g1-nav-orin.service")
    svc = unit["Service"]
    assert svc["User"] != "root" and svc["NoNewPrivileges"] == "true"
    assert "check_orin_env.sh --service" in svc["ExecStartPre"]
    assert "compose.orin.yaml up --no-build" in svc["ExecStart"]
    assert "down --timeout 30" in svc["ExecStop"] and int(svc["TimeoutStopSec"]) > 30
    assert "enable_motion=true" not in (ORIN / "g1-nav-orin.service").read_text()
    command = COMPOSE["services"]["navigation"]["command"]
    launch = (BRINGUP / "launch/navigation_3d.launch.py").read_text()
    assert command[1:5] == ["ros2", "launch", "g1_nav_bringup", "navigation_3d.launch.py"]
    for arg in command[5:]:
        name = arg.split(":=")[0]
        assert re.search(r'DeclareLaunchArgument\(\s*"' + name + '"', launch)
    for name, literal in (("enable_motion", "false"), ("dry_run", "true"),
                          ("use_collision_monitor", "true"), ("use_rviz", "false")):
        args = [a for a in command if a.startswith(name + ":=")]
        assert args == [f"{name}:={literal}"]


def test_compose_isolation_and_persistence():
    services = COMPOSE["services"]
    assert set(services) == {"navigation", "foxglove"}
    for service in services.values():
        assert service["network_mode"] == service["ipc"] == "host"
        assert service["platform"] == "linux/arm64"
        assert service["cpu_shares"] and service["mem_reservation"]
        assert not service.get("privileged") and service["cap_drop"] == ["ALL"]
        assert service["environment"]["CYCLONEDDS_URI"].endswith("/cyclonedds_orin.xml")
        assert service["logging"]["options"] == {"max-size": "10m", "max-file": "3"}
    nav = services["navigation"]
    assert (ORIN / nav["build"]["context"] / nav["build"]["dockerfile"]).resolve() == ORIN / "Dockerfile.arm64"
    for path, mode in (("maps", "ro"), ("waypoints", "rw"), ("recordings", "rw")):
        assert f"../../{path}:/workspace/{path}:{mode}" in nav["volumes"]
    assert services["foxglove"]["command"] == ["/workspace/deploy/foxglove/launch_foxglove_bridge.sh"]
    env = dict(line.split("=", 1) for line in (ORIN / ".env.orin.example").read_text().splitlines()
               if line and not line.startswith("#"))
    assert (env["G1_NETWORK_INTERFACE"], env["G1_DDS_PEER"], env["ROS_DOMAIN_ID"]) == ("lo", "", "85")


def test_cyclone_explicit_unicast_only():
    ns = {"d": "https://cdds.io/config"}
    xml = ET.parse(ORIN / "cyclonedds_orin.xml")
    iface, = xml.findall("d:Domain/d:General/d:Interfaces/d:NetworkInterface", ns)
    assert iface.get("name") == "${G1_NETWORK_INTERFACE:-lo}"
    assert iface.get("multicast") == "false" and iface.get("autodetermine") is None
    assert xml.findtext(".//d:AllowMulticast", namespaces=ns) == "false"
    assert xml.findtext(".//d:DontRoute", namespaces=ns) == "true"
    assert xml.findtext(".//d:ParticipantIndex", namespaces=ns) == "auto"
    assert {p.get("Address") for p in xml.findall(".//d:Peer", ns)} == {
        "${G1_DDS_LOCAL:-127.0.0.1}", "${G1_DDS_PEER:-127.0.0.1}"}


@pytest.mark.parametrize("iface,peer,success", [
    ("lo", "", True), ("lo", "192.0.2.1", False), ("wlan0", "", False), ("wlp1s0", "", False),
])
def test_dds_fails_closed(iface, peer, success):
    env = dict(os.environ, ROS_DOMAIN_ID="85", G1_NETWORK_INTERFACE=iface, G1_DDS_PEER=peer)
    proc = subprocess.run([ORIN / "dds_env.sh", "printenv", "CYCLONEDDS_URI"], env=env,
                          text=True, capture_output=True)
    assert (proc.returncode == 0) is success
    if success:
        assert proc.stdout.strip() == (ORIN / "cyclonedds_orin.xml").as_uri()


def test_all_scripts():
    scripts = sorted(ORIN.glob("*.sh")) + sorted(FOX.glob("*.sh"))
    assert {"check_orin_env.sh", "setup_orin.sh", "launch_foxglove_bridge.sh"} <= {p.name for p in scripts}
    for path in scripts:
        assert os.access(path, os.X_OK)
        subprocess.run(["bash", "-n", path], check=True)


def project_topics():
    rviz = yaml.safe_load((BRINGUP / "config/navigation_3d.rviz").read_text())["Visualization Manager"]
    topics = {d["Topic"]["Value"] for d in rviz["Displays"] + rviz["Tools"] if "Topic" in d}
    nav2 = yaml.safe_load((BRINGUP / "config/nav2_mppi_stvl_params.yaml").read_text())
    cm = nav2["collision_monitor"]["ros__parameters"]
    assert cm["PolygonStop"]["polygon_pub_topic"] in topics
    assert nav2["controller_server"]["ros__parameters"]["FollowPath"]["visualize"] is True
    topics.update([cm["cmd_vel_out_topic"], cm["scan"]["topic"],
                   nav2["bt_navigator"]["ros__parameters"]["odom_topic"], "/tf", "/tf_static"])
    executor = (ROOT / "src/g1_nav_control/g1_nav_control/g1_cmd_vel_executor.py").read_text()
    localizer = (ROOT / "src/g1_nav_localization/g1_nav_localization/g1_3d_localizer.py").read_text()
    for topic in ("/g1/motion_status", "/g1/e_stop", "/g1/localization_status"):
        assert f'"{topic}"' in executor
        topics.add(topic)
    for topic in ("/initialpose", "/g1/map_cloud", "/g1/localization_status", "/g1/obstacle_cloud"):
        assert f'"{topic}"' in localizer
    return topics


def test_bridge_filters_and_gateway():
    assert (BRIDGE["address"], BRIDGE["port"]) == ("127.0.0.1", 8766)
    assert BRIDGE["capabilities"] == ["clientPublish"]
    assert not any(BRIDGE[k] for k in ("sysinfo", "include_hidden", "remote_access"))
    assert set(BRIDGE["topic_whitelist"]) == {f"^{t}$" for t in project_topics()}
    assert set(BRIDGE["client_topic_whitelist"]) == {
        "^/initialpose$", "^/goal_pose$", "^/g1/e_stop$"}
    for key in ("service_whitelist", "param_whitelist", "asset_uri_allowlist"):
        assert BRIDGE[key] == ["(?!)"]
    fastlio = yaml.safe_load((BRINGUP / "config/fast_lio_mid360.yaml").read_text())["/**"]["ros__parameters"]
    for key in ("imu_topic", "lid_topic"):
        assert not any(re.fullmatch(p, fastlio["common"][key]) for p in BRIDGE["topic_whitelist"])
    assert {f"^{t}$" for t in gateway.PUBLISH_TYPES} == set(BRIDGE["client_topic_whitelist"])
    assert gateway.RATES.keys() <= project_topics()
    assert gateway.BYTES_PER_SECOND * 8 < 3_000_000
    assert gateway.CLOUD_POINTS["/g1/obstacle_cloud"] <= 1000


def test_client_publication_policy():
    session = gateway.Session()
    channel = dict(id=5, topic="/g1/e_stop", encoding="cdr", schemaName="std_msgs/Bool")
    advertise = dict(op="advertise", channels=[channel])
    valid = json.loads(session.client_frame(json.dumps(advertise)))
    assert valid["channels"][0]["schemaName"] == "std_msgs/msg/Bool"
    frame = struct.pack("<BI", 1, 5) + b"payload"
    assert session.client_frame(frame) == frame
    session.client_frame(json.dumps(dict(op="unadvertise", channelIds=[5])))
    for bad in (frame, bytes([2]) + frame[1:], json.dumps(dict(op="advertise", channels=[
        dict(channel, topic="/cmd_vel")])), json.dumps(dict(op="advertise", channels=[
            dict(channel, schemaName="std_msgs/msg/String")]))):
        with pytest.raises(ValueError):
            session.client_frame(bad)
    assert session.client_frame('{"op":"setParameters"}') is None


def test_layout_graph_and_topics():
    layout = json.loads((FOX / "g1_v2_layout.json").read_text())
    panels = layout["configById"]

    def leaves(split):
        if isinstance(split, str):
            return [split]
        assert split["direction"] in ("row", "column")
        assert 0 < split["splitPercentage"] < 100
        return leaves(split["first"]) + leaves(split["second"])

    assert sorted(leaves(layout["layout"])) == sorted(panels)
    scene = panels["3D!navigation"]
    assert scene["followTf"] == scene["fixedFrame"] == "map"
    assert scene["publish"]["poseTopic"] == "/goal_pose"
    assert scene["publish"]["poseEstimateTopic"] == "/initialpose"
    visible = {key for key, cfg in scene["topics"].items() if cfg["visible"]}
    assert {"/tf", "/tf_static", "/map", "/g1/map_cloud", "/g1/obstacle_cloud",
            "/local_costmap/costmap", "/plan", "/trajectories", "/g1/collision_stop_polygon"} <= visible
    paths = {p["value"] for p in panels["Plot!velocity"]["paths"] if p["enabled"]}
    assert paths == {f"{topic}.{axis}" for topic in ("/cmd_vel", "/odom.twist.twist")
                     for axis in ("linear.x", "linear.y", "angular.z")}
    for name in ("localization", "motion"):
        assert panels["RawMessages!" + name]["topicPath"] == f"/g1/{name}_status"
    for name, engage in (("stop", True), ("clear", False)):
        button = panels["Publish!" + name]
        assert button["topicName"] == "/g1/e_stop" and button["datatype"] == "std_msgs/msg/Bool"
        assert button["advancedView"] is False and json.loads(button["value"])["data"] is engage
    # Check topic keys and message paths, including optional indicators.
    references = set(re.findall(r'"(/[\w/]+)(?=[."])', json.dumps(panels)))
    assert references == project_topics() - {"/scan"}


def test_gateway_throttles_without_blocking_publications(monkeypatch):
    delays = []

    async def sleep(delay):
        delays.append(delay)

    class Client:
        async def send(self, chunks):
            self.data = b"".join([part async for part in chunks])
            raise StopAsyncIteration

    async def check():
        session = gateway.Session()
        client = Client()
        payload = bytes(gateway.BYTES_PER_SECOND)
        await session.queue.put(("/tf_static", payload))
        with pytest.raises(StopAsyncIteration):
            await session.send(client)
        assert client.data == payload

    monkeypatch.setattr(gateway.asyncio, "sleep", sleep)
    asyncio.run(check())
    assert sum(delays) == pytest.approx(1.0)
    assert max(delays) <= 0.025
