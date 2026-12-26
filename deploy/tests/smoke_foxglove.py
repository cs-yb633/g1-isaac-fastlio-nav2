"""Offline integration probe. Run only in a network-disabled container with the bridge up."""

import asyncio
import json
import os
import struct
import time

import rclpy
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
from std_msgs.msg import Bool, String
from geometry_msgs.msg import (
    PolygonStamped, PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist,
)
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray
from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosedError


async def probe(node):
    received = []
    node.create_subscription(Bool, "/g1/e_stop", lambda value: received.append(value.data), 10)
    goals, seeds = [], []
    node.create_subscription(PoseStamped, "/goal_pose", goals.append, 10)
    node.create_subscription(PoseWithCovarianceStamped, "/initialpose", seeds.append, 10)
    publisher = node.create_publisher(PointCloud2, "/g1/obstacle_cloud", 1)
    node.create_publisher(Imu, "/utlidar/imu_livox_mid360", 1)
    cloud = PointCloud2(height=1, width=20000, point_step=12, row_step=240000)
    cloud.fields = [PointField(name=axis, offset=i * 4, datatype=7, count=1)
                    for i, axis in enumerate("xyz")]
    cloud.header.frame_id = "base_footprint"
    cloud.data = bytes(cloud.row_step)
    async with connect("ws://127.0.0.1:8765", subprotocols=["foxglove.sdk.v1"], proxy=None) as ws:
        info = json.loads(await ws.recv())
        assert info["capabilities"] == ["clientPublish"]
        channels = {}
        while not {"/g1/obstacle_cloud", "/g1/e_stop"} <= channels.keys():
            reply = json.loads(await ws.recv())
            if reply["op"] == "advertise":
                channels.update({c["topic"]: c["id"] for c in reply["channels"]})
        assert "/utlidar/imu_livox_mid360" not in channels
        await ws.send(json.dumps(dict(op="subscribe", subscriptions=[
            dict(id=7, channelId=channels["/g1/obstacle_cloud"])
        ])))
        ads = [
            dict(id=1, topic="/initialpose", encoding="cdr", schemaName="geometry_msgs/msg/PoseWithCovarianceStamped"),
            dict(id=2, topic="/goal_pose", encoding="cdr", schemaName="geometry_msgs/msg/PoseStamped"),
            dict(id=3, topic="/g1/e_stop", encoding="json", schemaName="std_msgs/msg/Bool"),
        ]
        await ws.send(json.dumps(dict(op="advertise", channels=ads)))
        while not (all(node.count_publishers(a["topic"]) for a in ads) and publisher.get_subscription_count()):
            await asyncio.sleep(0.02)
        for cid, msg in enumerate((PoseWithCovarianceStamped(), PoseStamped()), start=1):
            msg.header.frame_id = "map"
            await ws.send(struct.pack("<BI", 1, cid) + serialize_message(msg))
        while not (goals and seeds):
            rclpy.spin_once(node, timeout_sec=0.01)
            await asyncio.sleep(0.01)
        assert goals[0].header.frame_id == seeds[0].header.frame_id == "map"
        print("CDR /initialpose and /goal_pose received in map frame")
        for value in (True, False):
            await ws.send(struct.pack("<BI", 1, 3) + json.dumps({"data": value}).encode())
            while len(received) < (1 if value else 2):
                rclpy.spin_once(node, timeout_sec=0.01)
                await asyncio.sleep(0.01)
        assert received == [True, False]
        start = time.monotonic()
        count = total = 0

        async def send_clouds():
            while True:
                cloud.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(cloud)
                await asyncio.sleep(0.08)

        sender = asyncio.create_task(send_clouds())
        try:
            while time.monotonic() - start < 2:
                frame = await ws.recv()
                if isinstance(frame, bytes):
                    assert struct.unpack_from("<BI", frame) == (1, 7)
                    msg = deserialize_message(frame[13:], PointCloud2)
                    assert msg.width == 1000 and msg.header.frame_id == cloud.header.frame_id
                    count += 1
                    total += len(frame)
        finally:
            sender.cancel()
            await asyncio.gather(sender, return_exceptions=True)
        elapsed = time.monotonic() - start
        assert 2 <= count <= 4 * elapsed + 1
        assert total * 8 / elapsed < 3_000_000
        print(f"cloud samples={count}, payload={total*8/elapsed/1e6:.3f} Mbps, stop={received}")
        await load_test(ws, node, publisher, cloud, channels)
        bad = dict(id=4, topic="/cmd_vel", encoding="cdr", schemaName="geometry_msgs/msg/Twist")
        await ws.send(json.dumps(dict(op="advertise", channels=[bad])))
        try:
            while True:
                await ws.recv()
        except ConnectionClosedError as error:
            assert error.rcvd.code == 1008
        assert node.count_publishers("/cmd_vel") == 1  # only our synthetic publisher
        print("raw IMU hidden, client /cmd_vel denied")


async def load_test(ws, node, obstacles, cloud, channels):
    """Simulate all 14 monitored streams, including one transfer of both static maps."""
    def grid(n):
        msg = OccupancyGrid()
        msg.info.width = msg.info.height = n
        msg.info.resolution = 0.05
        msg.data = [0] * (n * n)
        return msg

    # Tick every 50 ms. A zero period means one static sample.
    streams = {
        "/g1/map_cloud": (cloud, 0),
        "/map": (grid(800), 0),
        "/tf_static": (TFMessage(transforms=[TransformStamped()]), 0),
        "/tf": (TFMessage(transforms=[TransformStamped()] * 3), 1),
        "/trajectories": (MarkerArray(markers=[Marker(ns="Candidate Trajectories")] * 2840), 1),
        "/local_costmap/costmap": (grid(120), 4),
        "/plan": (Path(poses=[PoseStamped()] * 500), 4),
        "/scan": (LaserScan(ranges=[1.0] * 720), 2),
        "/g1/collision_stop_polygon": (PolygonStamped(), 1),
        "/g1/localization_status": (String(data="x" * 360), 1),
        "/g1/motion_status": (String(data="x" * 250), 10),
        "/cmd_vel": (Twist(), 1),
        "/odom": (Odometry(), 2),
    }
    pubs = [(node.create_publisher(type(msg), topic, 1), serialize_message(msg), period)
            for topic, (msg, period) in streams.items()]
    pubs.append((obstacles, serialize_message(cloud), 2))
    while not streams.keys() <= channels.keys():
        frame = await ws.recv()
        if isinstance(frame, str):
            reply = json.loads(frame)
            if reply["op"] == "advertise":
                channels.update({c["topic"]: c["id"] for c in reply["channels"]})
    ids = dict(enumerate(streams, start=10))
    await ws.send(json.dumps(dict(op="subscribe", subscriptions=[
        dict(id=sid, channelId=channels[topic]) for sid, topic in ids.items()
    ])))
    while not all(pub.get_subscription_count() for pub, _, _ in pubs):
        await asyncio.sleep(0.02)
    ids[7] = "/g1/obstacle_cloud"
    start = time.monotonic()
    seen, total = set(), 0

    async def send_load():
        tick = 0
        while True:
            for pub, data, period in pubs:
                if tick == 0 or (period and tick % period == 0):
                    pub.publish(data)
            tick += 1
            await asyncio.sleep(max(0, start + tick * 0.05 - time.monotonic()))

    # Do not cancel a partial fragmented WebSocket receive between publisher ticks.
    sender = asyncio.create_task(send_load())
    try:
        while time.monotonic() - start < 6:
            frame = await ws.recv()
            total += len(frame)
            if isinstance(frame, bytes):
                sid = struct.unpack_from("<I", frame, 1)[0]
                seen.add(ids[sid])
                if ids[sid] == "/trajectories":
                    assert len(deserialize_message(frame[13:], MarkerArray).markers) == 80
                elif ids[sid] == "/map":
                    assert deserialize_message(frame[13:], OccupancyGrid).info.width == 400
                elif ids[sid] == "/g1/map_cloud":
                    assert deserialize_message(frame[13:], PointCloud2).width == 10000
    finally:
        sender.cancel()
        await asyncio.gather(sender, return_exceptions=True)
    mbps = total * 8 / (time.monotonic() - start) / 1e6
    print(f"streams={len(seen)}, aggregate payload including both maps={mbps:.3f} Mbps")
    assert seen == set(ids.values()), set(ids.values()) - seen
    assert mbps < 3


if __name__ == "__main__":
    if os.environ.get("ROS_DOMAIN_ID") != "85" or set(os.listdir("/sys/class/net")) != {"lo"}:
        raise SystemExit("Requires ROS_DOMAIN_ID=85 and docker run --network none")
    rclpy.init()
    test_node = rclpy.create_node("g1_t5_offline_probe")
    try:
        asyncio.run(asyncio.wait_for(probe(test_node), 35))
    finally:
        test_node.destroy_node()
        rclpy.shutdown()
