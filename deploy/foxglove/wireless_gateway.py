"""Single-operator Foxglove WebSocket v1 relay. No ROS publishers or DDS participants."""

import asyncio
import json
import math
import struct
import time

PROTOCOL = "foxglove.sdk.v1"
BYTES_PER_SECOND = 240_000
CHUNK = 6000
PUBLISH_TYPES = {
    "/initialpose": "geometry_msgs/msg/PoseWithCovarianceStamped",
    "/goal_pose": "geometry_msgs/msg/PoseStamped",
    "/g1/e_stop": "std_msgs/msg/Bool",
}
# Only thin visualization copies. TF has multiple publishers, so never sample it by topic.
RATES = {
    "/g1/obstacle_cloud": 4,
    "/trajectories": 1,
    "/local_costmap/costmap": 2,
    "/scan": 4,
    "/plan": 2,
    "/odom": 10,
    "/cmd_vel": 10,
    "/g1/localization_status": 5,
    "/g1/collision_stop_polygon": 5,
}
CLOUD_POINTS = {"/g1/obstacle_cloud": 1000, "/g1/map_cloud": 10_000}


def preview(topic, frame):
    """Keep the subscription id, log time, ROS header and coordinate system unchanged."""
    from rclpy.serialization import deserialize_message, serialize_message

    if topic in CLOUD_POINTS:
        from sensor_msgs.msg import PointCloud2
        msg = deserialize_message(frame[13:], PointCloud2)
        # Both V2 publishers produce packed, unorganized XYZ float32.
        if msg.height != 1 or msg.point_step != 12 or len(msg.data) != msg.width * 12:
            raise ValueError("expected G1 packed XYZ cloud")
        stride = max(1, math.ceil(msg.width / CLOUD_POINTS[topic]))
        if stride == 1:
            return frame
        import numpy as np
        msg.data = np.frombuffer(msg.data, dtype="V12")[::stride].tobytes()
        msg.width = len(msg.data) // 12
        msg.row_step = len(msg.data)
    elif topic == "/trajectories":
        from visualization_msgs.msg import MarkerArray
        msg = deserialize_message(frame[13:], MarkerArray)
        # Humble MPPI appends the optimal 40 steps after all candidates.
        msg.markers = msg.markers[-80:]
    elif topic == "/plan":
        from nav_msgs.msg import Path
        msg = deserialize_message(frame[13:], Path)
        if len(msg.poses) > 128:
            msg.poses = msg.poses[:-1:math.ceil((len(msg.poses) - 1) / 127)] + msg.poses[-1:]
    elif topic == "/map":
        from nav_msgs.msg import OccupancyGrid
        msg = deserialize_message(frame[13:], OccupancyGrid)
        w, h = msg.info.width, msg.info.height
        step = math.ceil(max(w, h) / 400)
        if step <= 1:
            return frame
        import numpy as np
        grid = np.frombuffer(msg.data, dtype=np.int8).reshape(h, w)
        padded = np.pad(grid, ((0, -h % step), (0, -w % step)), constant_values=-1)
        cells = padded.reshape(padded.shape[0] // step, step, -1, step).max(axis=(1, 3))
        msg.info.height, msg.info.width = cells.shape
        msg.info.resolution *= step
        msg.data = cells.ravel().tolist()
    else:
        return frame
    return frame[:13] + serialize_message(msg)


class Session:
    def __init__(self):
        self.channels = {}
        self.subscriptions = {}
        self.publishers = set()
        self.next_sample = {}
        self.queue = asyncio.Queue(maxsize=128)
        self.latest = {}

    def client_frame(self, frame):
        # Enforce locally even with bridge versions that ignore client_topic_whitelist.
        if isinstance(frame, bytes):
            if len(frame) <= 5 or frame[0] != 1 or struct.unpack_from("<I", frame, 1)[0] not in self.publishers:
                raise ValueError("invalid publication")
            return frame
        obj = json.loads(frame)
        op = obj["op"]
        if op == "advertise":
            channels = []
            for item in obj["channels"]:
                topic, cid = item["topic"], item["id"]
                expected = PUBLISH_TYPES.get(topic)
                if (not expected or item["schemaName"] not in (expected, expected.replace("/msg/", "/"))
                        or item["encoding"] not in ("cdr", "json") or cid in self.publishers):
                    raise ValueError("publication not allowed")
                channels.append(dict(id=cid, topic=topic, schemaName=expected, encoding=item["encoding"]))
                self.publishers.add(cid)
            obj["channels"] = channels
        elif op == "unadvertise":
            self.publishers.difference_update(obj["channelIds"])
        elif op == "subscribe":
            for sub in obj["subscriptions"]:
                self.subscriptions[sub["id"]] = self.channels[sub["channelId"]]
        elif op == "unsubscribe":
            for sid in obj["subscriptionIds"]:
                self.subscriptions.pop(sid, None)
                self.next_sample.pop(sid, None)
        else:
            # No services, parameters, assets, graph or other optional capabilities.
            return None
        return json.dumps(obj, allow_nan=False)

    async def upstream(self, client, bridge):
        async for frame in client:
            try:
                allowed = self.client_frame(frame)
            except (KeyError, ValueError, TypeError):
                await client.close(1008, "G1 publish/subscribe policy")
                return
            if allowed is not None:
                await bridge.send(allowed)

    async def receive(self, bridge):
        async for frame in bridge:
            if isinstance(frame, str):
                obj = json.loads(frame)
                if obj["op"] == "advertise":
                    for channel in obj["channels"]:
                        self.channels[channel["id"]] = channel["topic"]
                elif obj["op"] == "unadvertise":
                    for cid in obj["channelIds"]:
                        self.channels.pop(cid, None)
                await self.queue.put(frame)
            elif len(frame) >= 13 and frame[0] == 1:
                sid = struct.unpack_from("<I", frame, 1)[0]
                topic = self.subscriptions.get(sid)
                if topic is None:
                    continue
                if topic in RATES:
                    now = time.monotonic()
                    if now < self.next_sample.get(sid, 0):
                        continue
                    self.next_sample[sid] = now + 1 / RATES[topic]
                    # One pending copy per sampled stream, even during initial map transfer.
                    if sid not in self.latest:
                        await self.queue.put(sid)
                    self.latest[sid] = (topic, frame)
                elif topic != "/tf" or not self.queue.full():
                    await self.queue.put((topic, frame))

    async def send(self, client):
        async def fragments(data):
            # No catch-up burst after an idle period. Pace even schemas and static maps.
            for start in range(0, len(data), CHUNK):
                part = data[start:start + CHUNK]
                size = len(part.encode()) if isinstance(part, str) else len(part)
                await asyncio.sleep(size / BYTES_PER_SECOND)
                yield part

        while True:
            item = await self.queue.get()
            if isinstance(item, str):
                frame = item
            else:
                if isinstance(item, int):
                    topic, frame = self.latest.pop(item)
                    if self.subscriptions.get(item) != topic:
                        continue
                else:
                    topic, frame = item
                if topic in CLOUD_POINTS or topic in ("/plan", "/trajectories", "/map"):
                    frame = await asyncio.to_thread(preview, topic, frame)
            await client.send(fragments(frame))


async def main():
    from websockets.asyncio.client import connect
    from websockets.asyncio.server import serve
    from websockets.exceptions import ConnectionClosed

    operator = asyncio.Lock()

    async def handle(client):
        if operator.locked():
            await client.close(1008, "operator already connected")
            return
        async with operator:
            session = Session()
            async with connect("ws://127.0.0.1:8766", subprotocols=[PROTOCOL], proxy=None,
                               compression=None, max_size=32 << 20, max_queue=4) as bridge:
                tasks = [asyncio.create_task(coro) for coro in (
                    session.upstream(client, bridge), session.receive(bridge), session.send(client)
                )]
                try:
                    done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
                    for task in done:
                        task.result()
                except ConnectionClosed:
                    pass
                finally:
                    for task in tasks:
                        task.cancel()
                    await asyncio.gather(*tasks, return_exceptions=True)

    async with serve(handle, "127.0.0.1", 8765, subprotocols=[PROTOCOL, "foxglove.websocket.v1"],
                     compression=None, max_size=64 << 10, close_timeout=2):
        print("G1 operator endpoint ws://127.0.0.1:8765 (SSH forward only)")
        await asyncio.Future()


if __name__ == "__main__":
    asyncio.run(main())
