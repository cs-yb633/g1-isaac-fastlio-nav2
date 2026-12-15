import rclpy
from nav_msgs.msg import Odometry

from g1_nav_adapter.g1_odom_tf_node import G1OdomTfNode


class _RecordingBroadcaster:
    def __init__(self):
        self.calls = []

    def sendTransform(self, transforms):
        self.calls.append(transforms)


class _RecordingPublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def _message(index, x=0.1, vx=0.2, wz=0.1):
    message = Odometry()
    message.header.stamp.sec = index
    message.header.frame_id = "odom"
    message.child_frame_id = "robot_center"
    message.pose.pose.position.x = x
    message.pose.pose.position.z = 0.7
    message.pose.pose.orientation.w = 1.0
    message.twist.twist.linear.x = vx
    message.twist.twist.angular.z = wz
    return message


def test_node_publishes_fifth_valid_sample_with_original_stamp_only():
    rclpy.init()
    node = G1OdomTfNode()
    recorder = _RecordingBroadcaster()
    odom_recorder = _RecordingPublisher()
    node._broadcaster = recorder
    node._odom_publisher = odom_recorder
    try:
        for index in range(1, 5):
            node._on_odometry(_message(index))
            assert recorder.calls == []
            assert odom_recorder.messages == []
        node._on_odometry(_message(5))
        assert len(recorder.calls) == 1
        assert len(recorder.calls[0]) == 2
        assert all(transform.header.stamp.sec == 5 for transform in recorder.calls[0])

        assert len(odom_recorder.messages) == 1
        odom_msg = odom_recorder.messages[0]
        assert odom_msg.header.stamp.sec == 5
        assert odom_msg.header.frame_id == "odom"
        assert odom_msg.child_frame_id == "base_footprint"
        assert odom_msg.pose.pose.position.z == 0.0
        assert odom_msg.twist.twist.linear.x == 0.2
        assert odom_msg.twist.twist.angular.z == 0.1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_node_resets_startup_streak_and_skips_post_qualification_bad_sample():
    rclpy.init()
    node = G1OdomTfNode()
    recorder = _RecordingBroadcaster()
    odom_recorder = _RecordingPublisher()
    node._broadcaster = recorder
    node._odom_publisher = odom_recorder
    try:
        node._on_odometry(_message(1))
        node._on_odometry(_message(2))
        node._on_odometry(_message(3, x=4.009699584e24))
        for index in range(4, 8):
            node._on_odometry(_message(index))
        assert recorder.calls == []
        assert odom_recorder.messages == []
        node._on_odometry(_message(8))
        assert len(recorder.calls) == 1
        assert len(odom_recorder.messages) == 1

        node._on_odometry(_message(9, x=4.009699584e24))
        assert len(recorder.calls) == 1
        assert len(odom_recorder.messages) == 1
        assert node._qualification.statistics.qualified

        node._on_odometry(_message(10))
        assert len(recorder.calls) == 2
        assert len(odom_recorder.messages) == 2
        assert recorder.calls[-1][0].header.stamp.sec == 10
    finally:
        node.destroy_node()
        rclpy.shutdown()
