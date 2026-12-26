"""Deterministic RPC scheduling, including responses racing the status topic."""

from concurrent.futures import Future
from unittest.mock import Mock

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal

from g1_nav_supervisor.cancel_client import CancelClient


def test_absent_then_unresponsive_server_does_not_flood():
    node = Mock()
    client = node.create_client.return_value
    client.service_is_ready.return_value = False
    delivery = CancelClient(node)
    delivery.tick(0, True)
    assert delivery.pending and delivery.requests == 0
    client.service_is_ready.return_value = True
    first, second = Future(), Future()
    client.call_async.side_effect = [first, second]
    delivery.tick(1, True)
    delivery.tick(250_000_000, True)
    assert delivery.requests == 1 and delivery.failures == 0
    delivery.tick(250_000_001, True)
    client.remove_pending_request.assert_called_once_with(first)
    assert delivery.failures == 1 and delivery.pending
    delivery.tick(400_000_000, True)
    assert delivery.requests == 1
    delivery.tick(400_000_001, True)
    assert delivery.requests == 2
    assert not delivery.overdue(449_999_999)
    assert delivery.overdue(450_000_000)
    second.set_result(CancelGoal.Response())
    delivery.tick(460_000_000, True)
    assert not delivery.pending and not delivery.overdue(460_000_000)
    delivery.tick(470_000_000, True)
    assert delivery.accepted == 1 and delivery.requests == 2


def test_late_status_and_partial_acknowledgement():
    node = Mock()
    client = node.create_client.return_value
    first, second = Future(), Future()
    client.call_async.side_effect = [first, second]
    delivery = CancelClient(node)
    first_goal = GoalStatus(status=GoalStatus.STATUS_EXECUTING)
    second_goal = GoalStatus(status=GoalStatus.STATUS_ACCEPTED)
    second_goal.goal_info.goal_id.uuid[0] = 1
    delivery.observe(GoalStatusArray(status_list=[first_goal]))
    delivery.tick(0, True)
    delivery.observe(GoalStatusArray(status_list=[first_goal, second_goal]))
    first.set_result(CancelGoal.Response(goals_canceling=[first_goal.goal_info]))
    delivery.tick(1, True)
    assert delivery.failures and delivery.pending
    first_goal.status = GoalStatus.STATUS_CANCELED
    delivery.observe(GoalStatusArray(status_list=[first_goal, second_goal]))
    delivery.tick(150_000_001, True)
    second.set_result(CancelGoal.Response(goals_canceling=[second_goal.goal_info]))
    delivery.tick(175_000_000, True)
    second_goal.status = GoalStatus.STATUS_CANCELING
    delivery.observe(GoalStatusArray(status_list=[second_goal]))
    assert delivery.goal_active and not delivery.pending
    delivery.tick(500_000_000, True)
    assert delivery.overdue(500_000_000)
    assert delivery.requests == 2
    second_goal.status = GoalStatus.STATUS_CANCELED
    delivery.observe(GoalStatusArray(status_list=[second_goal]))
    assert not delivery.goal_active and not delivery.overdue(500_000_001)
