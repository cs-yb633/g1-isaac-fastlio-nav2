"""Nonblocking cancel-all delivery for a single-threaded ROS executor."""

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal


class CancelClient:
    """Coalesce a latched fault into one request, plus retries and new goals."""

    RETRY_NS = 150_000_000
    REPLY_TIMEOUT_NS = 250_000_000
    STOP_TIMEOUT_NS = 450_000_000

    def __init__(self, node):
        self._client = node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
        self._armed = False
        self._queued = False
        self._future = None
        self._next_try = 0
        self._started = None
        self._active = set()
        self._terminal = set()
        self.requests = self.accepted = self.failures = 0
        self.last_error = ""

    @property
    def goal_active(self):
        return bool(self._active)

    @property
    def pending(self):
        return self._queued or self._future is not None

    def overdue(self, now):
        return (self._started is not None and now - self._started >= self.STOP_TIMEOUT_NS
                and (self.pending or self.goal_active))

    def request(self):
        """An explicit operator request can also catch an unobserved goal."""
        if not self.pending:
            self._queued = True

    def observe(self, msg):
        active, terminal = set(), set()
        for entry in msg.status_list:
            goal_id = bytes(entry.goal_info.goal_id.uuid)
            if entry.status in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                                GoalStatus.STATUS_ABORTED):
                terminal.add(goal_id)
            else:
                active.add(goal_id)
        if self._armed and active - self._active:
            # Do not lose a goal accepted while an earlier RPC is in flight.
            self._queued = True
        self._active, self._terminal = active, terminal

    def _retry(self, now, error):
        self.last_error = str(error)
        self.failures += 1
        self._queued = True
        self._next_try = now + self.RETRY_NS

    def _finish(self, now):
        future, self._future = self._future, None
        if not future.done():
            self._client.remove_pending_request(future)
            self._retry(now, "cancel reply timeout")
            return
        try:
            reply = future.result()
        except Exception as exc:
            self._retry(now, exc)
            return
        if reply.return_code != CancelGoal.Response.ERROR_NONE:
            self._retry(now, f"CancelGoal returned {reply.return_code}")
            return
        # The response is acceptance, not completion. Status may arrive first.
        accepted = {bytes(goal.goal_id.uuid) for goal in reply.goals_canceling}
        if self._active - accepted:
            self._retry(now, "active goal not acknowledged")
            return
        self._active.update(accepted - self._terminal)
        self._queued = False  # All currently observed goals were covered.
        self.accepted += 1
        self.last_error = ""

    def tick(self, now, cancel):
        if cancel and not self._armed:
            self._queued = True  # Even if the status stream missed the goal.
        self._armed = cancel
        if self._future is not None:
            if not self._future.done() and now < self._deadline:
                return
            self._finish(now)

        if not cancel or not (self.pending or self.goal_active):
            self._started = None
            return
        if self._started is None:
            self._started = now
        if not self._queued or now < self._next_try:
            return
        if not self._client.service_is_ready():
            self.last_error = "cancel service unavailable"
            return
        try:
            # Zero UUID and zero stamp cancel every goal.
            self._future = self._client.call_async(CancelGoal.Request())
        except Exception as exc:
            self._retry(now, exc)
            return
        self._deadline = now + self.REPLY_TIMEOUT_NS
        self.requests += 1
        self._queued = False
