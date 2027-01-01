# Copyright 2026 Fidel Martinez
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""An action server that only takes goals while its lifecycle node is active."""

from collections import deque
from collections.abc import Callable
import enum
import threading
from typing import Any

from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node


class GoalPolicy(enum.Enum):
    """What the server does with a goal that arrives while another one runs."""

    REJECT_IF_BUSY = enum.auto()
    QUEUE = enum.auto()
    PREEMPT = enum.auto()


ExecuteCallback = Callable[[ServerGoalHandle], Any]


def _goal_key(goal_handle: ServerGoalHandle) -> bytes:
    # ServerGoalHandle defines __eq__ but not __hash__, so key it by its UUID.
    return bytes(goal_handle.goal_id.uuid)


class LifecycleGatedActionServer:
    """
    Action server for a Skill: one goal at a time, and only while active.

    Goals are rejected while the node is inactive. Accepted goals run one at
    a time, in order. A goal is *urgent* when the policy is PREEMPT or when
    ``is_urgent(goal)`` says so: it stops the running goal, drops the queue
    and runs next.

    The execute callback owns the terminal state of its goal. It must poll
    ``should_stop(goal_handle)`` and, when it turns true, return soon with
    ``canceled()`` if a cancel was requested or ``abort()`` otherwise. Dropped
    goals, and goals canceled while queued, run the callback at once, with
    should_stop() already true.
    """

    def __init__(
        self,
        node: Node,
        action_type: Any,
        action_name: str,
        execute: ExecuteCallback,
        policy: GoalPolicy = GoalPolicy.REJECT_IF_BUSY,
        is_urgent: Callable[[Any], bool] | None = None,
    ) -> None:
        self._execute_callback = execute
        self._policy = policy
        self._is_urgent = is_urgent or (lambda _goal: False)
        self._lock = threading.Lock()
        self._active = False
        self._current: ServerGoalHandle | None = None
        self._queue: deque[ServerGoalHandle] = deque()
        self._stopped: set[bytes] = set()
        self._server = ActionServer(
            node,
            action_type,
            action_name,
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            handle_accepted_callback=self._on_accepted,
            cancel_callback=self._on_cancel,
            callback_group=ReentrantCallbackGroup(),
        )

    @property
    def is_active(self) -> bool:
        return self._active

    def set_active(self, active: bool) -> None:
        """Open or close the gate; closing it stops the current and queued goals."""
        with self._lock:
            self._active = active
            dropped = [] if active else self._stop_all()
        for goal_handle in dropped:
            goal_handle.execute()

    def should_stop(self, goal_handle: ServerGoalHandle) -> bool:
        """Tell the execute callback whether to give up on its goal now."""
        return (goal_handle.is_cancel_requested
                or not goal_handle.is_active
                or _goal_key(goal_handle) in self._stopped)

    def destroy(self) -> None:
        self.set_active(False)
        self._server.destroy()

    def _on_goal(self, goal: Any) -> GoalResponse:
        with self._lock:
            busy = self._current is not None
            if not self._active:
                return GoalResponse.REJECT
            if busy and self._policy is GoalPolicy.REJECT_IF_BUSY:
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_accepted(self, goal_handle: ServerGoalHandle) -> None:
        to_run = []
        with self._lock:
            if self._current is None:
                self._current = goal_handle
                to_run.append(goal_handle)
            elif self._policy is GoalPolicy.PREEMPT or self._is_urgent(goal_handle.request):
                to_run.extend(self._stop_all())
                self._queue.appendleft(goal_handle)
            else:
                self._queue.append(goal_handle)
        for handle in to_run:
            handle.execute()

    def _on_cancel(self, goal_handle: ServerGoalHandle) -> CancelResponse:
        """Let a queued goal end now: who cancels it may be waiting for the result."""
        with self._lock:
            is_queued = goal_handle in self._queue
            if is_queued:
                self._queue.remove(goal_handle)
                self._stopped.add(_goal_key(goal_handle))
        if is_queued:
            goal_handle.execute()
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle: ServerGoalHandle) -> Any:
        try:
            return self._execute_callback(goal_handle)
        finally:
            self._finish(goal_handle)

    def _finish(self, goal_handle: ServerGoalHandle) -> None:
        next_goal = None
        with self._lock:
            self._stopped.discard(_goal_key(goal_handle))
            if self._current is goal_handle:
                self._current = self._queue.popleft() if self._queue else None
                next_goal = self._current
        if next_goal is not None:
            next_goal.execute()

    def _stop_all(self) -> list[ServerGoalHandle]:
        """Mark every goal as stopped and return the queued ones to run out."""
        dropped = list(self._queue)
        self._queue.clear()
        if self._current is not None:
            self._stopped.add(_goal_key(self._current))
        self._stopped.update(_goal_key(handle) for handle in dropped)
        return dropped
