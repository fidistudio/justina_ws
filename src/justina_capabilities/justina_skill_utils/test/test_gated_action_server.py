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


"""LifecycleGatedActionServer against a real action client, in one process."""

import threading
import time

from action_msgs.msg import GoalStatus
from example_interfaces.action import Fibonacci
from justina_skill_utils import GoalPolicy, LifecycleGatedActionServer
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor

STEP_S = 0.05
URGENT = 100  # in these tests a goal with order >= URGENT is urgent


def wait_for(future, timeout=5.0):
    deadline = time.monotonic() + timeout
    while not future.done():
        assert time.monotonic() < deadline, 'timed out'
        time.sleep(0.01)
    return future.result()


class Harness:
    """A server node and a client node spinning in a background executor."""

    def __init__(self, policy):
        self.server_node = rclpy.create_node('gated_server')
        self.client_node = rclpy.create_node('gated_client')
        self.started = []
        self.server = LifecycleGatedActionServer(
            self.server_node, Fibonacci, 'fib', self._execute, policy,
            is_urgent=lambda goal: goal.order >= URGENT)
        self.client = ActionClient(self.client_node, Fibonacci, 'fib')
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.server_node)
        self.executor.add_node(self.client_node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        assert self.client.wait_for_server(timeout_sec=5.0)

    def _execute(self, goal_handle):
        if not self.server.should_stop(goal_handle):
            self.started.append(goal_handle.request.order)
        for _ in range(goal_handle.request.order % URGENT):
            if self.server.should_stop(goal_handle):
                break
            time.sleep(STEP_S)
        else:
            goal_handle.succeed()
            return Fibonacci.Result()
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return Fibonacci.Result()

    def send(self, order):
        goal_handle = wait_for(self.client.send_goal_async(Fibonacci.Goal(order=order)))
        return goal_handle

    def status(self, goal_handle):
        return wait_for(goal_handle.get_result_async()).status

    def close(self):
        self.executor.shutdown()
        self.server.destroy()
        self.client.destroy()
        self.server_node.destroy_node()
        self.client_node.destroy_node()


@pytest.fixture(autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def make_harness():
    harnesses = []

    def make(policy, active=True):
        harness = Harness(policy)
        harness.server.set_active(active)
        harnesses.append(harness)
        return harness

    yield make
    for harness in harnesses:
        harness.close()


def test_rejects_goals_while_inactive(make_harness):
    harness = make_harness(GoalPolicy.QUEUE, active=False)
    assert not harness.send(1).accepted


def test_reject_if_busy(make_harness):
    harness = make_harness(GoalPolicy.REJECT_IF_BUSY)
    first = harness.send(10)
    time.sleep(STEP_S)
    assert not harness.send(1).accepted
    assert harness.status(first) == GoalStatus.STATUS_SUCCEEDED


def test_queue_runs_goals_in_order(make_harness):
    harness = make_harness(GoalPolicy.QUEUE)
    goals = [harness.send(order) for order in (3, 2, 1)]
    assert [harness.status(goal) for goal in goals] == [GoalStatus.STATUS_SUCCEEDED] * 3
    assert harness.started == [3, 2, 1]


def test_urgent_goal_stops_current_and_drops_queue(make_harness):
    harness = make_harness(GoalPolicy.QUEUE)
    running = harness.send(40)
    queued = harness.send(2)
    time.sleep(STEP_S)
    urgent = harness.send(URGENT + 1)
    assert harness.status(running) == GoalStatus.STATUS_ABORTED
    assert harness.status(queued) == GoalStatus.STATUS_ABORTED
    assert harness.status(urgent) == GoalStatus.STATUS_SUCCEEDED
    assert harness.started == [40, URGENT + 1]


def test_preempt_policy_makes_every_goal_urgent(make_harness):
    harness = make_harness(GoalPolicy.PREEMPT)
    first = harness.send(40)
    time.sleep(STEP_S)
    second = harness.send(1)
    assert harness.status(first) == GoalStatus.STATUS_ABORTED
    assert harness.status(second) == GoalStatus.STATUS_SUCCEEDED


def test_cancel_running_and_queued_goals(make_harness):
    harness = make_harness(GoalPolicy.QUEUE)
    running = harness.send(40)
    queued = harness.send(40)
    time.sleep(STEP_S)
    wait_for(queued.cancel_goal_async())
    # It ends without waiting for its turn, maybe before it is marked as canceled.
    assert harness.status(queued) in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
    assert running.status == GoalStatus.STATUS_EXECUTING
    wait_for(running.cancel_goal_async())
    assert harness.status(running) == GoalStatus.STATUS_CANCELED
    assert harness.started == [40]


def test_deactivate_stops_everything(make_harness):
    harness = make_harness(GoalPolicy.QUEUE)
    running = harness.send(40)
    queued = harness.send(1)
    time.sleep(STEP_S)
    harness.server.set_active(False)
    assert harness.status(running) == GoalStatus.STATUS_ABORTED
    assert harness.status(queued) == GoalStatus.STATUS_ABORTED
    assert not harness.send(1).accepted
