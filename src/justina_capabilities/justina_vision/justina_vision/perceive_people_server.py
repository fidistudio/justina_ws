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

"""PerceivePeople Skill: who is in front of the robot, where and what they are doing."""

from collections.abc import Sequence
from dataclasses import dataclass
import threading

import cv2
from diagnostic_msgs.msg import KeyValue
from geometry_msgs.msg import Point
from justina_interfaces.action import PerceivePeople
from justina_interfaces.msg import Keypoint3D, Person, PersonArray
from justina_skill_utils import GoalPolicy, LifecycleGatedActionServer, load_plugin
from justina_vision.attributes import dominant_color
from justina_vision.body3d import Body3D, lift_body
from justina_vision.gesture_rules import Gesture, Posture, read_arms, read_posture
from justina_vision.person_tracker import PersonTracker, Track
from justina_vision.pose_estimator import BodyPose, Keypoint, PoseEstimator
from justina_vision.result_view import Mark, ResultView
from justina_vision.rgbd_source import RgbdFrame, RgbdSource
import numpy as np
from rclpy.action.server import ServerGoalHandle
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

ESTIMATOR_GROUP = 'justina_vision.pose_estimators'
_POLL_S = 0.1  # how often the threads check whether to stop

_ESTIMATOR_PARAMETERS = ('pose_model', 'device', 'min_score', 'max_overlap')

_POSTURES = {
    Posture.UNKNOWN: Person.POSTURE_UNKNOWN,
    Posture.STANDING: Person.POSTURE_STANDING,
    Posture.SITTING: Person.POSTURE_SITTING,
    Posture.LYING: Person.POSTURE_LYING,
}
_GESTURES = {
    Gesture.NONE: Person.GESTURE_NONE,
    Gesture.WAVING: Person.GESTURE_WAVING,
    Gesture.RAISING_LEFT_ARM: Person.GESTURE_RAISING_LEFT_ARM,
    Gesture.RAISING_RIGHT_ARM: Person.GESTURE_RAISING_RIGHT_ARM,
    Gesture.POINTING_LEFT: Person.GESTURE_POINTING_LEFT,
    Gesture.POINTING_RIGHT: Person.GESTURE_POINTING_RIGHT,
}


@dataclass(frozen=True, slots=True, eq=False)
class SeenPerson:
    """A person as published, and where it came from in the image."""

    message: Person
    pose: BodyPose


@dataclass(frozen=True, slots=True, eq=False)
class Sighting:
    """Everybody in one image, the closest to the camera first."""

    frame: RgbdFrame
    people: Sequence[SeenPerson]


class PerceivePeopleServer(LifecycleNode):
    """
    Lifecycle node that publishes the people it sees and serves PerceivePeople.

    While active, one thread looks at the camera and publishes on ``people``;
    a goal only waits for what that thread sees.
    """

    def __init__(self, source: RgbdSource, view: ResultView, **kwargs) -> None:
        super().__init__('perceive_people', **kwargs)
        self.declare_parameter('backend', 'onnx')
        self.declare_parameter('pose_model', '')
        self.declare_parameter('device', 'auto')  # auto, cuda or cpu
        self.declare_parameter('min_score', 0.5)
        self.declare_parameter('max_overlap', 0.7)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('max_rate_hz', 15.0)
        self.declare_parameter('forget_s', 3.0)
        self.declare_parameter('find_timeout_s', 5.0)
        self._source = source
        self._view = view
        self._estimator: PoseEstimator | None = None
        self._server: LifecycleGatedActionServer | None = None
        self._publisher = None
        self._watcher: threading.Thread | None = None
        self._stop_watching = threading.Event()
        self._seen = threading.Condition()
        self._newest: Sighting | None = None

    # Lifecycle ---------------------------------------------------------------

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        try:
            self._estimator = load_plugin(ESTIMATOR_GROUP, self._param('backend'))()
            self._estimator.load({name: self._param(name) for name in _ESTIMATOR_PARAMETERS})
        except Exception as error:  # a missing model or library; anything goes
            self.get_logger().error(f'configure failed: {error!r}')
            self._release()
            return TransitionCallbackReturn.FAILURE
        self._publisher = self.create_publisher(PersonArray, 'people', qos_profile_sensor_data)
        self._server = LifecycleGatedActionServer(
            self, PerceivePeople, 'perceive_people', self._execute, GoalPolicy.QUEUE)
        self.get_logger().info(f'ready: {self._estimator.description}')
        return super().on_configure(state)

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._source.acquire()
        self._stop_watching.clear()
        self._watcher = threading.Thread(target=self._watch, name='people_watcher')
        self._watcher.start()
        self._server.set_active(True)
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._server.set_active(False)
        self._stop_watcher()
        return super().on_deactivate(state)

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._release()
        return super().on_cleanup(state)

    def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._release()
        return super().on_shutdown(state)

    def destroy_node(self) -> None:
        self._release()
        super().destroy_node()

    def _stop_watcher(self) -> None:
        if self._watcher is None:
            return
        self._stop_watching.set()
        self._watcher.join()
        self._watcher = None
        self._source.release()

    def _release(self) -> None:
        if self._server is not None:
            self._server.destroy()
        self._stop_watcher()
        if self._publisher is not None:
            self.destroy_publisher(self._publisher)
        if self._estimator is not None:
            self._estimator.unload()
        self._estimator = self._server = self._publisher = self._newest = None

    # Watching ----------------------------------------------------------------

    def _watch(self) -> None:
        """Look at the newest image, publish and start again, until deactivated."""
        tracker = PersonTracker(self._param('forget_s'))
        map_frame = self._param('map_frame')
        period_s = 1.0 / self._param('max_rate_hz')
        last_stamp = self._source.get_clock().now()
        while not self._stop_watching.is_set():
            frame = self._source.wait_frame(last_stamp, _POLL_S, self._stop_watching.is_set)
            if frame is None:
                continue
            last_stamp = frame.stamp
            map_from_camera = self._source.camera_pose(frame, map_frame)
            if map_from_camera is None:
                continue
            sighting = self._look(frame, map_from_camera, tracker)
            message = PersonArray(people=[person.message for person in sighting.people])
            message.header.frame_id = map_frame
            message.header.stamp = frame.stamp.to_msg()
            self._publisher.publish(message)
            with self._seen:
                self._newest = sighting
                self._seen.notify_all()
            elapsed_s = (self._source.get_clock().now() - frame.stamp).nanoseconds * 1e-9
            self._stop_watching.wait(min(max(period_s - elapsed_s, 0.0), period_s))

    def _look(self, frame: RgbdFrame, map_from_camera: np.ndarray,
              tracker: PersonTracker) -> Sighting:
        bodies = []
        for pose in self._estimator.estimate(frame.color):
            body = lift_body(pose, frame.depth, frame.intrinsics, map_from_camera)
            if body is not None:
                bodies.append((pose, body))
        camera = map_from_camera[:3, 3]
        bodies.sort(key=lambda seen: np.linalg.norm(seen[1].torso - camera))
        time_s = frame.stamp.nanoseconds * 1e-9
        tracks = tracker.update(time_s, [body.torso[:2] for _, body in bodies])
        return Sighting(frame, [
            SeenPerson(self._to_message(pose, body, track, frame.stamp), pose)
            for (pose, body), track in zip(bodies, tracks)])

    def _to_message(self, pose: BodyPose, body: Body3D, track: Track, stamp: Time) -> Person:
        is_waving = track.wave.update(stamp.nanoseconds * 1e-9, body)
        message = Person(
            track_id=track.track_id,
            head=_to_point(body.head),
            keypoints=[
                Keypoint3D() if np.isnan(point[2])  # score 0: not seen
                else Keypoint3D(position=_to_point(point), score=float(confidence))
                for point, confidence in zip(body.points, pose.confidence)],
            posture=_POSTURES[read_posture(body)],
            gesture=_GESTURES[Gesture.WAVING if is_waving else read_arms(body)])
        message.pose.header.frame_id = self._param('map_frame')
        message.pose.header.stamp = stamp.to_msg()
        message.pose.pose.position = _to_point(body.torso)
        return message

    # Action ------------------------------------------------------------------

    def _execute(self, goal_handle: ServerGoalHandle) -> PerceivePeople.Result:
        goal = goal_handle.request
        result = PerceivePeople.Result(code=PerceivePeople.Result.UNAVAILABLE)
        if goal.mode != PerceivePeople.Goal.FIND:
            self.get_logger().error(f'mode {goal.mode} is not supported yet: only FIND')
            goal_handle.abort()
            return result

        clock = self._source.get_clock()
        last_stamp = clock.now()  # only what is seen from now on
        deadline = last_stamp.nanoseconds * 1e-9 + (
            goal.timeout_s or self._param('find_timeout_s'))
        while (not self._server.should_stop(goal_handle)
               and clock.now().nanoseconds * 1e-9 < deadline):
            sighting = self._wait_sighting(last_stamp)
            if sighting is None:
                continue
            last_stamp = sighting.frame.stamp
            result.code = PerceivePeople.Result.NOT_FOUND
            found = [person for person in sighting.people if _is_wanted(person.message, goal)]
            if found:
                self._answer(result, sighting, found, goal.want_attributes)
                goal_handle.succeed()
                return result

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif self._server.should_stop(goal_handle):
            result.code = PerceivePeople.Result.UNAVAILABLE
            goal_handle.abort()
        elif result.code == PerceivePeople.Result.NOT_FOUND:
            goal_handle.succeed()  # nobody is there: an answer, not a failure
        else:
            self.get_logger().error('no image or no camera pose: is the camera running?')
            goal_handle.abort()
        return result

    def _wait_sighting(self, after: Time) -> Sighting | None:
        """Return the newest sighting if it is later than ``after``, waiting a moment."""
        def is_ready() -> bool:
            return self._newest is not None and self._newest.frame.stamp > after

        with self._seen:
            return self._newest if self._seen.wait_for(is_ready, _POLL_S) else None

    def _answer(self, result: PerceivePeople.Result, sighting: Sighting,
                found: Sequence[SeenPerson], want_attributes: bool) -> None:
        result.code = PerceivePeople.Result.OK
        result.people = [person.message for person in found]
        if want_attributes:
            for person in found:
                color = _shirt_color(sighting.frame.color, person.pose)
                if color is not None:
                    person.message.attributes = [KeyValue(key='shirt_color', value=color)]
        self._view.show(sighting.frame, [
            Mark(f'person {person.message.track_id} {person.pose.score:.0%}', person.pose.box,
                 person is found[0])
            for person in sighting.people])
        self.get_logger().info(f'found {[person.message.track_id for person in found]}')

    # Parameters --------------------------------------------------------------

    def _param(self, name: str):
        return self.get_parameter(name).value


def _is_wanted(person: Person, goal: PerceivePeople.Goal) -> bool:
    """Tell whether a person is the one of the goal; an empty goal wants anyone."""
    return (goal.track_id in (0, person.track_id)
            and goal.who in ('', person.person_id))


def _shirt_color(image: np.ndarray, pose: BodyPose) -> str | None:
    """Return the color between the shoulders and the hips, if they are visible."""
    corners = [Keypoint.LEFT_SHOULDER, Keypoint.RIGHT_SHOULDER,
               Keypoint.RIGHT_HIP, Keypoint.LEFT_HIP]
    if pose.confidence[corners].min() < 0.5:
        return None
    mask = np.zeros(image.shape[:2], np.uint8)
    cv2.fillConvexPoly(mask, pose.pixels[corners].round().astype(np.int32), 1)
    pixels = image[mask.astype(bool)]
    return dominant_color(pixels) if len(pixels) else None


def _to_point(position: np.ndarray) -> Point:
    x, y, z = map(float, position)
    return Point(x=x, y=y, z=z)
