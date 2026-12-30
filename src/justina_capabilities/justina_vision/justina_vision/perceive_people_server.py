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

from collections import Counter
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from functools import partial
import threading

import cv2
from diagnostic_msgs.msg import KeyValue
from geometry_msgs.msg import Point
from justina_interfaces.action import PerceivePeople
from justina_interfaces.msg import Keypoint3D, Person, PersonArray
from justina_interfaces.srv import MatchPerson
from justina_skill_utils import GoalPolicy, LifecycleGatedActionServer, load_plugin
from justina_vision.attributes import dominant_color, light_gains
from justina_vision.body3d import Body3D, lift_body
from justina_vision.face_recognizer import Face, FaceRecognizer, sharpness
from justina_vision.gesture_rules import Gesture, Posture, read_arms, read_posture
from justina_vision.person_tracker import PersonTracker, Track
from justina_vision.pose_estimator import BodyPose, Keypoint, PoseEstimator
from justina_vision.result_view import Mark, ResultView
from justina_vision.rgbd_source import RgbdFrame, RgbdSource
import numpy as np
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.client import Client
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

ESTIMATOR_GROUP = 'justina_vision.pose_estimators'
RECOGNIZER_GROUP = 'justina_vision.face_recognizers'
MATCH_SERVICE = '/knowledge/match_person'
_SERVICE_TIMEOUT_S = 1.0
_MIN_NOSE_CONFIDENCE = 0.5
_EDGE = 0.06  # of the height of the image: a point this close to the edge may be outside
_HIPS = [Keypoint.LEFT_HIP, Keypoint.RIGHT_HIP]
_MIN_SHARPNESS = 0.7  # of a photo to register, compared to the sharpest one
_POLL_S = 0.1  # how often the threads check whether to stop

_ESTIMATOR_PARAMETERS = ('pose_model', 'device', 'min_score', 'max_overlap')
_RECOGNIZER_PARAMETERS = (
    'face_detector_model', 'face_embedder_model', 'min_face_score', 'min_face_px')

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
    track: Track


@dataclass(frozen=True, slots=True, eq=False)
class Sighting:
    """Everybody in one image, the closest to the camera first."""

    frame: RgbdFrame
    people: Sequence[SeenPerson]


class PerceivePeopleServer(LifecycleNode):
    """
    Lifecycle node that publishes the people it sees and serves PerceivePeople.

    While active, one thread looks at the camera and publishes on ``people``;
    a goal only waits for what that thread sees. Faces are looked at only while
    a goal asks for them; a recognized person keeps the name while it is tracked.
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
        self.declare_parameter('default_timeout_s', 5.0)
        self.declare_parameter('low_head_m', 0.9)
        self.declare_parameter('standing_head_m', 1.45)
        self.declare_parameter('face_backend', 'opencv')
        self.declare_parameter('face_detector_model', '')
        self.declare_parameter('face_embedder_model', '')
        self.declare_parameter('min_face_score', 0.6)
        self.declare_parameter('min_face_px', 28)
        self.declare_parameter('register_samples', 10)
        self.declare_parameter('describe_samples', 5)
        self._source = source
        self._view = view
        self._estimator: PoseEstimator | None = None
        self._recognizer: FaceRecognizer | None = None
        self._match_client: Client | None = None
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
            self._recognizer = load_plugin(RECOGNIZER_GROUP, self._param('face_backend'))()
            self._recognizer.load({name: self._param(name) for name in _RECOGNIZER_PARAMETERS})
        except Exception as error:  # a missing model or library; anything goes
            self.get_logger().error(f'configure failed: {error!r}')
            self._release()
            return TransitionCallbackReturn.FAILURE
        self._publisher = self.create_publisher(PersonArray, 'people', qos_profile_sensor_data)
        self._match_client = self.create_client(  # answers arrive while a goal runs
            MatchPerson, MATCH_SERVICE, callback_group=MutuallyExclusiveCallbackGroup())
        self._server = LifecycleGatedActionServer(
            self, PerceivePeople, 'perceive_people', self._execute, GoalPolicy.QUEUE)
        self.get_logger().info(f'ready: {self._estimator.description}; '
                               f'{self._recognizer.description}')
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
        if self._match_client is not None:
            self.destroy_client(self._match_client)
        if self._recognizer is not None:
            self._recognizer.unload()
        if self._estimator is not None:
            self._estimator.unload()
        self._estimator = self._recognizer = self._match_client = None
        self._server = self._publisher = self._newest = None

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
            try:
                sighting = self._look(frame, map_from_camera, tracker)
            except Exception as error:  # one bad image must not leave the robot blind
                self.get_logger().error(f'image skipped: {error!r}', throttle_duration_sec=5.0)
                continue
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
            SeenPerson(self._to_message(pose, body, track, frame.stamp), pose, track)
            for (pose, body), track in zip(bodies, tracks)])

    def _to_message(self, pose: BodyPose, body: Body3D, track: Track, stamp: Time) -> Person:
        is_waving = track.wave.update(stamp.nanoseconds * 1e-9, body)
        low_head = self._param('low_head_m')
        posture = read_posture(body, low_head, self._param('standing_head_m'))
        gesture = Gesture.WAVING if is_waving else read_arms(body, low_head)
        message = Person(
            track_id=track.track_id,
            person_id=track.person_id,
            id_score=track.id_score,
            head=_to_point(body.head),
            keypoints=[
                Keypoint3D() if np.isnan(point[2])  # score 0: not seen
                else Keypoint3D(position=_to_point(point), score=float(confidence))
                for point, confidence in zip(body.points, pose.confidence)],
            posture=_POSTURES[posture],
            gesture=_GESTURES[gesture])
        message.pose.header.frame_id = self._param('map_frame')
        message.pose.header.stamp = stamp.to_msg()
        message.pose.pose.position = _to_point(body.torso)
        return message

    # Action ------------------------------------------------------------------

    def _execute(self, goal_handle: ServerGoalHandle) -> PerceivePeople.Result:
        goal = goal_handle.request
        result = PerceivePeople.Result(code=PerceivePeople.Result.UNAVAILABLE)
        modes = {
            PerceivePeople.Goal.FIND: partial(self._find, goal, result),
            PerceivePeople.Goal.REGISTER: partial(self._register, goal, result, []),
            PerceivePeople.Goal.MATCH: partial(self._match, goal, result),
            PerceivePeople.Goal.DESCRIBE: partial(self._describe, goal, result, []),
        }
        if goal.mode not in modes:
            self.get_logger().error(f'mode {goal.mode} is not supported yet')
            goal_handle.abort()
            return result

        is_done = self._look_until(modes[goal.mode], goal_handle, result)
        if not is_done and goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif not is_done and self._server.should_stop(goal_handle):
            result.code = PerceivePeople.Result.UNAVAILABLE
            goal_handle.abort()
        elif result.code == PerceivePeople.Result.UNAVAILABLE:
            goal_handle.abort()
        else:
            self.get_logger().info(
                f'found {[_label(person) for person in result.people]}, code {result.code}')
            goal_handle.succeed()  # also when nobody is there: an answer, not a failure
        return result

    def _look_until(self, is_answered: Callable[[Sighting], bool],
                    goal_handle: ServerGoalHandle, result: PerceivePeople.Result) -> bool:
        """Show each new sighting to ``is_answered``; False if the goal ends before."""
        clock = self._source.get_clock()
        last_stamp = clock.now()  # only what is seen from now on
        deadline = last_stamp.nanoseconds * 1e-9 + (
            goal_handle.request.timeout_s or self._param('default_timeout_s'))
        has_looked = False
        while (not self._server.should_stop(goal_handle)
               and clock.now().nanoseconds * 1e-9 < deadline):
            sighting = self._wait_sighting(last_stamp)
            if sighting is None:
                continue
            last_stamp = sighting.frame.stamp
            if not has_looked:
                result.code = PerceivePeople.Result.NOT_FOUND
                has_looked = True
            if is_answered(sighting):
                return True
        if not has_looked and not self._server.should_stop(goal_handle):
            self.get_logger().error('no image or no camera pose: is the camera running?')
        return False

    def _wait_sighting(self, after: Time) -> Sighting | None:
        """Return the newest sighting if it is later than ``after``, waiting a moment."""
        def is_ready() -> bool:
            return self._newest is not None and self._newest.frame.stamp > after

        with self._seen:
            return self._newest if self._seen.wait_for(is_ready, _POLL_S) else None

    # Each mode looks at one sighting, writes what it learns in the result and
    # tells whether that is the answer.

    def _find(self, goal: PerceivePeople.Goal, result: PerceivePeople.Result,
              sighting: Sighting) -> bool:
        found = [person for person in sighting.people if _is_wanted(person.message, goal)]
        if found:
            self._answer(result, sighting, found, goal.want_attributes)
        return bool(found)

    def _register(self, goal: PerceivePeople.Goal, result: PerceivePeople.Result,
                  photos: list[tuple[float, np.ndarray]], sighting: Sighting) -> bool:
        """
        Average the face of one person over the sharp ones of a few images.

        ``photos`` has the sharpness and the embedding of those seen so far.
        """
        person = _target(sighting, goal)
        if person is None:
            return False
        goal.track_id = person.track.track_id  # the same person in the next images
        photo = self._photograph(sighting, [person]).get(person)
        if photo is None:
            if not photos:
                result.code = PerceivePeople.Result.NO_FACE
            return False
        photos.append(photo)
        sharpest = max(sharp for sharp, _ in photos)
        mean = np.mean([embedding for sharp, embedding in photos
                        if sharp >= _MIN_SHARPNESS * sharpest], axis=0)
        result.face_embedding = (mean / np.linalg.norm(mean)).tolist()
        self._answer(result, sighting, [person], goal.want_attributes)
        return len(photos) >= self._param('register_samples')

    def _match(self, goal: PerceivePeople.Goal, result: PerceivePeople.Result,
               sighting: Sighting) -> bool:
        """Ask the knowledge base whose faces these are, and name their tracks."""
        photos = self._photograph(sighting, sighting.people)
        if sighting.people:
            result.code = (PerceivePeople.Result.NOT_FOUND if photos
                           else PerceivePeople.Result.NO_FACE)
        matches = []
        for person, (_, embedding) in photos.items():
            match = self._ask_who(embedding)
            if match is None:
                result.code = PerceivePeople.Result.UNAVAILABLE
                return True
            if match.code == MatchPerson.Response.OK:
                matches.append((match.score, match.person_id, person))
        recognized = _give_names(sighting, matches)
        found = [person for person in recognized if goal.who in ('', person.message.person_id)]
        if found:
            self._answer(result, sighting, found, goal.want_attributes)
        return bool(found)

    def _describe(self, goal: PerceivePeople.Goal, result: PerceivePeople.Result,
                  looks: list[dict[str, str]], sighting: Sighting) -> bool:
        """
        Say what one person wears, with the colors that most of a few images agree on.

        ``looks`` has the clothes of each image so far. A wrong color is worse
        than none, so what is not clear is left out.
        """
        person = _target(sighting, goal)
        if person is None:
            return False
        goal.track_id = person.track.track_id  # the same person in the next images
        looks.append(_clothes(sighting.frame.color, person.pose))
        if len(looks) < self._param('describe_samples'):
            return False
        result.description = _in_words(looks)
        if result.description:
            self._answer(result, sighting, [person], goal.want_attributes)
        return True

    def _photograph(self, sighting: Sighting, people: Sequence[SeenPerson],
                    ) -> dict[SeenPerson, tuple[float, np.ndarray]]:
        """Return the sharpness and the embedding of each visible face."""
        image = sighting.frame.color
        faces = self._recognizer.find_faces(image)
        photos = {}
        for person in people:
            face = _face_of(person.pose, faces)
            if face is not None:
                photos[person] = (sharpness(image, face), self._recognizer.embed(image, face))
        return photos

    def _ask_who(self, embedding: np.ndarray) -> MatchPerson.Response | None:
        """Return the answer of the knowledge base, or None if it does not answer."""
        if self._match_client.wait_for_service(timeout_sec=_SERVICE_TIMEOUT_S):
            has_answer = threading.Event()
            future = self._match_client.call_async(
                MatchPerson.Request(face_embedding=embedding.tolist()))
            future.add_done_callback(lambda _: has_answer.set())
            if has_answer.wait(_SERVICE_TIMEOUT_S):
                return future.result()
        self.get_logger().error('the knowledge base does not answer: is it running?')
        return None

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
            Mark(f'{_label(person.message)} {person.pose.score:.0%}', person.pose.box,
                 person is found[0])
            for person in sighting.people])

    # Parameters --------------------------------------------------------------

    def _param(self, name: str):
        return self.get_parameter(name).value


def _is_wanted(person: Person, goal: PerceivePeople.Goal) -> bool:
    """Tell whether a person is the one of the goal; an empty goal wants anyone."""
    return (goal.track_id in (0, person.track_id)
            and goal.who in ('', person.person_id))


def _target(sighting: Sighting, goal: PerceivePeople.Goal) -> SeenPerson | None:
    """Return the person with the number of the goal; without a number, the closest one."""
    return next((person for person in sighting.people
                 if goal.track_id in (0, person.track.track_id)), None)


def _face_of(pose: BodyPose, faces: Sequence[Face]) -> Face | None:
    """Return the smallest face around the nose, or None if the nose is hidden."""
    if pose.confidence[Keypoint.NOSE] < _MIN_NOSE_CONFIDENCE:
        return None
    x, y = pose.pixels[Keypoint.NOSE]
    around = [face for face in faces
              if face.box[0] <= x <= face.box[2] and face.box[1] <= y <= face.box[3]]
    return min(around, key=lambda face: face.box[2] - face.box[0], default=None)


def _give_names(sighting: Sighting,
                matches: Sequence[tuple[float, str, SeenPerson]]) -> list[SeenPerson]:
    """
    Write in the tracks who each person is; return the recognized ones, closest first.

    ``matches`` has a score, a name and a person. Two people cannot be the same
    one: the best score wins, and whoever had that name before loses it.
    """
    best: dict[str, tuple[float, SeenPerson]] = {}
    for score, name, person in matches:
        if name not in best or score > best[name][0]:
            best[name] = (score, person)
    for person in sighting.people:
        if person.track.person_id in best:
            person.track.person_id, person.track.id_score = '', 0.0
    for name, (score, person) in best.items():
        person.track.person_id, person.track.id_score = name, score
    for person in sighting.people:
        person.message.person_id = person.track.person_id
        person.message.id_score = person.track.id_score
    recognized = {person for _, person in best.values()}
    return [person for person in sighting.people if person in recognized]


def _label(person: Person) -> str:
    return person.person_id or f'person {person.track_id}'


def _in_words(looks: Sequence[Mapping[str, str]]) -> str:
    """Return the clothes that most looks agree on: 'a red shirt and blue trousers'."""
    votes = Counter(garment for look in looks for garment in look.items())
    phrases = {'shirt': 'a {} shirt', 'trousers': '{} trousers'}
    return ' and '.join(
        phrase.format(color) for name, phrase in phrases.items()
        for (garment, color), count in votes.items()
        if garment == name and count > len(looks) / 2)


def _clothes(image: np.ndarray, pose: BodyPose) -> dict[str, str]:
    """Return the color of each garment that is visible."""
    colors = {'shirt': _shirt_color(image, pose), 'trousers': _trousers_color(image, pose)}
    return {garment: color for garment, color in colors.items() if color is not None}


def _trousers_color(image: np.ndarray, pose: BodyPose) -> str | None:
    """Return the color along the thighs, if they are in sight."""
    hips, knees = _HIPS, [Keypoint.LEFT_KNEE, Keypoint.RIGHT_KNEE]
    if not _is_in_sight(image, pose, hips, knees):
        return None
    pixels = pose.pixels.round().astype(int)
    width = max(int(np.linalg.norm(np.subtract(*pose.pixels[hips])) / 2), 1)
    mask = np.zeros(image.shape[:2], np.uint8)
    for hip, knee in zip(hips, knees):
        cv2.line(mask, pixels[hip].tolist(), pixels[knee].tolist(), 1, width)
    return _color_in(image, mask)


def _shirt_color(image: np.ndarray, pose: BodyPose) -> str | None:
    """Return the color between the shoulders and the hips, if they are in sight."""
    shoulders = [Keypoint.LEFT_SHOULDER, Keypoint.RIGHT_SHOULDER]
    if not _is_in_sight(image, pose, shoulders, _HIPS):
        return None
    mask = np.zeros(image.shape[:2], np.uint8)
    corners = pose.pixels[[*shoulders, *reversed(_HIPS)]]
    cv2.fillConvexPoly(mask, corners.round().astype(np.int32), 1)
    return _color_in(image, mask)


def _is_in_sight(image: np.ndarray, pose: BodyPose, top: list[Keypoint],
                 bottom: list[Keypoint]) -> bool:
    """
    Tell whether enough of the garment between two pairs of points is visible.

    Somebody close does not fit in the image: the model puts what is outside on
    the edge, or beyond, with a low confidence. One of the pairs is enough then.
    """
    height, width = image.shape[:2]
    margin = height * _EDGE
    x, y = pose.pixels.T
    is_clear = pose.confidence >= 0.5
    is_cut = (x < margin) | (x > width - margin) | (y < margin) | (y > height - margin)
    if not ((is_clear | is_cut)[top + bottom].all()
            and (is_clear[top].all() or is_clear[bottom].all())):
        return False
    inside = pose.pixels.clip(0, [width, height])
    length = np.linalg.norm(inside[top].mean(axis=0) - inside[bottom].mean(axis=0))
    return length > np.linalg.norm(np.subtract(*pose.pixels[top])) / 3


def _color_in(image: np.ndarray, mask: np.ndarray) -> str | None:
    pixels = image[mask.astype(bool)]
    return dominant_color(pixels, light_gains(image)) if len(pixels) else None


def _to_point(position: np.ndarray) -> Point:
    x, y, z = map(float, position)
    return Point(x=x, y=y, z=z)
