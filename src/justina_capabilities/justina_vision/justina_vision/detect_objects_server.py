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

"""DetectObjects Skill: finds the objects of the arena and places them in the map."""

from collections.abc import Iterable
import math

from diagnostic_msgs.msg import KeyValue
from justina_interfaces.action import DetectObjects
from justina_interfaces.msg import Detection
from justina_skill_utils import GoalPolicy, LifecycleGatedActionServer
from justina_vision.attributes import dominant_color, light_gains
from justina_vision.detector import Segment
from justina_vision.lifter3d import Box3D, lift
from justina_vision.result_view import Mark, ResultView
from justina_vision.rgbd_source import RgbdFrame, RgbdSource
from justina_vision.shared_detector import SharedDetector
from rclpy.action.server import ServerGoalHandle
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from vision_msgs.msg import ObjectHypothesisWithPose


class DetectObjectsServer(LifecycleNode):
    """Lifecycle node that serves DetectObjects; a new goal replaces the running one."""

    def __init__(self, source: RgbdSource, detector: SharedDetector,
                 view: ResultView, **kwargs) -> None:
        super().__init__('detect_objects', **kwargs)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('frame_timeout_s', 2.0)
        self.declare_parameter('once_attempts', 3)
        self._source = source
        self._view = view
        self._detector = detector
        self._server: LifecycleGatedActionServer | None = None
        self._holds_source = False
        self._holds_detector = False

    # Lifecycle ---------------------------------------------------------------

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        try:
            self._detector.acquire()
        except Exception as error:  # a missing model or library; anything goes
            self.get_logger().error(f'configure failed: {error!r}')
            return TransitionCallbackReturn.FAILURE
        self._holds_detector = True
        self._server = LifecycleGatedActionServer(
            self, DetectObjects, 'detect_objects', self._execute, GoalPolicy.PREEMPT)
        return super().on_configure(state)

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._source.acquire()
        self._holds_source = True
        self._server.set_active(True)
        return super().on_activate(state)

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        self._server.set_active(False)
        self._release_source()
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

    def _release_source(self) -> None:
        if self._holds_source:
            self._source.release()
            self._holds_source = False

    def _release(self) -> None:
        if self._server is not None:
            self._server.destroy()
        self._release_source()
        if self._holds_detector:
            self._detector.release()
        self._holds_detector = False
        self._server = None

    # Action ------------------------------------------------------------------

    def _execute(self, goal_handle: ServerGoalHandle) -> DetectObjects.Result:
        goal = goal_handle.request
        result = DetectObjects.Result(code=DetectObjects.Result.UNAVAILABLE)
        wanted = self._detector.match(goal.queries)
        if goal.location_id:
            self.get_logger().warning('location_id is not supported yet: looking everywhere')
        if not wanted:
            self.get_logger().error(f'the detector knows none of {list(goal.queries)}')
            goal_handle.abort()
            return result

        attempts = 0
        last_stamp = self._source.get_clock().now()  # the camera may have been moving until now
        while not self._server.should_stop(goal_handle):
            seen = None
            frame = self._source.wait_frame(last_stamp, self._param('frame_timeout_s'),
                                            lambda: self._server.should_stop(goal_handle))
            if frame is not None:
                last_stamp = frame.stamp
                seen = self._detect(frame, wanted, goal)
            if self._server.should_stop(goal_handle):
                break
            if seen is None:
                self.get_logger().error('no image or no camera pose: is the camera running?')
                goal_handle.abort()
                return result
            detections, marks = seen
            result.detections = detections
            result.code = (DetectObjects.Result.OK if detections
                           else DetectObjects.Result.NOT_FOUND)
            if goal.mode == DetectObjects.Goal.WATCH:
                goal_handle.publish_feedback(DetectObjects.Feedback(detections=detections))
                continue
            attempts += 1
            if detections or attempts >= self._param('once_attempts'):
                self._view.show(frame, marks)
                self.get_logger().info(
                    f'found {[detection.detection.results[0].hypothesis.class_id
                              for detection in detections]}')
                goal_handle.succeed()  # NOT_FOUND is an answer, not a failure
                return result
        return self._stop(goal_handle, result)

    def _stop(self, goal_handle: ServerGoalHandle,
              result: DetectObjects.Result) -> DetectObjects.Result:
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()  # how WATCH ends; keeps its last detections
        else:
            result.code = DetectObjects.Result.UNAVAILABLE
            goal_handle.abort()
        return result

    def _detect(self, frame: RgbdFrame, wanted: Iterable[str],
                goal: DetectObjects.Goal) -> tuple[list[Detection], list[Mark]] | None:
        """
        Return the wanted objects of a frame, best first; None without camera pose.

        The marks are everything the detector saw; the chosen one is the best
        of the wanted objects.
        """
        map_from_camera = self._source.camera_pose(frame, self._param('map_frame'))
        if map_from_camera is None:
            return None
        segments = self._detector.detect(frame.color)
        gains = light_gains(frame.color) if goal.want_attributes else None
        chosen: Segment | None = None
        detections = []
        for segment in segments:
            if segment.class_id not in wanted:
                continue
            box = lift(segment.mask, frame.depth, frame.intrinsics, map_from_camera)
            if box is None:
                self.get_logger().warning(f'{segment.class_id} has no depth: left out',
                                          throttle_duration_sec=5.0)
                continue
            detection = self._to_message(segment, box, frame)
            if goal.want_attributes:
                color = dominant_color(frame.color[segment.mask], gains)
                detection.attributes.append(KeyValue(key='color', value=color))
            detections.append(detection)
            chosen = chosen or segment
        marks = [Mark(f'{segment.class_id} {segment.score:.0%}', segment.box, segment is chosen)
                 for segment in segments]
        return detections[:goal.max_results or None], marks

    def _to_message(self, segment: Segment, box: Box3D, frame: RgbdFrame) -> Detection:
        message = Detection(category=self._detector.category(segment.class_id))
        message.detection.header.frame_id = self._param('map_frame')
        message.detection.header.stamp = frame.stamp.to_msg()

        pose = message.detection.bbox.center
        pose.position.x, pose.position.y, pose.position.z = box.center
        pose.orientation.z = math.sin(box.yaw / 2)
        pose.orientation.w = math.cos(box.yaw / 2)
        size = message.detection.bbox.size
        size.x, size.y, size.z = box.size

        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = segment.class_id
        hypothesis.hypothesis.score = segment.score
        hypothesis.pose.pose = pose
        message.detection.results = [hypothesis]

        left, top, right, bottom = segment.box
        message.box.center.position.x = (left + right) / 2
        message.box.center.position.y = (top + bottom) / 2
        message.box.size_x = right - left
        message.box.size_y = bottom - top
        return message

    # Parameters --------------------------------------------------------------

    def _param(self, name: str):
        return self.get_parameter(name).value
