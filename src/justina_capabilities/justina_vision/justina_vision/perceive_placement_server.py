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

"""PerceivePlacement Skill: finds where an object fits, or a seat that nobody uses."""

from collections.abc import Sequence
from dataclasses import dataclass, replace
import math

from geometry_msgs.msg import PoseStamped
from justina_interfaces.action import PerceivePlacement
from justina_interfaces.msg import Arm
from justina_skill_utils import GoalPolicy, LifecycleGatedActionServer
from justina_vision.detector import Segment
from justina_vision.free_space import Cloud, find_surfaces, FreeArea, Plane, Spot, to_cloud
from justina_vision.lifter3d import Box3D, lift
from justina_vision.result_view import Mark, ResultView
from justina_vision.rgbd_source import Intrinsics, RgbdFrame, RgbdSource
from justina_vision.shared_detector import SharedDetector
import numpy as np
from rclpy.action.server import ServerGoalHandle
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn

FLOOR = 'floor_here'
_FLOOR_HEIGHTS = (-0.1, 0.1)
_SAME_SURFACE = 0.10  # metres between the height of a surface in the arena and the one seen
_REACH_HEIGHT = 1.5  # metres free over a place on the floor, not to choose one under a table
_SHOULDER = 0.2  # metres from the middle of the robot to each arm
_ON_SURFACE = 0.05  # metres that the bottom of an object may seem to sink in its surface
_CENTERED = 1.0  # metres of room: more than any container has, so its middle is the best place
_MAX_HIDDEN = 0.3  # and to float over it, if something hides its lower part


@dataclass(frozen=True, slots=True)
class Item:
    """What has to fit: its width and depth as a circle, whatever way it turns, and its height."""

    radius: float
    height: float


# A free seat has room for a small box, nothing over it and a back or an arm
# beside it, which a low table does not have.
_SEAT = Item(radius=0.14, height=0.5)
_BACK = {'height': 0.3, 'reach': 0.45}


class PerceivePlacementServer(LifecycleNode):
    """Lifecycle node that serves PerceivePlacement; one goal at a time."""

    def __init__(self, source: RgbdSource, detector: SharedDetector,
                 view: ResultView, **kwargs) -> None:
        super().__init__('perceive_placement', **kwargs)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('frame_timeout_s', 2.0)
        self.declare_parameter('attempts', 3)
        self.declare_parameter('margin_m', 0.02)
        self.declare_parameter('max_candidates', 5)
        self.declare_parameter('default_footprint_m', [0.08, 0.08, 0.20])
        self.declare_parameter('hand_room_m', 0.10)
        self.declare_parameter('surface_heights_m', [0.15, 1.8])
        self.declare_parameter('rim_heights_m', [0.2, 0.9])
        self.declare_parameter('over_rim_m', 0.20)
        self.declare_parameter('seat_heights_m', [0.25, 0.6])
        self.declare_parameter('seat_spacing_m', 0.5)
        self.declare_parameter('max_range_m', 4.0)
        self._source = source
        self._detector = detector
        self._view = view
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
            self, PerceivePlacement, 'perceive_placement', self._execute,
            GoalPolicy.REJECT_IF_BUSY)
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

    def _execute(self, goal_handle: ServerGoalHandle) -> PerceivePlacement.Result:
        goal = goal_handle.request
        result = PerceivePlacement.Result(code=PerceivePlacement.Result.UNAVAILABLE)
        if goal.mode not in (goal.FREE_SPACE, goal.NEXT_TO_CATEGORY, goal.FREE_SEAT,
                             goal.INTO_CONTAINER):
            self.get_logger().error(f'mode {goal.mode} is not supported yet')
            goal_handle.abort()
            return result
        if goal.location_id not in ('', FLOOR):
            self.get_logger().info(f'{goal.location_id} is taken as the surface the camera sees',
                                   once=True)

        last_stamp = self._source.get_clock().now()  # the camera may have been moving until now
        for _ in range(self._param('attempts')):
            frame = self._source.wait_frame(last_stamp, self._param('frame_timeout_s'),
                                            lambda: self._server.should_stop(goal_handle))
            if self._server.should_stop(goal_handle):
                break
            pose = frame and self._source.camera_pose(frame, self._param('map_frame'))
            if pose is None:
                self.get_logger().error('no image or no camera pose: is the camera running?')
                goal_handle.abort()
                return result
            last_stamp = frame.stamp
            self._look(goal, frame, pose, result)
            if result.code == PerceivePlacement.Result.OK:
                break
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif self._server.should_stop(goal_handle):
            result.code = PerceivePlacement.Result.UNAVAILABLE
            goal_handle.abort()
        else:
            self.get_logger().info(f'{len(result.candidates)} places, code {result.code}')
            goal_handle.succeed()  # no space is an answer, not a failure
        return result

    def _look(self, goal: PerceivePlacement.Goal, frame: RgbdFrame,
              map_from_camera: np.ndarray, result: PerceivePlacement.Result) -> None:
        """Write in the result what one image shows."""
        segments = self._detector.detect(frame.color)
        objects = np.zeros(frame.depth.shape, bool)
        for segment in segments:
            objects |= segment.mask
        cloud = to_cloud(frame.depth, frame.intrinsics, map_from_camera, objects,
                         self._param('max_range_m'))
        camera = map_from_camera[:2, 3]

        if goal.mode == goal.FREE_SEAT:
            item = _SEAT
            planes = find_surfaces(cloud, *self._param('seat_heights_m'))
            spots = self._free_seats(cloud, planes, camera)
        elif goal.mode == goal.INTO_CONTAINER:
            item = self._item(goal)
            planes = find_surfaces(cloud, *self._heights(goal, 'rim_heights_m'))
            spots = self._into_container(cloud, planes, item, camera)
        else:
            item = self._item(goal)
            heights = self._heights(goal, 'surface_heights_m')
            if goal.location_id == FLOOR:
                heights = _FLOOR_HEIGHTS
                item = replace(item, height=_REACH_HEIGHT)
            planes = find_surfaces(cloud, *heights)
            spots = []
            if goal.mode == goal.NEXT_TO_CATEGORY:
                neighbors = self._boxes(segments, goal.category, frame, map_from_camera)
                spots = self._beside(cloud, planes, item, neighbors)
                if not spots:
                    self.get_logger().warning(
                        f'no room beside {goal.category or "any category"}: anywhere will do')
            spots = spots or self._anywhere(
                cloud, planes, item, _in_front_of(goal.arm, map_from_camera))

        result.code = (PerceivePlacement.Result.OK if spots
                       else PerceivePlacement.Result.NO_SPACE if planes
                       else PerceivePlacement.Result.NO_SURFACE)
        result.candidates = [self._to_message(spot, camera, frame) for spot in spots]
        result.surface_height = spots[0].z if spots else 0.0
        marks = [Mark(f'{segment.class_id} {segment.score:.0%}', segment.box)
                 for segment in segments]
        if spots:
            marks.append(Mark('place', _outline(spots[0], item, frame.intrinsics, map_from_camera),
                              is_chosen=True))
        self._view.show(frame, marks)

    def _anywhere(self, cloud: Cloud, planes: Sequence[Plane], item: Item,
                  target: np.ndarray) -> list[Spot]:
        """Return the places of the surface with most room, close to ``target`` first."""
        areas = [FreeArea(cloud, plane, item.height) for plane in planes]
        if not areas:
            return []
        largest = max(areas, key=lambda area: area.room(item.radius))
        return largest.spots(item.radius, target, 2 * item.radius, self._param('max_candidates'),
                             comfort=self._param('hand_room_m'))

    def _into_container(self, cloud: Cloud, planes: Sequence[Plane], item: Item,
                        camera: np.ndarray) -> list[Spot]:
        """Return where to let go of the item for it to fall in, the middle first."""
        mouths = [FreeArea(cloud, plane, item.height, is_container=True).spots(
                      item.radius, camera, 2 * item.radius, self._param('max_candidates'),
                      comfort=_CENTERED) for plane in planes]
        # The walls inside look like a mouth at any height: the rim is the highest one.
        rim = max(filter(None, mouths), key=lambda spots: spots[0].z, default=[])
        return [replace(spot, z=spot.z + self._param('over_rim_m')) for spot in rim]

    def _beside(self, cloud: Cloud, planes: Sequence[Plane], item: Item,
                neighbors: Sequence[Box3D]) -> list[Spot]:
        """Return the places closest to any of the neighbors, each on its own surface."""
        spots = []
        for box in neighbors:
            x, y, z = box.center
            bottom = z - box.size[2] / 2
            below = [plane for plane in planes
                     if -_ON_SURFACE < bottom - plane.height(x, y) < _MAX_HIDDEN]
            if below:
                plane = max(below, key=lambda plane: plane.height(x, y))
                spots += FreeArea(cloud, plane, item.height).spots(
                    item.radius, (x, y), 2 * item.radius, self._param('max_candidates'))
        spots.sort(key=lambda spot: spot.cost)
        return spots[:self._param('max_candidates')]

    def _free_seats(self, cloud: Cloud, planes: Sequence[Plane],
                    camera: np.ndarray) -> list[Spot]:
        spots = []
        for plane in planes:
            area = FreeArea(cloud, plane, _SEAT.height)
            spots += [spot for spot in area.spots(
                          _SEAT.radius, camera, self._param('seat_spacing_m'),
                          self._param('max_candidates'))
                      if area.has_back(spot, **_BACK)]
        spots.sort(key=lambda spot: spot.cost)
        return spots[:self._param('max_candidates')]

    def _boxes(self, segments: Sequence[Segment], category: str, frame: RgbdFrame,
               map_from_camera: np.ndarray) -> list[Box3D]:
        """Return where the objects of a category are."""
        wanted = self._detector.match([category]) if category else set()
        boxes = (lift(segment.mask, frame.depth, frame.intrinsics, map_from_camera)
                 for segment in segments if segment.class_id in wanted)
        return [box for box in boxes if box is not None]

    def _heights(self, goal: PerceivePlacement.Goal, default: str) -> Sequence[float]:
        """Return between which heights to look: those of the goal, or a parameter."""
        if goal.height > 0.0:
            return (goal.height - _SAME_SURFACE, goal.height + _SAME_SURFACE)
        return self._param(default)

    def _item(self, goal: PerceivePlacement.Goal) -> Item:
        size = goal.footprint
        width, depth, height = (size.x, size.y, size.z)
        if min(width, depth, height) <= 0.0:
            width, depth, height = self._param('default_footprint_m')
        margin = self._param('margin_m')
        return Item(math.hypot(width, depth) / 2 + margin, height + margin)

    def _to_message(self, spot: Spot, camera: np.ndarray, frame: RgbdFrame) -> PoseStamped:
        """Return the pose of the base of the object, with x pointing away from the robot."""
        message = PoseStamped()
        message.header.frame_id = self._param('map_frame')
        message.header.stamp = frame.stamp.to_msg()
        position = message.pose.position
        position.x, position.y, position.z = spot.x, spot.y, spot.z
        yaw = math.atan2(spot.y - camera[1], spot.x - camera[0])
        message.pose.orientation.z = math.sin(yaw / 2)
        message.pose.orientation.w = math.cos(yaw / 2)
        return message

    # Parameters --------------------------------------------------------------

    def _param(self, name: str):
        return self.get_parameter(name).value


def _in_front_of(arm: Arm, map_from_camera: np.ndarray) -> np.ndarray:
    """Return where the shoulder of an arm is, seen from above; for any, the camera."""
    side = {Arm.LEFT: -_SHOULDER, Arm.RIGHT: _SHOULDER}.get(arm.value, 0.0)
    return map_from_camera[:2, 3] + side * map_from_camera[:2, 0]


def _outline(spot: Spot, item: Item, intrinsics: Intrinsics,
             map_from_camera: np.ndarray) -> tuple[float, float, float, float]:
    """Return the box that the item would fill in the image."""
    corners = np.array([(spot.x + x * item.radius, spot.y + y * item.radius, spot.z + z)
                        for x in (-1, 1) for y in (-1, 1) for z in (0.0, item.height)])
    x, y, z = ((corners - map_from_camera[:3, 3]) @ map_from_camera[:3, :3]).T
    z = np.maximum(z, 0.01)
    columns = intrinsics.fx * x / z + intrinsics.cx
    rows = intrinsics.fy * y / z + intrinsics.cy
    return (float(columns.min()), float(rows.min()), float(columns.max()), float(rows.max()))
