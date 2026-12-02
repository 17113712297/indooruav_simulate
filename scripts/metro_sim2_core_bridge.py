#!/usr/bin/env python3
"""Connect the metro Core mission to ControllerSimulate and SITL feedback."""

from copy import deepcopy
import json
import math
from pathlib import Path
import queue
import threading
import time

import yaml

import rospkg
import rospy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from indooruav_avoidance.msg import RouteProgress
from indooruav_localize.srv import SlamRelocCheck
from indooruav_msgs.srv import GimbalAngle, GimbalAngleResponse
from mavros_msgs.msg import ExtendedState, State
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String, UInt32
from std_srvs.srv import Empty, EmptyResponse
from tf2_msgs.msg import TFMessage


MAVROS = "/solo_0/mavros"
CONTROLLER = "/indooruav_controller/controller_simulate"
TRACKER = "/indooruav_controller/waypoint_tracker"
CORE = "/indooruav_core/state_machine"
EVENT = "/indooruav_core/state_machine_event"
GROUND = ExtendedState.LANDED_STATE_ON_GROUND
OFFBOARD = State.MODE_PX4_OFFBOARD
AUTO_LAND = State.MODE_PX4_LAND
POSE_MAX_AGE_S = 0.5
FCU_MAX_AGE_S = 3.0
RECEIPT_MAX_AGE_S = 6.0
LAND_REQUEST_WINDOW_S = 20.0
LAND_CONFIRM_WARNING_S = 90.0


def valid_pose(pose):
    p, q = pose.position, pose.orientation
    return (all(math.isfinite(value) for value in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            and any((q.x, q.y, q.z, q.w)))


def normalize_sim_rotation(rotation):
    norm = math.hypot(rotation.x, rotation.y, rotation.z, rotation.w)
    if not math.isfinite(norm) or abs(norm - 1.0) > 1e-4:
        return False
    rotation.x /= norm
    rotation.y /= norm
    rotation.z /= norm
    rotation.w /= norm
    return True


def route_stops(path):
    with open(path, encoding="utf-8") as route:
        points = yaml.safe_load(route)["waypoints"]
    if not isinstance(points, list):
        raise ValueError("waypoints must be a sequence")
    stops = []
    for point in points:
        coordinates = tuple(float(point[key]) for key in ("x", "y", "z", "yaw_deg"))
        if not all(math.isfinite(value) for value in coordinates):
            raise ValueError("route coordinates and yaw must be finite")
        if point.get("stop") is True:
            stops.append(coordinates[:3])
    if not stops:
        raise ValueError("route requires at least one stop")
    return stops


def validate_staged_route(source):
    points = source["waypoints"]
    start, end = [], []
    for index, point in enumerate(points):
        transition = point.get("transition", "void")
        if transition in ("start", "enter_roof_cruise"):
            start.append(index)
        elif transition in ("end", "exit_roof_cruise"):
            end.append(index)
        elif transition not in ("void", "none"):
            raise RuntimeError("航线包含无法识别的分界标记")
    if len(start) != 1 or len(end) != 1 or not start[0] < end[0]:
        raise RuntimeError("启用只悬停需要按顺序设置一个爬升结束分界和一个车顶巡航结束分界")
    if points[0].get("stop") is not True or points[-1].get("stop") is not True:
        raise RuntimeError("启用只悬停的航线须从停留点开始并在停留点结束")
    positions = [tuple(float(point[axis]) for axis in ("x", "y", "z")) for point in points]
    for first, last in zip((0, start[0], end[0]), (start[0], end[0], len(points) - 1)):
        if not any(point != positions[first] for point in positions[first + 1:last + 1]):
            raise RuntimeError("分界前、中间和分界后各需要一段不同位置的航线")


class MetroCoreBridge:
    def __init__(self):
        self.lock = threading.Lock()
        self.samples = {}
        self.phase = None
        route = Path(rospy.get_param("~waypoints", "waypoints/fangz1.yaml"))
        if not route.is_absolute():
            route = Path(rospkg.RosPack().get_path("indooruav_waypoint")) / route
        stops = route_stops(route)
        self.forward_pause = rospy.get_param("~forward_pause", False)
        if self.forward_pause:
            validate_staged_route(yaml.safe_load(route.read_text(encoding="utf-8")))
        self.first_stop, self.last_stop = stops[0], stops[-1]
        self.stop_count = len(stops)
        self.takeoff_altitude = rospy.get_param("~takeoff_altitude", self.first_stop[2])
        self.landing_stop = self.last_stop
        self.preflight_approved = False
        self.photo_stops = None
        self.jobs = queue.Queue()
        self.pending = set()
        self.subscribers = [
            rospy.Subscriber(CORE + "/state", String, self._on_phase, queue_size=5),
            rospy.Subscriber(MAVROS + "/state", State, self._record, "state", queue_size=1),
            rospy.Subscriber(MAVROS + "/extended_state", ExtendedState, self._record, "extended", queue_size=1),
            rospy.Subscriber(MAVROS + "/local_position/pose", PoseStamped, self._record, "local", queue_size=1),
            rospy.Subscriber("/Odometry_global", Odometry, self._record, "map", queue_size=1),
            rospy.Subscriber(TRACKER + "/status", String, self._record, "tracker", queue_size=1),
            rospy.Subscriber("/Odometry_waypointsid", UInt32, self._on_stop, queue_size=10),
        ]
        if self.forward_pause:
            self.forward_tf = rospy.Publisher("/metro_sim2/avoidance/tf", TFMessage, queue_size=20)
            self.forward_route = rospy.Publisher("/metro_sim2/avoidance/route_progress", RouteProgress, queue_size=4)
            self.subscribers.extend((
                rospy.Subscriber("/tf", TFMessage, self._relay_forward_tf, queue_size=20, tcp_nodelay=True),
                rospy.Subscriber(TRACKER + "/route_progress", RouteProgress, self._relay_forward_route,
                                 queue_size=4, tcp_nodelay=True),
            ))
        self.services = [
            rospy.Service("~action/check", Empty, self._enqueue("CheckBeforeTakeOff", self._check)),
            rospy.Service("~action/takeoff", Empty, self._enqueue("TakeOff", self._takeoff)),
            rospy.Service("~action/land", Empty, self._enqueue("Land", self._land)),
            rospy.Service("~action/gimbal_angle", GimbalAngle, self._gimbal),
        ]
        for name in ("await", "charge", "data_collection", "post_land_workflow", "light_open",
                     "light_close", "video_start", "video_stop", "camera_mode_video", "camera_mode_photo"):
            self.services.append(rospy.Service("~action/" + name, Empty, self._simulate(name)))

    def _relay_forward_tf(self, message):
        if (message._connection_header or {}).get("callerid") != "/localizer_node":
            return
        transforms = []
        for transform in message.transforms:
            if transform.header.frame_id != "map" and transform.child_frame_id != "body":
                continue
            copy = deepcopy(transform)
            if normalize_sim_rotation(copy.transform.rotation):
                transforms.append(copy)
        if transforms:
            self.forward_tf.publish(TFMessage(transforms))

    def _relay_forward_route(self, message):
        if (message._connection_header or {}).get("callerid") != "/waypoint_tracker_node":
            return
        route = deepcopy(message)
        rotations = [route.odometry.pose.pose.orientation]
        rotations.extend(waypoint.pose.orientation for waypoint in route.effective_path.poses)
        if all(normalize_sim_rotation(rotation) for rotation in rotations):
            self.forward_route.publish(route)

    def _on_phase(self, message):
        with self.lock:
            if message.data == "Land" and self.phase != "Land":
                self.landing_stop = self.first_stop if self.phase == "Return" else self.last_stop
            self.phase = message.data

    def _phase(self):
        with self.lock:
            return self.phase

    def _record(self, message, key):
        with self.lock:
            self.samples[key] = (message, time.monotonic())

    def _fresh(self, key, age_limit, after=None):
        with self.lock:
            sample = self.samples.get(key)
        if sample is None:
            return None
        message, receipt = sample
        if time.monotonic() - receipt > RECEIPT_MAX_AGE_S:
            return None
        if age_limit is not None:
            stamp = message.header.stamp
            age = (rospy.Time.now() - stamp).to_sec()
            if stamp.is_zero() or not -0.05 <= age <= age_limit:
                return None
            if after is not None and (receipt <= after[0] or stamp <= after[1]):
                return None
        return message

    def _map_position(self):
        odom = self._fresh("map", POSE_MAX_AGE_S)
        local = self._fresh("local", POSE_MAX_AGE_S)
        if (odom is None or odom.header.frame_id != "map" or not valid_pose(odom.pose.pose)
                or local is None or not valid_pose(local.pose)):
            return None
        return odom.pose.pose.position

    def _grounded(self, after=None):
        state = self._fresh("state", FCU_MAX_AGE_S, after)
        extended = self._fresh("extended", FCU_MAX_AGE_S, after)
        return (state is not None and state.connected and not state.armed
                and extended is not None and extended.landed_state == GROUND)

    def _ground_start_error(self):
        state = self._fresh("state", FCU_MAX_AGE_S)
        if state is None or not state.mode or state.mode == OFFBOARD or not self._grounded():
            return "PX4 must be connected, disarmed and ON_GROUND with fresh feedback outside OFFBOARD"
        p = self._map_position()
        if p is None or math.hypot(p.x - self.first_stop[0], p.y - self.first_stop[1]) > 0.6 or abs(p.z) > 0.35:
            return "fresh map and PX4 poses required below the first route stop"
        return None

    def _tracker_ready(self):
        status = self._fresh("tracker", None)
        try:
            report = json.loads(status.data) if status is not None else {}
        except ValueError:
            return False
        return (isinstance(report, dict) and report.get("state") == "IDLE"
                and report.get("stop_total") == self.stop_count)

    @staticmethod
    def _call(name, service_type=Empty, **request):
        rospy.wait_for_service(name, timeout=1.0)
        return rospy.ServiceProxy(name, service_type)(**request)

    def _notify(self, name):
        try:
            self._call(EVENT + "/" + name)
        except (rospy.ROSException, rospy.ServiceException) as error:
            rospy.logwarn("[MetroCore] %s event delivery failed: %s", name, error)
            return False
        rospy.loginfo("[MetroCore] Delivered Core event %s.", name)
        return True

    def _enqueue(self, phase, work):
        def accept(_request):
            # Core calls Empty actions synchronously. A worker invokes its event servers after this returns.
            with self.lock:
                if phase not in self.pending:
                    self.pending.add(phase)
                    self.jobs.put((phase, work))
            return EmptyResponse()
        return accept

    def run(self):
        rospy.loginfo("[MetroCore] Bridge ready. Waiting for Core's explicit takeoff command.")
        while not rospy.is_shutdown():
            try:
                phase, work = self.jobs.get(timeout=0.2)
            except queue.Empty:
                continue
            deadline = time.monotonic() + 5.0
            while (not rospy.is_shutdown() and self._phase() != phase
                   and time.monotonic() < deadline):
                time.sleep(0.05)
            with self.lock:
                self.pending.discard(phase)
            if not rospy.is_shutdown() and self._phase() == phase:
                work()
            elif not rospy.is_shutdown():
                rospy.logerr("[MetroCore] Action skipped. Core did not publish %s.", phase)

    def _check(self):
        self.preflight_approved = False
        with self.lock:
            self.photo_stops = None
        error = self._preflight_error()
        event = "check_failed" if error else "check_passed"
        if error:
            rospy.logwarn("[MetroCore] Preflight rejected: %s. Correct the cause before another Core start.", error)
        else:
            self.preflight_approved = True
            rospy.loginfo("[MetroCore] Preflight passed: localization, route start, tracker and PX4 ground feedback.")
        for _ in range(3):
            if rospy.is_shutdown() or self._phase() != "CheckBeforeTakeOff":
                break
            if self._notify(event):
                return
            time.sleep(0.4)
        self.preflight_approved = False
        rospy.logerr("[MetroCore] Preflight result delivery was not confirmed.")

    def _preflight_error(self):
        if not rospy.get_param("/use_sim_time", False):
            return "Gazebo simulation clock required"
        if rospy.get_param(MAVROS + "/setpoint_velocity/mav_frame", "") != "LOCAL_NED":
            return "MAVROS velocity frame must be LOCAL_NED"
        try:
            if self.forward_pause:
                rospy.wait_for_message("/indooruav/avoidance/forward_pause/status", DiagnosticArray, timeout=1.5)
                scan = rospy.wait_for_message("/indooruav/avoidance/raw_livox_cloud", PointCloud2, timeout=1.5)
                age = (rospy.Time.now() - scan.header.stamp).to_sec()
                if scan.header.frame_id != "livox" or scan.width == 0 or not 0 <= age <= 0.5:
                    return "等待新鲜的仿真避障点云"
            response = self._call("/slam_reloc_check", SlamRelocCheck, code=True)
            if not response.status:
                return "/slam_reloc_check returned status=false"
            for service in (CONTROLLER + "/takeoff", CONTROLLER + "/hover", CONTROLLER + "/land",
                            TRACKER + "/start", MAVROS + "/cmd/arming", MAVROS + "/set_mode"):
                rospy.wait_for_service(service, timeout=1.0)
        except (rospy.ROSException, rospy.ServiceException) as error:
            return str(error)
        if not self._tracker_ready():
            return f"waypoint tracker must publish IDLE with {self.stop_count} route stops loaded"
        return self._ground_start_error()

    def _takeoff(self):
        approved = self.preflight_approved
        self.preflight_approved = False
        error = self._ground_start_error() if approved else "no accepted preflight"
        try:
            if error:
                raise rospy.ServiceException(error)
            begin = (time.monotonic(), rospy.Time.now())
            self._call(CONTROLLER + "/takeoff")
        except (rospy.ROSException, rospy.ServiceException) as error:
            rospy.logerr("[MetroCore] Takeoff failed: %s. Core stays in TakeOff. Check PX4 before restarting.", error)
            return

        deadline = time.monotonic() + 3.0
        attempts = 0
        while not rospy.is_shutdown() and self._phase() == "TakeOff" and time.monotonic() < deadline:
            state = self._fresh("state", FCU_MAX_AGE_S, begin)
            p = self._map_position()
            if (state is not None and state.connected and state.armed and state.mode == OFFBOARD
                    and p is not None and abs(p.z - self.takeoff_altitude) <= 0.2 and self._tracker_ready()):
                if attempts == 0:
                    rospy.loginfo("[MetroCore] Takeoff confirmed: PX4 armed in OFFBOARD, map z=%.2f m.", p.z)
                    with self.lock:
                        self.photo_stops = []
                attempts += 1
                if self._notify("takeoff_complete"):
                    return
                if attempts == 3:
                    break
                time.sleep(0.4)
            else:
                time.sleep(0.1)
        if not rospy.is_shutdown() and self._phase() == "TakeOff":
            rospy.logerr("[MetroCore] Takeoff completion withheld. Core stays in TakeOff. Check PX4 and tracker.")

    def _land(self):
        begin = (time.monotonic(), rospy.Time.now())
        next_request = begin[0]
        attempts = 0
        released = False
        touchdown_logged = False
        requests_exhausted = False
        warned = False
        rospy.loginfo("[MetroCore] Waiting for PX4 landing and disarm feedback.")
        while not rospy.is_shutdown() and self._phase() == "Land":
            if self._grounded(begin):
                released = True
                if not touchdown_logged:
                    with self.lock:
                        stops = self.photo_stops
                        self.photo_stops = None
                    rospy.loginfo("[MetroCore] Touchdown confirmed by fresh MAVROS ON_GROUND and armed=false.")
                    if stops == list(range(1, self.stop_count + 1)):
                        rospy.loginfo("[MetroCore] Simulated photo requests recorded at stops %s.", stops)
                    else:
                        rospy.logwarn("[MetroCore] Expected %d ordered simulated photo requests. Recorded %s.", self.stop_count, stops)
                    touchdown_logged = True
                if self._notify("land_complete"):
                    return
                time.sleep(1.0)
                continue

            now = time.monotonic()
            state = self._fresh("state", FCU_MAX_AGE_S)
            if (not released and state is not None and state.connected and state.armed
                    and state.mode and state.mode != OFFBOARD):
                released = True
                rospy.loginfo("[MetroCore] PX4 left OFFBOARD in %s. Monitoring touchdown.", state.mode)
            if not released and attempts < 3 and next_request <= now <= begin[0] + LAND_REQUEST_WINDOW_S:
                if self._ready_to_land():
                    attempts += 1
                    next_request = now + 3.0
                    try:
                        self._call(CONTROLLER + "/hover")
                        if self._ready_to_land():
                            self._call(CONTROLLER + "/land")
                            rospy.loginfo("[MetroCore] AUTO.LAND requested via ControllerSimulate (attempt %d).", attempts)
                    except (rospy.ROSException, rospy.ServiceException) as error:
                        rospy.logwarn("[MetroCore] Landing request %d failed: %s", attempts, error)
            if (not released and not requests_exhausted
                    and (now > begin[0] + LAND_REQUEST_WINDOW_S or (attempts == 3 and now >= next_request))):
                rospy.logerr("[MetroCore] Automatic landing was not confirmed. Check PX4 in QGC. Monitoring continues.")
                requests_exhausted = True
            if not warned and now > begin[0] + LAND_CONFIRM_WARNING_S:
                rospy.logerr("[MetroCore] Touchdown still unconfirmed. Core stays in Land. Check PX4; monitoring continues.")
                warned = True
            time.sleep(0.1)

    def _ready_to_land(self):
        state = self._fresh("state", FCU_MAX_AGE_S)
        p = self._map_position()
        x, y, z = self.landing_stop
        return (state is not None and state.connected and state.armed and state.mode == OFFBOARD
                and p is not None and math.hypot(p.x - x, p.y - y) <= 0.3 and abs(p.z - z) <= 0.25)

    def _on_stop(self, message):
        with self.lock:
            if (self.photo_stops is None or not 1 <= message.data <= self.stop_count
                    or message.data in self.photo_stops):
                return
            self.photo_stops.append(message.data)
        rospy.loginfo("[MetroCore] Simulated photo request at stop %d. No image was generated.", message.data)

    @staticmethod
    def _simulate(name):
        def reply(_request):
            rospy.loginfo("[MetroCore] Simulated action acknowledged: %s", name)
            return EmptyResponse()
        return reply

    @staticmethod
    def _gimbal(request):
        rospy.loginfo("[MetroCore] Simulated gimbal request: mode=%d pitch=%.1f roll=%.1f yaw=%.1f duration=%.1f",
                      request.mode, request.pitch, request.roll, request.yaw, request.duration)
        return GimbalAngleResponse()


if __name__ == "__main__":
    rospy.init_node("metro_sim2_core_bridge")
    MetroCoreBridge().run()
