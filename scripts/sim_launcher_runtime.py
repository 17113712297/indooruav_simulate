"""Process ownership, ROS feedback, and actions for the simulation launcher."""

import dataclasses
import fcntl
import hashlib
import ipaddress
import json
import logging
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from urllib.parse import urlsplit
import uuid
import xmlrpc.client

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Twist
from indooruav_msgs.srv import RecordWaypointTransitionRequest
from mavros_msgs.msg import ExtendedState, State
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from std_msgs.msg import String
import rospy
import yaml

from forward_pause_config import MODE_KEY, load_shared_settings, save_shared_settings, simulation_settings
from metro_sim2_core_bridge import route_stops, valid_pose, validate_staged_route


MAVROS = "/solo_0/mavros"
CONTROLLER = "/indooruav_controller/controller_simulate"
TRACKER = "/indooruav_controller/waypoint_tracker"
CORE = "/indooruav_core/state_machine"
TRACKING_DIRECTIONS = {"Cruise": "forward", "Return": "return"}
FORWARD_PAUSE_STATUS = "/indooruav/avoidance/forward_pause/status"
OBSTACLE_SOURCES = {"live": "实时点云", "memory": "已记忆障碍"}
OBSTACLE_REASONS = {"forward_obstacle", "forward_obstacle_pause_accepted", "forward_obstacle_pause_failed"}
EVENT = "/indooruav_core/state_machine_event"
RECORDER = "/indooruav_controller/waypoint_recorder"
MANUAL_INPUT = "/sim_launcher/manual/cmd_vel"
CONTROL = ("manual", "tracker", "core", "core_controller")
SETPOINTS = (MAVROS + "/setpoint_velocity/cmd_vel", MAVROS + "/setpoint_raw/local")
DEFAULT_ROUTE = "fangz1.yaml"
DEFAULT_MAP = "metro_sim2.pcd"
DEFAULT_YAW_SPEED_DPS = 10.0
CRUISE_SPEED_FIELDS = (("xy", "水平巡航速度（m/s）", 0.35, 0.05, 1.0),
                       ("z", "升降巡航速度（m/s）", 0.20, 0.05, 0.5),
                       ("yaw", "航向角速度（°/s）", DEFAULT_YAW_SPEED_DPS, 1.0, 30.0))
FRESH_POSE = 0.5
LABELS = {
    "master": "ROS Master", "world": "Gazebo / PX4 SITL", "mavros": "MAVROS",
    "relay": "雷达 / IMU 桥接", "mapping": "建图", "localize": "定位",
    "recorder": "航点录制", "tracker": "独立跟踪", "core": "Core 任务", "manual": "手动控制",
    "core_controller": "Core 仿真控制器",
    "visualization": "避障可视化",
}
NODES = {
    "world": {"/gazebo", "/gazebo_gui", "/solo_0/sitl_0"},
    "mavros": {"/solo_0/mavros"},
    "relay": {"/fastlio_to_mavros"},
    "mapping": {"/map_builder_node"},
    "localize": {"/localizer_node"},
    "recorder": {"/waypoint_recorder_node"},
    "tracker": {"/waypoint_tracker_node"},
    "core": {"/indooruav_core", "/metro_sim2_core_bridge"},
    "core_controller": set(),
    "visualization": {"/metro_avoidance_rviz"},
    "manual": {"/controller_simulate_node"},
}
DEPENDENTS = {
    "world": ("mavros", "relay", "mapping", "localize", "recorder", *CONTROL),
    "mavros": ("relay", "mapping", "localize", "recorder", *CONTROL),
    "relay": ("mapping", "localize", "recorder", *CONTROL),
    "mapping": CONTROL, "localize": ("recorder", *CONTROL),
}


class MasterTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 0.5
        return connection


@dataclasses.dataclass
class RosGraph:
    online: bool = False
    nodes: set = dataclasses.field(default_factory=set)
    publishers: dict = dataclasses.field(default_factory=dict)
    services: dict = dataclasses.field(default_factory=dict)
    map_name: str = ""
    velocity_frame: str = ""
    checked: float = 0.0
    launcher_subscribed: bool = False


def loopback_master(uri):
    parts = urlsplit(uri)
    try:
        host = parts.hostname
        address = ipaddress.ip_address(socket.gethostbyname(host))
        valid = (parts.scheme == "http" and address.is_loopback and parts.port
                 and not parts.username and not parts.password and parts.path in ("", "/")
                 and not parts.query and not parts.fragment)
    except (OSError, TypeError, ValueError):
        valid = False
    if not valid:
        raise ValueError("ROS_MASTER_URI 必须是本机回环地址，例如 http://127.0.0.1:11311")
    return f"http://127.0.0.1:{parts.port}", parts.port


def filename(value, suffix):
    name = value.strip()
    if name.endswith(suffix):
        name = name[:-len(suffix)]
    if not name or name.startswith(".") or not all(c.isalnum() or c in "_-" for c in name):
        raise ValueError(f"文件名仅允许字母、数字、下划线和连字符（{suffix}）")
    return name + suffix


def bounded(value, label, low, high):
    number = float(value)
    if not math.isfinite(number) or not low <= number <= high:
        raise ValueError(f"{label}应在 {low}–{high} 之间")
    return number


def cruise_speed_values(values, defaults):
    result = []
    for (key, label, _, minimum, maximum), fallback in zip(CRUISE_SPEED_FIELDS, defaults):
        value = values.get(key)
        try:
            if isinstance(value, bool):
                raise ValueError
            result.append(bounded(value, label, minimum, maximum))
        except (TypeError, ValueError, OverflowError):
            result.append(fallback)
    return tuple(result)


def load_cruise_speeds(path):
    try:
        values = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (FileNotFoundError, UnicodeError, yaml.YAMLError):
        values = None
    defaults = tuple(default for _, _, default, _, _ in CRUISE_SPEED_FIELDS)
    return cruise_speed_values(values if isinstance(values, dict) else {}, defaults)


def save_cruise_speeds(path, xy, z, yaw):
    previous = load_cruise_speeds(path)
    speeds = cruise_speed_values({"xy": xy, "z": z, "yaw": yaw}, previous)
    if speeds == previous:
        return
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as file:
        pending = Path(file.name)
        try:
            yaml.safe_dump(dict(zip(("xy", "z", "yaw"), speeds)), file, sort_keys=False)
            file.flush()
            pending.replace(path)
        finally:
            pending.unlink(missing_ok=True)


def save_localization_map(path, name):
    path = path.resolve(strict=True)
    original = path.read_bytes()
    text = original.decode("utf-8")
    keys = ("localizer", "auto_reloc", "pcd_name")
    try:
        document = yaml.safe_load(text)
        node = yaml.compose(text, Loader=yaml.SafeLoader)
        for key in keys:
            if not isinstance(node, yaml.nodes.MappingNode):
                raise ValueError(f"定位配置缺少字段 {key} · {path}")
            children = [value for label, value in node.value if label.value == key]
            if len(children) != 1:
                raise ValueError(f"定位配置需要唯一字段 {key} · {path}")
            node = children[0]
        if (not isinstance(node, yaml.nodes.ScalarNode)
                or node.tag != "tag:yaml.org,2002:str"
                or node.start_mark.line != node.end_mark.line):
            raise ValueError(f"定位配置的 pcd_name 需要单行字符串 · {path}")
        if node.value == name:
            return

        start, end = node.start_mark.index, node.end_mark.index
        updated = text[:start] + json.dumps(name, ensure_ascii=False) + text[end:]
        localizer = document["localizer"]
        auto_reloc = localizer["auto_reloc"]
        expected = {**document, "localizer": {**localizer, "auto_reloc": {**auto_reloc, "pcd_name": name}}}
        if yaml.safe_load(updated) != expected:
            raise ValueError(f"无法仅更新定位地图，请检查 YAML 引用 · {path}")
    except yaml.YAMLError as error:
        raise ValueError(f"无法解析定位配置 {path} · {error}") from None

    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        pending = Path(stream.name)
        try:
            stream.write(updated.encode("utf-8"))
            stream.flush()
            shutil.copymode(path, pending)
            if path.read_bytes() != original:
                raise RuntimeError(f"定位配置已变化，请重新启动定位 · {path}")
            pending.replace(path)
        finally:
            pending.unlink(missing_ok=True)


def child_environment(workspace, px4, driver):
    setups = (Path("/opt/ros/noetic/setup.bash"), driver / "devel/setup.bash",
              workspace / "devel/setup.bash", px4 / "Tools/setup_gazebo.bash")
    build = px4 / "build/px4_sitl_default"
    for path in (*setups, build / "bin/px4"):
        if not path.is_file():
            raise RuntimeError(f"找不到仿真环境文件 {path}")
    script = """
set -e
source "$1" >&2
source "$2" --extend >&2
source "$3" --extend >&2
source "$4" "$5" "$6" >&2
export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH:+$ROS_PACKAGE_PATH:}$5:$5/Tools/sitl_gazebo"
env -0
"""
    result = subprocess.run(["bash", "-c", script, "sim-launcher", *map(str, setups), str(px4), str(build)],
                            capture_output=True, timeout=20)
    if result.returncode:
        raise RuntimeError(f"无法加载 ROS/PX4 环境 {os.fsdecode(result.stderr).strip()}")
    return dict(os.fsdecode(entry).split("=", 1) for entry in result.stdout.split(b"\0") if entry)


def map_products(route, map2d, waypoint_pixels):
    return map2d / f"{route.stem}.png", waypoint_pixels / f"{route.stem}_pixel.yaml"


def publish_map_products(products, overwrite):
    # Stage in each destination so individual updates are atomic even across mounts.
    from contextlib import ExitStack

    staged = []
    written = []
    with ExitStack() as stack:
        for source, target in products:
            target.parent.mkdir(parents=True, exist_ok=True)
            work = Path(stack.enter_context(tempfile.TemporaryDirectory(dir=target.parent)))
            candidate, backup = work / target.name, work / "previous"
            shutil.copyfile(source, candidate)
            if target.is_symlink():
                raise FileExistsError(f"输出路径是符号链接：{target}")
            if overwrite and target.exists():
                os.link(target, backup)
            staged.append((candidate, target, backup))
        try:
            for candidate, target, backup in staged:
                if backup.exists():
                    candidate.replace(target)
                else:
                    os.link(candidate, target)
                written.append((target, backup))
        except OSError:
            for target, backup in reversed(written):
                if backup.exists():
                    backup.replace(target)
                else:
                    target.unlink()
            raise


def convert_map(pcd, route, scripts, output, map2d, waypoint_pixels, *, overwrite=False):
    from PIL import Image

    image, pixels = map_products(route, map2d, waypoint_pixels)
    for target in (image, pixels):
        if target.is_symlink() or (target.exists() and not overwrite):
            raise FileExistsError(f"输出文件已存在：{target}")
    stops = route_stops(route)
    source = yaml.safe_load(route.read_text(encoding="utf-8"))
    source["map3d_name"] = pcd.stem
    for waypoint in source["waypoints"]:
        for key in ("x", "y", "z", "yaw_deg"):
            waypoint[key] = float(waypoint[key])

    folder = Path(tempfile.mkdtemp(prefix="map2d-", dir=output))
    transform = folder / "transform.yaml"
    log_path = folder / "conversion.log"
    with tempfile.TemporaryDirectory(prefix="legacy-", dir=folder) as temp, log_path.open("w", encoding="utf-8") as log:
        stage = Path(temp)
        (stage / "scripts").mkdir()
        (stage / "map3d").mkdir()
        (stage / "map3d" / pcd.name).symlink_to(pcd.resolve())
        projection = stage / "scripts/pcd_to_2d.py"
        shutil.copyfile(scripts / projection.name, projection)
        derived = stage / route.name
        derived.write_text(yaml.safe_dump(source, sort_keys=False, allow_unicode=True), encoding="utf-8")

        def run(script, *arguments):
            result = subprocess.run([sys.executable, str(script), *map(str, arguments)], stdout=log,
                                    stderr=subprocess.STDOUT, timeout=120)
            if result.returncode:
                raise RuntimeError(f"二维地图生成失败。查看 {log_path}")

        # The legacy map script writes relative to its own directory and updates its input YAML.
        run(projection, derived)
        legacy_image = stage / "map2d" / f"{derived.stem}.png"
        if not legacy_image.is_file():
            raise RuntimeError(f"二维地图脚本未生成 PNG。查看 {log_path}")
        with Image.open(legacy_image) as png:
            width, height = png.size
            png.verify()
        updated = yaml.safe_load(derived.read_text(encoding="utf-8"))
        keys = ("map2d_scale_x", "map2d_scale_y", "map2d_origin_px_x",
                "map2d_origin_px_y", "map2d_rotation_deg")
        sx, sy, ox, oy, rotation = (float(updated[key]) for key in keys)
        if not all(map(math.isfinite, (sx, sy, ox, oy, rotation))) or min(sx, sy) <= 0:
            raise RuntimeError("二维地图的坐标变换无效")

        # The old metadata assumes that the map fills the PNG. Equal aspect
        # centers the plot and adds padding when the canvas aspect differs.
        scale = max(sx, sy)
        origin_x = width / 2 + (ox - width / 2) * sx / scale
        origin_y = height / 2 + (oy - height / 2) * sy / scale
        values = (scale, scale, origin_x, origin_y, rotation)
        meta = dict(zip(keys, values))
        updated.update(meta)
        derived.write_text(yaml.safe_dump(updated, sort_keys=False, allow_unicode=True), encoding="utf-8")

        legacy_pixels = stage / "pixels.txt"
        run(scripts / "odometry_to_pixel_offline.py", derived, "--output", legacy_pixels)
        rows = legacy_pixels.read_text(encoding="utf-8").splitlines()
        entries = yaml.safe_load("\n".join(f"- {row}" for row in rows if row.strip())) or []
        if (len(entries) != len(stops)
                or any(not all(math.isfinite(entry[key]) for key in ("px", "py")) for entry in entries)):
            raise RuntimeError(f"停留点像素坐标与航线不匹配。查看 {folder}")

        publish_map_products(((legacy_image, image), (legacy_pixels, pixels)), overwrite)
    meta.update(pcd=str(pcd), route=str(route), image=str(image), stop_pixels=str(pixels))
    transform.write_text(yaml.safe_dump(meta, sort_keys=False, allow_unicode=True), encoding="utf-8")
    return image, pixels, values


class Simulator:
    def __init__(self, workspace, px4, driver, output, notice):
        self.workspace = workspace
        self.px4 = px4
        self.driver = driver
        self.output = output
        self.notice = notice
        self.logger = logging.getLogger("sim_launcher")
        log_file = logging.FileHandler(output / "launcher.log", encoding="utf-8")
        log_file.setFormatter(logging.Formatter("%(asctime)s %(message)s"))
        self.logger.addHandler(log_file)
        self.logger.setLevel(logging.INFO)
        self.run_cwd = output / "ros-home"
        self.run_cwd.mkdir()
        src = workspace / "src"
        self.paths = {pkg: src / f"indooruav_{pkg}" for pkg in ("localize", "simulate", "waypoint")}
        self.avoidance_path = src / "indooruav_avoidance/config/spatial_observation.yaml"
        self.avoidance_template = self.paths["simulate"] / "config/metro_sim2_forward_pause.yaml"
        self.maps = self.paths["localize"] / "map3d"
        self.routes = self.paths["waypoint"] / "waypoints"
        self.map2d = self.paths["localize"] / "map2d"
        self.waypoint_pixels = self.paths["waypoint"] / "waypoints_pixel"
        master, port = loopback_master(os.environ.get("ROS_MASTER_URI", "http://127.0.0.1:11311"))
        self.lock_file = (output.parent / f".ros-{port}.lock").open("a")
        try:
            fcntl.flock(self.lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError("这个 ROS master 已由另一个仿真启动器管理") from error
        self.master = master
        os.environ.update(ROS_MASTER_URI=master, ROS_IP="127.0.0.1", ROS_HOME=str(self.run_cwd),
                          ROS_LOG_DIR=str(self.run_cwd / "log"))
        os.environ.pop("ROS_HOSTNAME", None)
        os.environ.pop("ROS_NAMESPACE", None)
        self.env = None
        self.processes = {}
        self.process_owner = uuid.uuid4().hex
        self.process_lock = threading.Lock()
        self.logs = {}
        self.graph = RosGraph()
        self.samples = {}
        self.samples_lock = threading.Lock()
        self.finished = threading.Event()
        self.ros_ready = False
        self.subscribers = []
        self.publisher_lock = threading.Lock()
        self.publisher = None
        self.manual_source = None
        self.manual_enabled = False
        self.velocity = (0.0, 0.0, 0.0, 0.0)
        self.recorder_path = None
        self.recorder_dirty = False
        self.recorder_auto = False
        self.reloc = None
        self.reloc_check_time = 0.0
        self.fcu_seen = False
        self.mavros_ground_stop = False
        self.shutdown_landed = False
        self.shutdown_land_after = None
        self.control_paths = {}
        self.control_route_hashes = {}
        self.last_reports = {}

    def log(self, message):
        self.logger.info(message)
        self.notice(message)

    def call_master(self, request, *args):
        with xmlrpc.client.ServerProxy(self.master, transport=MasterTransport()) as master:
            code, message, value = getattr(master, request)("/sim_launcher", *args)
            if code != 1:
                raise RuntimeError(message)
            return value

    def node_registration_is_stale(self, node):
        try:
            uri = self.call_master("lookupNode", node)
        except RuntimeError:
            # The master no longer knows the node from the graph snapshot.
            return True
        except (OSError, xmlrpc.client.Error):
            return False
        try:
            with xmlrpc.client.ServerProxy(uri, transport=MasterTransport()) as server:
                server.getPid("/sim_launcher")
        except ConnectionRefusedError:
            return True
        except (OSError, ValueError, xmlrpc.client.Error):
            # A timeout or an unfamiliar endpoint alone does not prove that an external node exited.
            pass
        return False

    def read_graph(self):
        try:
            pubs, subs, services = self.call_master("getSystemState")
            nodes = {node for group in (pubs, subs, services) for _, names in group for node in names}
            # roslaunch can leave its old topics and services registered after a node exits.
            candidates = set()
            for key in ("world", "localize"):
                if nodes & NODES[key] and not self.owned(key):
                    candidates.update(nodes & NODES[key])
            if "/rviz" in nodes and not self.owned("localize") and not self.owned("mapping"):
                candidates.add("/rviz")
            dead = {name for name in candidates if self.node_registration_is_stale(name)}
            if dead:
                nodes -= dead

                def remove_dead(entries):
                    return {topic: providers for topic, names in entries
                            if (providers := [name for name in names if name not in dead])}

                pubs, subs, services = map(remove_dead, (pubs, subs, services))
            def param(name):
                try:
                    return self.call_master("getParam", name)
                except RuntimeError:
                    return ""
            return RosGraph(True, nodes, dict(pubs), dict(services),
                            param("/localizer/auto_reloc/pcd_name") if "/localizer_node" in nodes else "",
                            param(MAVROS + "/setpoint_velocity/mav_frame") if "/solo_0/mavros" in nodes else "",
                            time.monotonic(), "/sim_launcher" in dict(subs).get("/clock", ()))
        except (OSError, RuntimeError, xmlrpc.client.Error):
            return RosGraph()

    def monitor(self):
        while not self.finished.is_set():
            self.graph = self.read_graph()
            if self.graph.online and (not self.ros_ready or not self.graph.launcher_subscribed):
                try:
                    self.connect()
                except (rospy.ROSException, OSError) as error:
                    self.log(f"ROS 反馈连接失败 {error}")
            for label, key in (("Core", "core"), ("航点跟踪", "tracker"), ("PX4", "state")):
                info = self.core_state() if key == "core" else self.sample(key, None, 3.0)
                if info is not None:
                    report = (f"{info.mode} | 已解锁={info.armed} | 已连接={info.connected}"
                              if key == "state" else info.data)
                    if self.last_reports.get(key) != report:
                        self.last_reports[key] = report
                        self.log(f"{label} · {report}")
            self.finished.wait(0.5)

    def monitor_reloc(self):
        while not self.finished.is_set():
            if "/slam_reloc_check" in self.graph.services:
                try:
                    self.check_reloc()
                except (RuntimeError, OSError, subprocess.TimeoutExpired):
                    self.reloc = None
            else:
                self.reloc = None
            self.finished.wait(1.0)

    def connect(self):
        if not self.ros_ready:
            # The launcher checks its own /clock samples against wall time.
            rospy.init_node("sim_launcher", disable_signals=True, disable_rostime=True)
        else:
            # rospy retains local handles when a restarted master loses their registrations.
            with self.publisher_lock:
                publisher = self.publisher
                self.publisher = None
            if publisher is not None:
                publisher.unregister()
            for subscriber in self.subscribers:
                subscriber.unregister()
            self.subscribers.clear()
            with self.samples_lock:
                self.samples.clear()
                self.shutdown_landed = False
                self.shutdown_land_after = None
            self.log("ROS 反馈注册已丢失，正在重新订阅并等待新数据")
        specs = (
            ("/clock", Clock, "clock"), ("/Odometry", Odometry, "local_odom"),
            ("/Odometry_global", Odometry, "map_odom"), (CORE + "/state", String, "core"),
            (CORE + "/cruise_stage", String, "core_stage"),
            (FORWARD_PAUSE_STATUS, DiagnosticArray, "forward_pause"),
            (TRACKER + "/status", String, "tracker"), (MAVROS + "/state", State, "state"),
            (MAVROS + "/extended_state", ExtendedState, "extended"),
            (MAVROS + "/local_position/pose", PoseStamped, "px4_pose"), ("/livox/imu", Imu, "imu"),
        )
        for topic, kind, key in specs:
            self.subscribers.append(rospy.Subscriber(topic, kind, self.receive, key, queue_size=1))
        publisher = rospy.Publisher(MANUAL_INPUT, Twist, queue_size=1)
        with self.publisher_lock:
            self.publisher = publisher
        self.ros_ready = True

    def receive(self, message, key):
        with self.samples_lock:
            now = time.monotonic()
            previous_clock = self.samples.get("clock")
            if key == "clock" and previous_clock is not None and message.clock < previous_clock[0].clock:
                self.samples.clear()
                self.shutdown_landed = False
                self.shutdown_land_after = None
                self.mavros_ground_stop = False
            if key == "core":
                previous_core = self.samples.get("core")
                previous_state = previous_core[0].data if previous_core else None
                if message.data != previous_state:
                    if previous_state in TRACKING_DIRECTIONS:
                        self.samples.pop("core_stage", None)
                    if message.data == "Paused":
                        if previous_state in TRACKING_DIRECTIONS:
                            self.samples["paused_direction"] = TRACKING_DIRECTIONS[previous_state], now
                    else:
                        for sample in ("paused_direction", "obstacle_pause", "forward_pause"):
                            self.samples.pop(sample, None)
            if key == "forward_pause":
                diagnostic, fields = self.forward_diagnostic(message)
                core = self.samples.get("core")
                if diagnostic and core:
                    phase = core[0].data
                    reason = diagnostic.message
                    source = fields.get("obstacle_source")
                    direction = TRACKING_DIRECTIONS.get(phase)
                    if phase == "Paused":
                        direction = self._paused_direction_locked(now) or "forward"
                    if direction == fields.get("direction", "forward") and (
                            reason == "forward_obstacle_pause_accepted"
                            or (reason == "inactive" and phase == "Paused" and source in OBSTACLE_SOURCES)):
                        self.samples["obstacle_pause"] = OBSTACLE_SOURCES.get(source, "障碍检测"), now
            self.samples[key] = message, now
            if key == "state" and message.connected:
                self.fcu_seen = True
                self.mavros_ground_stop = False
            if ((key == "state" and message.connected and (message.armed or message.mode == "OFFBOARD"))
                    or (key == "extended" and message.landed_state in (
                        ExtendedState.LANDED_STATE_IN_AIR, ExtendedState.LANDED_STATE_TAKEOFF,
                        ExtendedState.LANDED_STATE_LANDING))):
                self.shutdown_landed = False
                self.shutdown_land_after = now
            elif (key in ("clock", "state", "extended") and self.shutdown_land_after is not None
                    and not self.shutdown_landed and all(
                        sample[1] > self.shutdown_land_after for sample in (
                            self.samples.get("state", (None, 0)), self.samples.get("extended", (None, 0))))):
                errors, _ = self._ground_feedback_locked(now)
                self.shutdown_landed = not errors

    def _sample_locked(self, key, now, stamp_age, receipt_age):
        item = self.samples.get(key)
        if item is None:
            return None, "未收到消息"
        message, received = item
        if now - received > receipt_age:
            return None, "消息超时"
        if stamp_age is not None:
            clock, reason = self._sample_locked("clock", now, None, FRESH_POSE)
            if clock is None:
                return None, f"/clock {reason}"
            stamp = message.header.stamp
            if stamp.is_zero() or not -0.05 <= (clock.clock - stamp).to_sec() <= stamp_age:
                return None, "消息时间戳与仿真时钟不一致"
        return message, ""

    def sample(self, key, stamp_age=None, receipt_age=FRESH_POSE):
        with self.samples_lock:
            return self._sample_locked(key, time.monotonic(), stamp_age, receipt_age)[0]

    def core_state(self, graph=None):
        graph = graph if graph is not None else self.graph
        if graph.publishers.get(CORE + "/state"):
            # Core publishes a latched state on transitions, including Await.
            return self.sample("core", None, math.inf)
        return None

    def core_cruise_stage(self, graph):
        if not graph.publishers.get(CORE + "/cruise_stage"):
            return None
        with self.samples_lock:
            state = self.samples.get("core")
            stage = self.samples.get("core_stage")
            if state and state[0].data in TRACKING_DIRECTIONS and stage and stage[0].data != "NONE":
                return stage[0].data
        return None

    def _paused_direction_locked(self, now):
        previous = self.samples.get("paused_direction")
        if previous is not None:
            return previous[0]
        # This launcher may have connected after Core already entered Paused.
        message, _ = self._sample_locked("tracker", now, None, 3.0)
        if message is not None:
            try:
                status = json.loads(message.data)
            except json.JSONDecodeError:
                return None
            if isinstance(status, dict) and status.get("state") == "PAUSED":
                reverse = status.get("reverse")
                if reverse is True:
                    return "return"
                if reverse is False:
                    return "forward"
        return None

    def core_return_paused(self, core):
        if core is None or core.data != "Paused":
            return False
        with self.samples_lock:
            return self._paused_direction_locked(time.monotonic()) == "return"

    @staticmethod
    def forward_diagnostic(message):
        if message is not None:
            for report in message.status:
                if report.name == "indooruav_avoidance/forward_pause" and report.hardware_id == "/forward_obstacle_pause":
                    return report, {pair.key: pair.value for pair in report.values}
        return None, {}

    def forward_avoidance_status(self, graph, core):
        if core is None or core.data not in (*TRACKING_DIRECTIONS, "Paused"):
            return "未在巡航"
        if core.data == "Paused":
            source = self.sample("obstacle_pause", None, math.inf)
            if source:
                return f"因障碍暂停 · 触发依据为{source}；当前障碍未确认"
            return "观测不可用 · 已暂停，未记录障碍触发"
        if not graph.publishers.get(FORWARD_PAUSE_STATUS):
            return "观测不可用 · 检测器未发布"
        report, fields = self.forward_diagnostic(self.sample("forward_pause", .75, .75))
        if report is None or fields.get("direction", "forward") != TRACKING_DIRECTIONS[core.data]:
            return "观测不可用 · 等待新鲜诊断"
        reason = report.message
        if reason == "forward_stage_off":
            return "当前航段避障关闭"
        if fields.get("observation_valid") == "true":
            if reason in OBSTACLE_REASONS:
                source = OBSTACLE_SOURCES.get(fields.get("obstacle_source"))
                return f"检测到障碍 · {source}" if source else "检测到障碍"
            if reason == "no_forward_hit_in_scan":
                return "当前观测未命中障碍"
        return f"观测不可用 · {reason}" if reason else "观测不可用"

    def pose(self, key):
        message = self.sample(key, FRESH_POSE)
        if message is None:
            return None
        if key in ("map_odom", "local_odom"):
            if message.header.frame_id != ("map" if key == "map_odom" else "local"):
                return None
            pose = message.pose.pose
        else:
            pose = message.pose
        return pose if valid_pose(pose) else None

    def _ground_feedback_locked(self, now):
        errors = []
        _, clock_error = self._sample_locked("clock", now, None, FRESH_POSE)
        if clock_error:
            errors.append(f"/clock {clock_error}")
        state, state_error = self._sample_locked("state", now, 3.0, 3.0)
        extended, extended_error = self._sample_locked("extended", now, 3.0, 3.0)
        state_conflict = state is not None and state.connected and (state.armed or not state.mode or state.mode == "OFFBOARD")
        extended_conflict = extended is not None and extended.landed_state != ExtendedState.LANDED_STATE_ON_GROUND
        if state_error:
            errors.append(f"MAVROS state {state_error}")
        elif not state.connected:
            errors.append("MAVROS state 飞控已断开")
        elif state_conflict:
            errors.append(f"MAVROS state 模式={state.mode or '未知'}，armed={str(state.armed).lower()}")
        if extended_error:
            errors.append(f"MAVROS extended_state {extended_error}")
        elif extended_conflict:
            errors.append(f"MAVROS extended_state landed_state={extended.landed_state}（着地为 1）")
        return errors, state_conflict or extended_conflict

    def grounded(self):
        with self.samples_lock:
            errors, _ = self._ground_feedback_locked(time.monotonic())
        return not errors

    def require_grounded_for_shutdown(self, graph):
        with self.samples_lock:
            errors, conflict = self._ground_feedback_locked(time.monotonic())
            confirmed_landing = self.shutdown_landed
        if not errors or (self.mavros_ground_stop and not self.active("mavros", graph)):
            return
        with self.process_lock:
            managed = set(self.processes)
        if confirmed_landing and not conflict and all(
                self.owned(key) or (key in managed and not self.active(key, graph)) for key in ("world", "mavros")):
            self.log("当前仿真已确认落地上锁，使用本次确认结果关闭")
            return
        raise RuntimeError("无法关闭仿真：" + "；".join(errors))

    def offboard(self):
        state = self.sample("state", 3.0, 3.0)
        return state is not None and state.connected and state.armed and state.mode == "OFFBOARD"

    @staticmethod
    def process_identity(process):
        fields = (process / "stat").read_bytes().rsplit(b")", 1)[1].split()
        return None if fields[0] in (b"Z", b"X") else fields[19]

    def managed_processes(self, key):
        marker = f"INDOORUAV_SIM_OWNER={self.process_owner}:{key}".encode()
        for process in Path("/proc").iterdir():
            if not process.name.isdecimal():
                continue
            try:
                if marker not in (process / "environ").read_bytes().split(b"\0"):
                    continue
                identity = self.process_identity(process)
                if identity is not None:
                    yield process, identity
            except OSError:
                continue

    def owned(self, key):
        with self.process_lock:
            process = self.processes.get(key)
        if process is None:
            return False
        return process.poll() is None or next(self.managed_processes(key), None) is not None

    def active(self, key, graph):
        if key == "master":
            return self.owned(key) or graph.online
        if key == "manual" and (self.owned("core_controller") or (NODES["tracker"] | NODES["core"]) & graph.nodes):
            return self.owned(key)
        if key == "tracker" and NODES["core"] & graph.nodes:
            return self.owned(key)
        return self.owned(key) or bool(NODES[key] & graph.nodes)

    def environment(self):
        if self.env is None:
            self.env = child_environment(self.workspace, self.px4, self.driver)
            self.env.update(ROS_HOME=str(self.run_cwd), ROS_LOG_DIR=str(self.run_cwd / "log"),
                            PYTHONUNBUFFERED="1")
        return self.env

    def require_current_build(self, targets):
        build = self.workspace / "build"
        rebuild = f"cd {self.workspace} && catkin_make"
        for package, target, artifact in targets:
            binary = self.workspace / "devel/lib" / artifact
            if not binary.is_file():
                raise RuntimeError(f"工作区缺少 {binary}。请运行 {rebuild}")
            rules = Path(package) / "CMakeFiles" / f"{target}.dir/build.make"
            if not (build / rules).is_file():
                self.log(f"未找到 {target} 的 catkin_make 依赖规则，请确认该节点已重编")
                continue
            result = subprocess.run(["make", "-q", "-f", str(rules), str(binary)],
                                    cwd=build, capture_output=True, text=True, timeout=10)
            if result.returncode == 1:
                raise RuntimeError(f"{target} 需要重编，请运行 {rebuild}")
            if result.returncode:
                raise RuntimeError(f"无法核对 {target} 的构建依赖，请运行 {rebuild} · {result.stderr.strip()}")

    def spawn(self, key, command):
        env = {**os.environ, "PYTHONUNBUFFERED": "1"} if key == "master" else self.environment()
        env = {**env, "INDOORUAV_SIM_OWNER": f"{self.process_owner}:{key}"}
        if self.owned(key):
            raise RuntimeError(f"{LABELS[key]}已经由本窗口启动")
        with tempfile.NamedTemporaryFile(prefix=f"{key}-", suffix=".log", dir=self.output, delete=False) as log:
            process = subprocess.Popen(command, env=env, cwd=self.run_cwd, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
        with self.process_lock:
            self.processes[key] = process
            self.logs[key] = Path(log.name)
        self.log(f"启动 {LABELS[key]} · {Path(log.name).name}")
        threading.Thread(target=self.tail, args=(key, process, log.name), daemon=True).start()

    def tail(self, key, process, path):
        with open(path, encoding="utf-8", errors="replace") as stream:
            while True:
                line = stream.readline()
                if line:
                    self.log(f"[{key}] {line.rstrip()}")
                elif process.poll() is not None or self.finished.wait(0.1):
                    break
        if process.poll() is not None:
            self.log(f"{LABELS[key]}退出 · {process.returncode}")

    def ensure_master(self):
        graph = self.read_graph()
        if graph.online:
            return graph
        if not self.owned("master"):
            self.spawn("master", ["roscore", "-p", str(urlsplit(self.master).port)])
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            graph = self.read_graph()
            if graph.online:
                return graph
            if not self.owned("master"):
                break
            time.sleep(0.2)
        raise RuntimeError("ROS master 未就绪，请查看 ROS master 日志")

    def require_graph(self):
        graph = self.read_graph()
        if not graph.online:
            raise RuntimeError("ROS master 无法连接")
        return graph

    def selected(self, directory, value, suffix, existing=True):
        if existing:
            name = value.strip()
            if Path(name).name != name or not name.endswith(suffix):
                raise ValueError(f"请选择一个 {suffix} 文件")
            path = directory / name
            if path.is_symlink() or not path.is_file():
                raise ValueError(f"找不到文件 {path}")
            return path
        return directory / filename(value, suffix)

    def require_relay(self, graph):
        if not (self.active("relay", graph) and graph.publishers.get("/livox/lidar")
                and self.sample("imu", FRESH_POSE) is not None):
            raise RuntimeError("等待 Mid-360 数据与 /livox/imu。先确认仿真、MAVROS 与桥接都已就绪")

    def require_localized(self, graph, selected_map=None):
        if not self.active("localize", graph) or self.pose("map_odom") is None:
            raise RuntimeError("等待定位节点发布新鲜的 /Odometry_global")
        if selected_map is not None and graph.map_name != selected_map:
            raise RuntimeError("选中的地图与本次定位使用的 PCD 不一致")
        if not self.check_reloc():
            raise RuntimeError("/slam_reloc_check 尚未通过")

    def flight_conflicts(self, graph, owner):
        if owner is None:
            return (any(self.active(key, graph) for key in CONTROL)
                    or any(graph.publishers.get(topic) for topic in SETPOINTS)
                    or any(graph.services.get(service) for service in
                           (CONTROLLER + "/takeoff", TRACKER + "/start", EVENT + "/takeoff_command")))
        allowed = {"/controller_simulate_node"}
        publishers = {node for topic in SETPOINTS for node in graph.publishers.get(topic, ())}
        if publishers - allowed:
            return True
        if owner == "manual":
            other = set(graph.publishers.get(MANUAL_INPUT, ())) - {"/sim_launcher"}
            return bool(other or NODES["tracker"] & graph.nodes or NODES["core"] & graph.nodes)
        return owner == "tracker" and bool(NODES["core"] & graph.nodes)

    def load_avoidance(self):
        return load_shared_settings(self.avoidance_path)

    def save_avoidance(self, settings, snapshot):
        simulation_settings(self.avoidance_template, {**yaml.safe_load(snapshot), **settings})
        save_shared_settings(self.avoidance_path, settings, snapshot)
        return self.load_avoidance()

    def start(self, key, *, map_name="", route_name="", xy="0.35", z="0.20", yaw=DEFAULT_YAW_SPEED_DPS,
              interval="3"):
        if key == "master":
            self.ensure_master()
            return
        graph = self.read_graph()
        if not graph.online:
            raise RuntimeError("请先启动 ROS Master")
        if self.active(key, graph):
            raise RuntimeError(f"{LABELS[key]}已经运行，现有进程继续保留")
        if key == "visualization":
            config = self.paths["simulate"] / "config/metro_avoidance.rviz"
            command = ["rosrun", "rviz", "rviz", "-d", str(config), "__name:=metro_avoidance_rviz"]
        elif key == "world":
            if (self.flight_conflicts(graph, None) or self.active("mavros", graph)
                    or "/gazebo/get_world_properties" in graph.services):
                raise RuntimeError("发现已有 PX4 或飞行控制节点。先在原终端检查它们")
            command = ["roslaunch", "indooruav_simulate", "msg_MID360.launch",
                       f"world:={self.paths['simulate'] / 'worlds/metro_inspection_simple.world'}"]
        elif key == "mavros":
            if "/gazebo/get_world_properties" not in graph.services:
                raise RuntimeError("等待 Gazebo 场景服务")
            if not graph.launcher_subscribed or self.sample("clock") is None:
                raise RuntimeError("等待启动器收到 Gazebo 的 /clock 数据")
            self.mavros_ground_stop = False
            command = ["roslaunch", "indooruav_simulate", "px4.launch", "velocity_frame:=LOCAL_NED"]
        elif key == "relay":
            if any(graph.publishers.get(topic) for topic in ("/livox/imu", MAVROS + "/vision_pose/pose")):
                raise RuntimeError("发现已有 IMU 或视觉位姿转发节点，请保留原转发入口")
            if not (graph.publishers.get(MAVROS + "/imu/data") and self.sample("clock")
                    and graph.publishers.get("/livox/lidar")):
                raise RuntimeError("等待 MAVROS IMU、Mid-360 数据和 /clock")
            command = ["rosrun", "indooruav_simulate", "lidar_transfer.py"]
        elif key in ("mapping", "localize"):
            self.require_relay(graph)
            if self.fcu_seen and not self.grounded():
                raise RuntimeError("请在 PX4 着地上锁后切换建图或定位")
            other = "mapping" if key == "localize" else "localize"
            if self.active(other, graph) or "/rviz" in graph.nodes:
                raise RuntimeError("建图、定位和它们使用的 RViz 节点必须分别启动")
            command = ["roslaunch", "indooruav_localize", key + ".launch"]
            if key == "localize":
                pcd = self.selected(self.maps, map_name, ".pcd")
                save_localization_map(self.paths["localize"] / "config/localize.yaml", pcd.name)
                self.reloc = None
        elif key == "recorder":
            pcd = self.selected(self.maps, map_name, ".pcd")
            self.require_localized(graph, pcd.name)
            path = self.selected(self.routes, route_name, ".yaml", existing=False)
            if path.exists() or path.is_symlink():
                raise RuntimeError("航点文件已存在，请另取文件名")
            period = bounded(interval, "自动录制间隔（秒）", 0.5, 300.0)
            command = ["roslaunch", "indooruav_simulate", "sim_waypoint_recorder.launch",
                       f"waypoints:={path}", f"interval:={period}"]
            self.recorder_path = path
            self.recorder_dirty = False
            self.recorder_auto = False
        else:
            command = self.control_command(key, graph, map_name, route_name, xy, z, yaw=yaw)
        if key in ("core", "tracker"):
            targets = [
                ("indooruav_controller", "controller_simulate_node", "indooruav_controller/controller_simulate_node"),
                ("indooruav_waypoint", "indooruav_cruise_route", "libindooruav_cruise_route.so"),
                ("indooruav_waypoint", "waypoint_tracker_node", "indooruav_waypoint/waypoint_tracker_node"),
            ]
            if key == "core":
                targets += [
                    ("indooruav_core", "indooruav_core", "libindooruav_core.so"),
                    ("indooruav_core", "indooruav_core_node", "indooruav_core/indooruav_core_node"),
                ]
                if any(arg.startswith("forward_obstacle_pause_config:=") for arg in command):
                    targets += [
                        ("indooruav_avoidance", "indooruav_spatial", "libindooruav_spatial.so"),
                        ("indooruav_avoidance", "spatial_observation_node",
                         "indooruav_avoidance/spatial_observation_node"),
                    ]
            self.require_current_build(targets)
        if key == "core":
            with self.samples_lock:
                for sample in ("core", "core_stage", "tracker", "forward_pause", "obstacle_pause", "paused_direction"):
                    self.samples.pop(sample, None)
        if key in ("world", "mavros"):
            with self.samples_lock:
                self.shutdown_landed = False
                self.shutdown_land_after = None
                self.samples.pop("state", None)
                self.samples.pop("extended", None)
        if command[0] == "roslaunch":
            try:
                run_id = self.call_master("getParam", "/run_id")
            except RuntimeError:
                # A standalone rosmaster has no run ID until its first launch.
                run_id = str(uuid.uuid4())
            command[1:1] = ["--wait", "--run_id", run_id]
        if key == "core":
            pose_args = [arg for arg in command if arg.startswith(("start_x:=", "start_y:=", "takeoff_altitude:="))]
            self.spawn("core_controller", [*command[:4], "indooruav_simulate", "metro_sim_controller.launch", *pose_args])
            command.append("start_controller:=false")
        try:
            self.spawn(key, command)
        except (RuntimeError, OSError):
            if key == "core":
                self.terminate("core_controller")
            raise
        if key == "recorder":
            required = {RECORDER + "/" + action for action in
                        ("record", "record_transition", "save", "clear", "auto_record_start", "auto_record_stop")}
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline and self.owned(key):
                if required.issubset(self.require_graph().services):
                    return
                time.sleep(0.2)
            self.terminate(key)
            raise RuntimeError("航点录制服务未就绪")

    def control_command(self, key, graph, map_name, route_name, xy, z, *, yaw=DEFAULT_YAW_SPEED_DPS):
        if self.flight_conflicts(graph, None):
            raise RuntimeError("手动、独立跟踪与 Core 共用控制器。先关闭已有控制入口")
        if not self.grounded() or self.pose("px4_pose") is None:
            raise RuntimeError("等待 PX4 新鲜位置反馈，并确认已着地、上锁、退出 OFFBOARD")
        if graph.velocity_frame != "LOCAL_NED":
            raise RuntimeError("MAVROS 速度坐标系需为 LOCAL_NED。请确认原启动配置")
        if key == "manual" and self.active("mapping", graph):
            self.manual_source = "local_odom"
            topic, frame = "/Odometry", "local"
        else:
            pcd = self.selected(self.maps, map_name, ".pcd")
            self.require_localized(graph, pcd.name)
            if key == "manual":
                self.manual_source = "map_odom"
                topic, frame = "/Odometry_global", "map"
        if key == "manual":
            if self.pose(self.manual_source) is None:
                raise RuntimeError("等待手动飞行所需的里程计")
            return ["roslaunch", "indooruav_simulate", "metro_sim_controller.launch",
                    f"odometry_topic:={topic}", f"odometry_frame:={frame}",
                    f"cmd_vel:={MANUAL_INPUT}", "relative_takeoff:=true", "takeoff_altitude:=1.0"]
        route = self.selected(self.routes, route_name, ".yaml")
        source = yaml.safe_load(route.read_text(encoding="utf-8"))
        map_metadata = source.get("map3d_name")
        if map_metadata and map_metadata not in (pcd.name, pcd.stem):
            raise RuntimeError("航线的 map3d_name 与正在使用的 PCD 不一致")
        x, y, altitude = route_stops(route)[0]
        altitude = bounded(altitude, "首停留点高度（米）", 0.3, 10.0)
        horizontal, vertical, yaw_speed = (
            bounded(value, label, minimum, maximum)
            for value, (_, label, _, minimum, maximum) in zip((xy, z, yaw), CRUISE_SPEED_FIELDS)
        )
        launch_file = "metro_sim2_core.launch" if key == "core" else "metro_sim2_waypoint_tracking.launch"
        command = ["roslaunch", "indooruav_simulate", launch_file]
        if key == "core":
            shared, _ = self.load_avoidance()
            config = simulation_settings(self.avoidance_template, shared)
            modes = config[MODE_KEY]
            detour = "stage_avoidance" in modes.values()
            continuous_ascent = config.get("detour_scan_ascent", False)
            if not isinstance(continuous_ascent, bool):
                raise ValueError("detour_scan_ascent 应为 true 或 false")
            scan_ascent = modes["climb"] == "stage_avoidance" and continuous_ascent
            command += [f"forward_detour_enabled:={str(detour).lower()}",
                        f"detour_scan_ascent:={str(scan_ascent).lower()}"]
            if any(mode != "off" for mode in modes.values()):
                validate_staged_route(source)
                with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", prefix="forward-pause-",
                                                 suffix=".yaml", dir=self.output, delete=False) as settings:
                    yaml.safe_dump(config, settings, sort_keys=False)
                command.append(f"forward_obstacle_pause_config:={settings.name}")
        self.control_paths[key] = pcd.name, route.name, horizontal, vertical
        self.control_route_hashes[key] = hashlib.sha256(route.read_bytes()).digest()
        return command + [f"waypoints:={route}", f"xy_speed:={horizontal}", f"z_speed:={vertical}",
                          f"yaw_speed_dps:={yaw_speed}", f"start_x:={x}", f"start_y:={y}",
                          f"takeoff_altitude:={altitude}"]

    def service(self, name, request=None, timeout=8):
        env = os.environ if name == "/slam_reloc_check" else self.environment()
        command = ["rosservice", "call", name, yaml.safe_dump(request or {}, default_flow_style=True)]
        result = subprocess.run(command, env=env, text=True, capture_output=True, timeout=timeout)
        if result.returncode:
            raise RuntimeError(result.stderr.strip() or f"{name} 调用失败")
        response = yaml.safe_load(result.stdout) or {}
        if response.get("success") is False:
            raise RuntimeError(response.get("message") or f"{name} 被拒绝")
        return response

    def check_reloc(self):
        value = bool(self.service("/slam_reloc_check", {"code": True}, timeout=3).get("status"))
        self.reloc_check_time = time.monotonic()
        self.reloc = value
        return value

    def save_map(self, name):
        if not self.owned("mapping") and not self.active("mapping", self.require_graph()):
            raise RuntimeError("请先启动建图")
        destination = self.selected(self.maps, name, ".pcd", existing=False)
        if destination.exists() or destination.is_symlink():
            raise RuntimeError("同名 PCD 已存在，请换一个文件名")
        temp = self.maps / f".sim-save-{uuid.uuid4().hex}.pcd"
        try:
            reply = self.service("/save_map", {"save_path": temp.name, "resolution": 0.0}, timeout=120)
            if not reply.get("status") or not temp.is_file() or temp.stat().st_size <= 0:
                raise RuntimeError(reply.get("message") or "建图节点未写出 PCD")
            os.link(temp, destination)
        finally:
            temp.unlink(missing_ok=True)
        self.log(f"保存地图 {destination}")
        return destination.name

    def record(self, action, transition=None):
        if not self.owned("recorder"):
            raise RuntimeError("先由本窗口启动录制器")
        if action in ("save", "clear"):
            self.record("auto_record_stop")
        if action == "save":
            if any(self.owned(key) and paths[1] == self.recorder_path.name
                   for key, paths in self.control_paths.items()):
                raise RuntimeError("这条航线正由飞行入口使用。请先结束飞行并关闭该入口")
        records = ("record", "record_transition", "auto_record_start")
        if action in records:
            self.require_localized(self.require_graph())
        if action == "record_transition":
            if transition not in (RecordWaypointTransitionRequest.START, RecordWaypointTransitionRequest.END):
                raise ValueError("分界类型无效")
            result = self.service(RECORDER + "/record_transition",
                                  {"transition": transition, "has_pitch": False, "pitch": 0.0})
        else:
            result = self.service(RECORDER + "/" + action)
        self.log(result.get("message", action))
        if action == "auto_record_start":
            self.recorder_auto = True
        elif action == "auto_record_stop":
            self.recorder_auto = False
        if action in records:
            self.recorder_dirty = True
        elif action in ("save", "clear"):
            self.recorder_dirty = False

    def require_control(self, owner, graph):
        if not self.owned(owner) or self.flight_conflicts(graph, owner):
            raise RuntimeError(f"由本窗口启动 {LABELS[owner]}并等待控制器独占就绪")
        if "/controller_simulate_node" not in graph.nodes:
            raise RuntimeError("等待仿真控制器")
        if graph.velocity_frame != "LOCAL_NED":
            raise RuntimeError("MAVROS 速度坐标系需为 LOCAL_NED")

    def flight_action(self, owner, action):
        graph = self.require_graph()
        self.require_control(owner, graph)
        if action in ("takeoff", "mission"):
            if not self.grounded() or self.pose("px4_pose") is None:
                raise RuntimeError("等待 PX4 新鲜位置和着地上锁反馈")
            if owner != "manual":
                map_name, route_name, _, _ = self.control_paths[owner]
                route = self.selected(self.routes, route_name, ".yaml")
                if hashlib.sha256(route.read_bytes()).digest() != self.control_route_hashes[owner]:
                    raise RuntimeError("已选航线在启动后有变化，请先重启该飞行入口")
                self.require_localized(graph, map_name)
            elif self.pose(self.manual_source) is None:
                raise RuntimeError("手动飞行里程计已过期")
            elif self.manual_source == "map_odom":
                self.require_localized(graph)
        if owner == "core":
            phase = self.core_state(graph)
            expected = {"mission": "Await", "pause": "Cruise", "resume": "Paused", "return": "Paused"}[action]
            if phase is None or phase.data != expected:
                raise RuntimeError(f"Core 未处于 {expected}")
            if action == "resume" and self.core_return_paused(phase):
                raise RuntimeError("返航已暂停，请使用「继续返航」")
            if action in ("resume", "return"):
                if not self.offboard():
                    raise RuntimeError("等待新鲜的 PX4 OFFBOARD 反馈")
                self.require_localized(graph, self.control_paths[owner][0])
            name = EVENT + "/" + ("takeoff_command" if action == "mission" else action)
        elif action in ("takeoff", "land"):
            if action == "land" and not self.offboard():
                raise RuntimeError("需要新鲜的 PX4 OFFBOARD 反馈。也可以使用 QGC 降落")
            name = CONTROLLER + "/" + action
        else:
            if not self.offboard():
                raise RuntimeError("先完成独立起飞，等待 PX4 进入 OFFBOARD")
            if action == "start":
                self.require_localized(graph, self.control_paths[owner][0])
            name = TRACKER + "/" + action
        if name not in graph.services:
            raise RuntimeError(f"等待服务 {name}")
        if owner == "tracker" and action == "land" and TRACKER + "/pause" in graph.services:
            try:
                self.service(TRACKER + "/pause", timeout=3)
            except (RuntimeError, OSError, subprocess.TimeoutExpired) as error:
                self.log(f"独立跟踪暂停未确认 · {error}")
        if action in ("takeoff", "mission"):
            with self.samples_lock:
                self.shutdown_landed = False
                self.shutdown_land_after = None
        self.service(name, timeout=65 if action == "takeoff" else 10)
        self.log(f"{LABELS[owner]} · {action} 请求已返回")

    def manual_ready(self):
        with self.publisher_lock:
            controller_connected = self.publisher is not None and self.publisher.get_num_connections() == 1
        return (self.owned("manual") and controller_connected
                and self.graph.online and self.graph.launcher_subscribed
                and time.monotonic() - self.graph.checked <= 1.2
                and self.graph.velocity_frame == "LOCAL_NED"
                and not self.flight_conflicts(self.graph, "manual")
                and self.offboard() and self.pose("px4_pose") is not None
                and self.pose(self.manual_source) is not None
                and (self.manual_source != "map_odom"
                     or (self.reloc is True and time.monotonic() - self.reloc_check_time <= 4.0)))

    def publish_velocity(self, velocity):
        if self.owned("manual"):
            with self.publisher_lock:
                if self.publisher is not None:
                    message = Twist()
                    message.linear.x, message.linear.y, message.linear.z, message.angular.z = velocity
                    self.publisher.publish(message)

    def set_manual(self, enabled):
        self.velocity = (0.0, 0.0, 0.0, 0.0)
        self.manual_enabled = False
        self.publish_velocity(self.velocity)
        if enabled:
            if not self.manual_ready():
                raise RuntimeError("等待手动控制器、OFFBOARD 和新鲜里程计，再启用点按控制")
            self.manual_enabled = True

    def adjust(self, axis, delta, step):
        if not self.manual_enabled or not self.manual_ready():
            self.set_manual(False)
            raise RuntimeError("手动速度已归零，请在反馈恢复后重新启用")
        limits = (0.5, 0.5, 0.25, math.radians(35.0))
        values = list(self.velocity)
        values[axis] = min(limits[axis], max(-limits[axis], values[axis] + delta * step))
        horizontal = math.hypot(*values[:2])
        if horizontal > limits[0]:
            values[0] *= limits[0] / horizontal
            values[1] *= limits[1] / horizontal
        self.velocity = tuple(values)

    def manual_tick(self):
        if not self.manual_enabled:
            return
        if not self.manual_ready():
            self.set_manual(False)
            self.log("手动速度已归零。PX4、定位或控制器反馈变化，请重新启用")
            return
        self.publish_velocity(self.velocity)

    def wait_for_processes(self, key, process, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if process.poll() is not None and next(self.managed_processes(key), None) is None:
                return
            time.sleep(0.1)

    def terminate(self, key):
        with self.process_lock:
            process = self.processes.get(key)
        if process is None:
            return
        # roslaunch can put children in separate sessions. Follow the marker
        # inherited at exec even if they outlive the roslaunch leader.
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            self.wait_for_processes(key, process, 1 if key == "visualization" else 10)
        for sig, timeout in ((signal.SIGTERM, 3), (signal.SIGKILL, 2)):
            remaining = list(self.managed_processes(key))
            if not remaining:
                break
            for child, identity in remaining:
                try:
                    if self.process_identity(child) == identity:
                        os.kill(int(child.name), sig)
                except (ProcessLookupError, FileNotFoundError):
                    continue
            self.wait_for_processes(key, process, timeout)
        if process.poll() is None or next(self.managed_processes(key), None) is not None:
            raise RuntimeError(f"仍有本窗口启动的{LABELS[key]}进程未退出，请重试停止")
        with self.process_lock:
            self.processes.pop(key, None)
        self.log(f"停止本窗口启动的 {LABELS[key]}")

    def end_core(self):
        if not self.owned("core") or not self.owned("core_controller"):
            raise RuntimeError("结束巡检需由本窗口启动 Core 和仿真控制器")
        graph = self.require_graph()
        for name in (TRACKER + "/stop", CONTROLLER + "/hover"):
            if name not in graph.services:
                raise RuntimeError(f"等待服务 {name}")
        self.service(TRACKER + "/stop", timeout=3)
        self.service(CONTROLLER + "/hover", timeout=3)
        self.terminate("core")
        self.log("Core 巡检已结束，仿真控制器继续运行")

    def end_simulation(self):
        if not self.owned("world"):
            raise RuntimeError("直接结束仿真只适用于本窗口启动的 Gazebo / PX4 SITL")
        self.stop_simulation_processes(self.read_graph(), force=True)
        with self.samples_lock:
            self.samples.clear()
            self.fcu_seen = False
            self.mavros_ground_stop = False
            self.shutdown_landed = False
            self.shutdown_land_after = None
        self.reloc = None

    def stop(self, key):
        stopping_retained_controller = key == "core" and self.owned("core_controller")
        if not self.owned(key) and not stopping_retained_controller:
            if key == "localize":
                graph = self.require_graph()
                if self.active(key, graph):
                    raise RuntimeError("外部定位由原启动入口管理")
                self.reloc = None
                self.log("定位未运行")
                return
            if key == "master" and self.read_graph().online:
                raise RuntimeError("外部 ROS Master 由原终端管理")
            raise RuntimeError("该进程不是本窗口启动的")
        if key == "visualization":
            self.terminate(key)
            return
        if key == "master":
            for dependent in LABELS:
                if dependent != "master" and self.owned(dependent):
                    raise RuntimeError(f"请先停止 {LABELS[dependent]}")
            if self.read_graph().nodes - {"/sim_launcher", "/rosout"}:
                raise RuntimeError("仍有其他 ROS 节点连接，请先关闭这些节点")
            self.terminate(key)
            return
        graph = self.read_graph() if key == "world" else self.require_graph()
        for dependent in DEPENDENTS.get(key, ()):
            if self.active(dependent, graph):
                raise RuntimeError(f"请先关闭依赖项 {LABELS[dependent]}")
        if key != "recorder" and (key in CONTROL or self.fcu_seen):
            self.require_grounded_for_shutdown(graph)
        if key == "recorder":
            self.record("auto_record_stop")
            if self.recorder_dirty:
                raise RuntimeError("内存中有未保存航点。请先保存，或确认清空")
        self.terminate(key)
        if stopping_retained_controller:
            self.terminate("core_controller")
        if key == "mavros":
            self.mavros_ground_stop = True
        if key == "world":
            with self.samples_lock:
                self.mavros_ground_stop = False
                self.fcu_seen = False
                self.shutdown_landed = False
                self.shutdown_land_after = None
        if key == "localize":
            self.reloc = None

    def stop_simulation_processes(self, graph, *, force=False):
        keys = ("recorder", *CONTROL, "mapping", "localize", "relay", "mavros", "world")
        if not force and any(self.owned(key) for key in keys[1:]) and self.fcu_seen:
            self.require_grounded_for_shutdown(graph)
        # Preserve components attached from an external ROS launch.
        for key in keys[1:]:
            if self.owned(key):
                for dependent in DEPENDENTS.get(key, ()):
                    if self.active(dependent, graph) and not self.owned(dependent):
                        raise RuntimeError(f"{LABELS[dependent]}在窗口外启动，仍依赖 {LABELS[key]}")
        if self.owned("recorder"):
            if force:
                if self.recorder_dirty:
                    raise RuntimeError("内存中有未保存航点。请先保存，或确认清空")
                self.terminate("recorder")
            else:
                self.stop("recorder")
        for key in ("visualization", *keys[1:]):
            if self.owned(key):
                self.terminate(key)

    def close(self):
        self.stop_simulation_processes(self.read_graph())
        if self.owned("master"):
            others = self.read_graph().nodes - {"/sim_launcher", "/rosout"}
            if others:
                self.log("保留仍有外部节点连接的 ROS master")
            else:
                self.terminate("master")
        self.finished.set()
