#!/usr/bin/env python3
"""Launcher checks that use ROS message types without a ROS master."""

import os
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import Mock
from xml.etree import ElementTree

import rospy
import yaml
from geometry_msgs.msg import Point
from mavros_msgs.msg import ExtendedState, State
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
import metro_sim2_core_bridge as bridge
from sim_launcher_runtime import CORE, DEFAULT_ROUTE, MANUAL_INPUT, RECORDER, SETPOINTS, RosGraph, Simulator, convert_map


class LauncherTests(unittest.TestCase):
    def setUp(self):
        self.sim = Simulator.__new__(Simulator)
        self.sim.owned = Mock(return_value=False)
        self.sim.log = Mock()
        self.sim.samples = {}
        self.sim.mavros_ground_stop = False
        self.sim.shutdown_landed = False
        self.sim.shutdown_land_after = None
        self.sim.fcu_seen = False
        self.sim.samples_lock = threading.Lock()
        self.sim.publisher_lock = threading.Lock()
        self.sim.avoidance_template = SCRIPTS.parent / "config/metro_sim2_forward_pause.yaml"
        self.sim.load_avoidance = Mock(return_value=({}, b""))

    def test_mutual_exclusion_and_stale_manual_input(self):
        graph = RosGraph(online=True, checked=time.monotonic(), velocity_frame="LOCAL_NED", launcher_subscribed=True,
                         nodes={"/controller_simulate_node"})
        self.sim.owned.side_effect = lambda key: key == "manual"
        self.sim.graph = graph
        self.sim.publisher = Mock()
        self.sim.publisher.get_num_connections.return_value = 1
        self.sim.offboard = Mock(return_value=True)
        self.sim.pose = Mock(return_value=Point())
        self.sim.manual_source = "map_odom"
        self.sim.reloc = True
        self.sim.reloc_check_time = time.monotonic()
        self.assertTrue(self.sim.flight_conflicts(graph, None))
        self.sim.set_manual(True)
        self.sim.adjust(0, 1, 0.2)
        self.sim.manual_tick()
        self.assertAlmostEqual(self.sim.publisher.publish.call_args[0][0].linear.x, 0.2)
        graph.nodes.add("/waypoint_tracker_node")
        self.sim.manual_tick()
        self.assertFalse(self.sim.manual_enabled)
        self.assertEqual(self.sim.publisher.publish.call_args[0][0].linear.x, 0.0)
        graph.nodes.remove("/waypoint_tracker_node")
        graph.publishers[SETPOINTS[0]] = ["/outside_controller"]
        self.assertFalse(self.sim.manual_ready())
        graph.publishers.clear()
        graph.publishers[MANUAL_INPUT] = ["/sim_launcher", "/outside_pilot"]
        self.assertFalse(self.sim.manual_ready())
        graph.publishers.clear()
        self.sim.set_manual(True)
        self.sim.adjust(1, 1, 0.2)
        self.sim.reloc_check_time -= 10
        self.sim.manual_tick()
        self.assertFalse(self.sim.manual_enabled)
        self.assertEqual(self.sim.velocity, (0.0, 0.0, 0.0, 0.0))
        self.sim.reloc_check_time = time.monotonic()
        self.sim.set_manual(True)
        self.assertEqual(self.sim.velocity, (0.0, 0.0, 0.0, 0.0))
        self.sim.offboard.return_value = False
        self.sim.manual_tick()
        self.assertFalse(self.sim.manual_enabled)

    def test_fresh_clock_and_latched_core_feedback(self):
        now = time.monotonic()
        msg = Odometry()
        msg.header.stamp = rospy.Time(4, 800000000)
        msg.header.frame_id = "map"
        msg.pose.pose.orientation.w = 1
        self.sim.samples = {"clock": (Clock(clock=rospy.Time(5)), now), "map_odom": (msg, now),
                            "core": (SimpleNamespace(data="Await"), now - 20)}
        self.assertIsNotNone(self.sim.pose("map_odom"))
        self.assertEqual(self.sim.core_state(RosGraph(publishers={CORE + "/state": ["core"]})).data, "Await")
        self.assertIsNone(self.sim.core_state(RosGraph()))
        self.sim.samples["clock"] = Clock(clock=rospy.Time(6)), now
        self.assertIsNone(self.sim.pose("map_odom"))
        self.sim.samples["clock"] = Clock(clock=rospy.Time(5)), now - 1
        self.assertIsNone(self.sim.pose("map_odom"))

    def test_avoidance_distinguishes_live_observation_and_latched_pause(self):
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
        from std_msgs.msg import String

        topic = "/indooruav/avoidance/forward_pause/status"
        graph = RosGraph(online=True, publishers={topic: ["/forward_obstacle_pause"]})
        self.sim.receive(Clock(rospy.Time(10)), "clock")

        def diagnostic(reason, valid, source="none"):
            snapshot = DiagnosticStatus(name="indooruav_avoidance/forward_pause",
                                        hardware_id="/forward_obstacle_pause", message=reason,
                                        values=[KeyValue("observation_valid", valid), KeyValue("obstacle_source", source)])
            message = DiagnosticArray(status=[snapshot])
            message.header.stamp = rospy.Time(10)
            self.sim.receive(message, "forward_pause")

        cruise, paused = String("Cruise"), String("Paused")
        self.sim.receive(cruise, "core")
        diagnostic("no_forward_hit_in_scan", "true")
        self.assertEqual(self.sim.forward_avoidance_status(graph, cruise), "当前观测未命中障碍")
        diagnostic("forward_obstacle", "true", "live")
        self.assertEqual(self.sim.forward_avoidance_status(graph, cruise), "检测到障碍 · 实时点云")
        diagnostic("forward_scan_tf_expired", "false", "live")
        self.assertIn("观测不可用", self.sim.forward_avoidance_status(graph, cruise))
        self.assertNotIn("因障碍暂停", self.sim.forward_avoidance_status(graph, paused))
        self.sim.receive(paused, "core")
        diagnostic("inactive", "false", "live")
        self.assertEqual(self.sim.forward_avoidance_status(graph, paused),
                         "因障碍暂停 · 触发依据为实时点云；当前障碍未确认")
        self.assertIn("因障碍暂停", self.sim.forward_avoidance_status(RosGraph(), paused))
        self.sim.receive(cruise, "core")
        self.assertIn("观测不可用", self.sim.forward_avoidance_status(RosGraph(), cruise))

    def test_return_stage_and_obstacle_pause_have_return_context(self):
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
        from std_msgs.msg import String
        from sim_launcher_gui import Launcher

        topic = "/indooruav/avoidance/forward_pause/status"
        graph = RosGraph(online=True, publishers={
            CORE + "/state": ["/indooruav_core"], CORE + "/cruise_stage": ["/indooruav_core"],
            topic: ["/forward_obstacle_pause"],
        })
        self.sim.owned.return_value = True
        gui = Launcher.__new__(Launcher)
        gui.sim = self.sim
        gui.core_status = Mock()
        gui.forward_avoidance = Mock()
        gui.resume_button = Mock()
        gui.return_button = Mock()
        returning, paused = String("Return"), String("Paused")
        self.sim.receive(Clock(rospy.Time(10)), "clock")
        self.sim.receive(returning, "core")
        self.sim.receive(String("ROOF_CRUISE"), "core_stage")

        def diagnostic(reason, direction, valid, source="none"):
            message = DiagnosticArray(status=[DiagnosticStatus(
                name="indooruav_avoidance/forward_pause", hardware_id="/forward_obstacle_pause",
                message=reason, values=[KeyValue("direction", direction), KeyValue("observation_valid", valid),
                                        KeyValue("obstacle_source", source)])])
            message.header.stamp = rospy.Time(10)
            self.sim.receive(message, "forward_pause")

        diagnostic("no_forward_hit_in_scan", "forward", "true")
        self.assertIn("观测不可用", self.sim.forward_avoidance_status(graph, returning))
        diagnostic("no_forward_hit_in_scan", "return", "true")
        gui.update_core_status(graph, returning)
        gui.core_status.set.assert_called_with("返航中（Return） · 车顶巡航")
        gui.forward_avoidance.set.assert_called_with("返航避障 · 当前观测未命中障碍")
        self.sim.receive(paused, "core")
        diagnostic("forward_obstacle_pause_accepted", "forward", "true", "live")
        self.assertIn("未记录障碍触发", self.sim.forward_avoidance_status(graph, paused))
        diagnostic("inactive", "return", "false", "memory")
        gui.update_core_status(graph, paused)
        gui.core_status.set.assert_called_with("返航暂停（Paused）")
        gui.forward_avoidance.set.assert_called_with("返航避障 · 因障碍暂停 · 触发依据为已记忆障碍；当前障碍未确认")
        gui.resume_button.state.assert_called_with(["disabled"])
        gui.return_button.state.assert_called_with(["!disabled"])
        gui.return_button.configure.assert_called_with(text="继续返航")

        self.sim.receive(String("Cruise"), "core")
        self.sim.receive(paused, "core")
        gui.update_core_status(graph, paused)
        gui.resume_button.state.assert_called_with(["!disabled"])
        gui.return_button.configure.assert_called_with(text="返航")
        self.assertIn("未记录障碍触发", self.sim.forward_avoidance_status(graph, paused))

    def test_reconnected_launcher_can_only_continue_return_via_return_service(self):
        from std_msgs.msg import String

        prefix = "/indooruav_core/state_machine_event/"
        graph = RosGraph(services={prefix + action: ["/indooruav_core"] for action in ("resume", "return")})
        self.sim.require_graph = Mock(return_value=graph)
        self.sim.require_control = Mock()
        self.sim.core_state = Mock(return_value=String("Paused"))
        self.sim.control_paths = {"core": ("metro_sim2.pcd", "route.yaml", .35, .2)}
        self.sim.require_localized = Mock()
        self.sim.offboard = Mock(return_value=True)
        self.sim.service = Mock()
        self.sim.receive(String("Paused"), "core")
        self.sim.receive(String('{"state":"PAUSED","index":5,"reverse":true}'), "tracker")
        with self.assertRaisesRegex(RuntimeError, "继续返航"):
            self.sim.flight_action("core", "resume")
        self.sim.service.assert_not_called()
        self.sim.flight_action("core", "return")
        self.sim.service.assert_called_once_with(prefix + "return", timeout=10)

    def test_return_uses_the_core_service_only_while_paused(self):
        from std_msgs.msg import String

        name = "/indooruav_core/state_machine_event/return"
        self.sim.require_graph = Mock(return_value=RosGraph(services={name: ["/indooruav_core"]}))
        self.sim.require_control = Mock()
        self.sim.core_state = Mock(return_value=String("Cruise"))
        self.sim.control_paths = {"core": ("metro_sim2.pcd", "route.yaml", .35, .2)}
        self.sim.require_localized = Mock()
        self.sim.offboard = Mock(return_value=True)
        self.sim.service = Mock()
        with self.assertRaisesRegex(RuntimeError, "Paused"):
            self.sim.flight_action("core", "return")
        self.sim.service.assert_not_called()
        self.sim.core_state.return_value = String("Paused")
        self.sim.flight_action("core", "return")
        self.sim.service.assert_called_once_with(name, timeout=10)

    def test_end_core_stops_tracking_and_keeps_its_hover_controller(self):
        from unittest.mock import call

        owned = {"core", "core_controller", "world"}
        self.sim.owned.side_effect = owned.__contains__
        tracker = "/indooruav_controller/waypoint_tracker/stop"
        hover = "/indooruav_controller/controller_simulate/hover"
        self.sim.require_graph = Mock(return_value=RosGraph(services={tracker: ["/waypoint_tracker_node"],
                                                                      hover: ["/controller_simulate_node"]}))
        self.sim.service = Mock()
        self.sim.terminate = Mock(side_effect=owned.remove)
        self.sim.require_grounded_for_shutdown = Mock(side_effect=AssertionError("landing gate invoked"))
        self.sim.end_core()
        self.assertEqual(self.sim.service.call_args_list, [call(tracker, timeout=3), call(hover, timeout=3)])
        self.sim.terminate.assert_called_once_with("core")
        self.assertEqual(owned, {"core_controller", "world"})

    def test_end_simulation_stops_owned_groups_without_touchdown_or_master(self):
        owned = {"master", "core", "core_controller", "mavros", "world"}
        self.sim.owned.side_effect = owned.__contains__
        self.sim.read_graph = Mock(return_value=RosGraph())
        self.sim.terminate = Mock(side_effect=owned.remove)
        self.sim.fcu_seen = True
        self.sim.require_grounded_for_shutdown = Mock(side_effect=AssertionError("landing gate invoked"))
        self.sim.end_simulation()
        self.assertEqual([entry.args[0] for entry in self.sim.terminate.call_args_list],
                         ["core", "core_controller", "mavros", "world"])
        self.assertEqual(owned, {"master"})

    def test_core_stage_follows_cruise_and_clears_when_core_leaves_it(self):
        from std_msgs.msg import String

        graph = RosGraph(publishers={CORE + "/state": ["/indooruav_core"],
                                     CORE + "/cruise_stage": ["/indooruav_core"]})
        self.sim.receive(String("Cruise"), "core")
        self.sim.receive(String("ASCENT"), "core_stage")
        self.assertEqual(self.sim.core_cruise_stage(graph), "ASCENT")
        self.sim.receive(String("ROOF_CRUISE"), "core_stage")
        self.assertEqual(self.sim.core_cruise_stage(graph), "ROOF_CRUISE")
        self.sim.receive(String("NONE"), "core_stage")
        self.assertIsNone(self.sim.core_cruise_stage(graph))
        self.sim.receive(String("DESCENT"), "core_stage")
        self.assertEqual(self.sim.core_cruise_stage(graph), "DESCENT")
        self.sim.receive(String("Paused"), "core")
        self.assertIsNone(self.sim.core_cruise_stage(graph))
        self.sim.receive(String("Cruise"), "core")
        self.assertIsNone(self.sim.core_cruise_stage(graph))
        self.sim.receive(String("DESCENT"), "core_stage")
        self.assertIsNone(self.sim.core_cruise_stage(RosGraph()))

    def test_world_requires_an_explicit_master_start(self):
        sim = self.sim
        sim.read_graph = Mock(return_value=RosGraph())
        sim.spawn = Mock()
        sim.ensure_master = Mock()
        with self.assertRaisesRegex(RuntimeError, "先启动 ROS Master"):
            sim.start("world")
        sim.spawn.assert_not_called()
        sim.ensure_master.assert_not_called()
        sim.start("master")
        sim.ensure_master.assert_called_once()

    def test_master_stop_leaves_external_master_and_blocks_running_world(self):
        self.sim.read_graph = Mock(return_value=RosGraph(online=True))
        self.sim.terminate = Mock()
        self.sim.owned.side_effect = lambda key: key == "world"
        with self.assertRaisesRegex(RuntimeError, "外部 ROS Master"):
            self.sim.stop("master")
        self.sim.owned.side_effect = lambda key: key in ("master", "world")
        with self.assertRaisesRegex(RuntimeError, "Gazebo"):
            self.sim.stop("master")
        self.sim.terminate.assert_not_called()

    def test_stale_gazebo_registration_does_not_look_like_external_world(self):
        self.sim.call_master = Mock(return_value=(
            [["/clock", ["/gazebo"]]], [], [["/gazebo/get_world_properties", ["/gazebo"]]]))
        self.sim.node_registration_is_stale = Mock(return_value=True)
        graph = self.sim.read_graph()
        self.assertTrue(graph.online)
        self.assertFalse(self.sim.active("world", graph))
        self.assertNotIn("/gazebo/get_world_properties", graph.services)

    def test_stale_localizer_and_rviz_do_not_block_localization(self):
        self.sim.call_master = Mock(return_value=(
            [["/Odometry_global", ["/localizer_node"]]],
            [["/livox/lidar", ["/localizer_node"]], ["/clock", ["/sim_launcher", "/rviz"]]],
            [["/slam_reloc_check", ["/localizer_node"]]],
        ))
        self.sim.node_registration_is_stale = Mock(return_value=True)
        graph = self.sim.read_graph()
        self.assertTrue(graph.online)
        self.assertTrue(graph.launcher_subscribed)
        self.assertFalse(self.sim.active("localize", graph))
        self.assertNotIn("/rviz", graph.nodes)
        self.assertNotIn("/slam_reloc_check", graph.services)
        self.assertNotIn("/Odometry_global", graph.publishers)

    def test_stop_of_already_exited_localizer_is_idempotent(self):
        self.sim.read_graph = self.sim.require_graph = Mock(return_value=RosGraph(online=True))
        self.sim.terminate = Mock()
        self.sim.stop("localize")
        self.sim.terminate.assert_not_called()
        self.sim.read_graph.return_value = RosGraph(online=True, nodes={"/localizer_node"})
        with self.assertRaisesRegex(RuntimeError, "外部定位"):
            self.sim.stop("localize")
        self.sim.terminate.assert_not_called()

    def test_world_stop_does_not_need_ros_graph_or_stop_master(self):
        self.sim.owned.side_effect = lambda key: key in ("world", "master")
        self.sim.read_graph = Mock(return_value=RosGraph())
        self.sim.terminate = Mock()
        self.sim.stop("world")
        self.sim.terminate.assert_called_once_with("world")

    def test_finished_world_leader_still_owns_escaped_child(self):
        import os
        import subprocess

        self.sim.owned = Simulator.owned.__get__(self.sim)
        self.sim.process_lock = threading.Lock()
        self.sim.process_owner = "metro-world-offline-test-" + str(os.getpid())
        leader = subprocess.Popen(["/bin/true"], start_new_session=True)
        leader.wait(timeout=2)
        env = {**os.environ, "INDOORUAV_SIM_OWNER": self.sim.process_owner + ":world"}
        child = subprocess.Popen(["/bin/sleep", "25"], start_new_session=True, env=env)
        external = subprocess.Popen(["/bin/sleep", "25"], start_new_session=True)
        self.sim.processes = {"world": leader}
        try:
            self.assertTrue(self.sim.active("world", RosGraph()))
            self.sim.terminate("world")
            child.wait(timeout=3)
            self.assertIsNone(external.poll())
            self.assertFalse(self.sim.active("world", RosGraph()))
        finally:
            for process in (child, external):
                if process.poll() is None:
                    process.terminate()
                    process.wait(timeout=3)

    def set_up_shutdown(self, *, own_world=True):
        owned = {"core", "mavros"} | ({"world"} if own_world else set())
        self.sim.process_lock = threading.Lock()
        self.sim.processes = {}
        self.sim.owned.side_effect = owned.__contains__
        self.sim.read_graph = self.sim.require_graph = Mock(return_value=RosGraph(online=True))
        self.sim.terminate = Mock()
        self.sim.finished = threading.Event()

    def publish_landing(self):
        stamp = rospy.Time(50)
        airborne = State(connected=True, armed=True, mode="OFFBOARD")
        airborne.header.stamp = stamp
        self.sim.receive(Clock(stamp), "clock")
        self.sim.receive(airborne, "state")
        ground = State(connected=True, armed=False, mode="AUTO.LAND")
        ground.header.stamp = stamp
        extended = ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND)
        extended.header.stamp = stamp
        self.sim.receive(ground, "state")
        self.sim.receive(extended, "extended")

    def age_ground_feedback(self):
        now = time.monotonic()
        for key in ("clock", "state", "extended"):
            if key in self.sim.samples:
                self.sim.samples[key] = self.sim.samples[key][0], now - 5.0

    def test_can_close_owned_simulation_after_confirmed_landing_feedback_expires(self):
        self.set_up_shutdown()
        self.publish_landing()
        self.age_ground_feedback()
        self.assertFalse(self.sim.grounded())
        self.sim.stop("core")
        self.sim.terminate.assert_called_once_with("core")
        self.sim.close()
        self.assertTrue(self.sim.finished.is_set())

    def test_cannot_close_with_only_stale_or_external_landing_feedback(self):
        self.set_up_shutdown(own_world=False)
        self.publish_landing()
        self.age_ground_feedback()
        with self.assertRaisesRegex(RuntimeError, "/clock.*extended_state"):
            self.sim.close()
        self.sim.terminate.assert_not_called()

    def test_rearm_and_clock_rollback_revoke_prior_landing_confirmation(self):
        self.set_up_shutdown()
        for event, key in ((State(connected=True, armed=True, mode="OFFBOARD"), "state"),
                           (Clock(rospy.Time(1)), "clock")):
            with self.subTest(key=key):
                self.publish_landing()
                self.sim.receive(event, key)
                self.age_ground_feedback()
                with self.assertRaises(RuntimeError):
                    self.sim.close()
        self.sim.terminate.assert_not_called()

    def test_localize_start_persists_selected_map_before_launch(self):
        with tempfile.TemporaryDirectory() as directory:
            localize = Path(directory)
            self.sim.paths = {"localize": localize}
            self.sim.maps = localize / "map3d"
            self.sim.maps.mkdir()
            chosen = "新图 #1.pcd"
            (self.sim.maps / chosen).touch()
            config = localize / "config/localize.yaml"
            config.parent.mkdir()
            before = (
                '# 实机定位配置\r\n'
                'localizer:\r\n'
                '  auto_reloc:\r\n'
                '    pcd_name: "old.pcd"  # 定位用地图\r\n'
                '    x: 2.5\r\n'
                '    yaw: 0.3\r\n'
                'other:\r\n'
                '  pcd_name: "old.pcd"\r\n'
            ).encode()
            config.write_bytes(before)
            self.sim.read_graph = Mock(return_value=RosGraph(online=True))
            self.sim.require_relay = Mock()
            self.sim.call_master = Mock(return_value="test-run-id")

            def spawn(key, command):
                self.assertEqual(key, "localize")
                saved = config.read_bytes()
                self.assertEqual(yaml.safe_load(saved)["localizer"]["auto_reloc"]["pcd_name"], chosen)
                self.assertEqual(saved, before.replace(b'"old.pcd"', f'"{chosen}"'.encode(), 1))
                self.assertEqual(command, ["roslaunch", "--wait", "--run_id", "test-run-id",
                                           "indooruav_localize", "localize.launch"])

            self.sim.spawn = Mock(side_effect=spawn)
            self.sim.start("localize", map_name=chosen)
            self.sim.spawn.assert_called_once()
            with self.assertRaisesRegex(ValueError, "找不到文件"):
                self.sim.start("localize", map_name="missing.pcd")
            self.sim.spawn.assert_called_once()
            self.assertEqual(yaml.safe_load(config.read_bytes())["localizer"]["auto_reloc"]["pcd_name"], chosen)

    def test_map_save_checks_basename_and_preserves_existing(self):
        with tempfile.TemporaryDirectory() as directory:
            self.sim.maps = Path(directory)
            self.sim.owned.return_value = True
            def save(service, request, timeout):
                self.assertEqual(service, "/save_map")
                self.assertEqual(Path(request["save_path"]).name, request["save_path"])
                (self.sim.maps / request["save_path"]).write_bytes(b"PCD")
                return {"status": 1}

            self.sim.service = Mock(side_effect=save)
            self.assertEqual(self.sim.save_map("recorded"), "recorded.pcd")
            self.assertEqual((self.sim.maps / "recorded.pcd").read_bytes(), b"PCD")
            self.assertEqual(list(self.sim.maps.iterdir()), [self.sim.maps / "recorded.pcd"])
            with self.assertRaises(RuntimeError):
                self.sim.save_map("recorded")
            self.sim.service.assert_called_once()
            with self.assertRaises(ValueError):
                self.sim.save_map("../outside")

    def test_legacy_record_save_and_stop_preserve_unsaved_check(self):
        self.sim.owned.side_effect = lambda key: key == "recorder"
        self.sim.require_graph = Mock(return_value=RosGraph(online=True))
        self.sim.require_localized = Mock()
        self.sim.recorder_dirty = False
        self.sim.recorder_auto = False
        self.sim.recorder_path = Path("route.yaml")
        self.sim.control_paths = {}
        self.sim.terminate = Mock()

        def legacy_trigger(name, request=None):
            self.assertIn(name, {
                RECORDER + "/record",
                RECORDER + "/auto_record_stop",
                RECORDER + "/save",
            }, "The legacy recorder only exposes Trigger services")
            return {"success": True, "message": "ok"}

        self.sim.service = legacy_trigger
        self.sim.record("record")
        with self.assertRaisesRegex(RuntimeError, "未保存航点"):
            self.sim.stop("recorder")
        self.sim.terminate.assert_not_called()
        self.sim.record("save")
        self.sim.stop("recorder")
        self.sim.terminate.assert_called_once_with("recorder")

    def test_recorder_sends_both_transition_kinds(self):
        self.sim.owned.return_value = True
        self.sim.require_graph = Mock(return_value=RosGraph(online=True))
        self.sim.require_localized = Mock()
        self.sim.service = Mock(return_value={"success": True})
        self.sim.recorder_dirty = False
        self.sim.record("record_transition", 1)
        self.sim.record("record_transition", 2)
        self.assertEqual([entry.args for entry in self.sim.service.call_args_list], [
            (RECORDER + "/record_transition", {"transition": 1, "has_pitch": False, "pitch": 0.0}),
            (RECORDER + "/record_transition", {"transition": 2, "has_pitch": False, "pitch": 0.0}),
        ])
        self.assertTrue(self.sim.recorder_dirty)
        self.assertEqual(self.sim.require_localized.call_count, 2)

    def test_recorder_rejects_an_existing_route(self):
        with tempfile.TemporaryDirectory() as directory:
            self.sim.routes = self.sim.maps = Path(directory)
            route = self.sim.routes / "existing.yaml"
            route.write_text("original", encoding="utf-8")
            (self.sim.maps / "map.pcd").touch()
            self.sim.read_graph = Mock(return_value=RosGraph(online=True))
            self.sim.require_localized = Mock()
            self.sim.spawn = Mock()
            with self.assertRaisesRegex(RuntimeError, "另取文件名"):
                self.sim.start("recorder", map_name="map.pcd", route_name=route.name)
            self.assertEqual(route.read_text(), "original")
            self.sim.spawn.assert_not_called()

    def test_core_passes_modes_and_scan_ascent_to_launch(self):
        with tempfile.TemporaryDirectory() as directory:
            self.sim.routes = self.sim.maps = self.sim.output = Path(directory)
            self.sim.paths = {"simulate": SCRIPTS.parent}
            route = self.sim.routes / "flight.yaml"
            route.write_text(OFFSET_ROUTE, encoding="utf-8")
            (self.sim.maps / "map.pcd").touch()
            self.sim.control_paths = {}
            self.sim.control_route_hashes = {}
            self.sim.grounded = Mock(return_value=True)
            self.sim.pose = Mock(return_value=Point())
            self.sim.require_localized = Mock()
            graph = RosGraph(velocity_frame="LOCAL_NED")

            from forward_pause_config import load_shared_settings

            shared_path = self.sim.output / "shared_avoidance.yaml"
            self.sim.load_avoidance.side_effect = lambda: load_shared_settings(shared_path)

            def command(modes, **overrides):
                shared_path.write_text(yaml.safe_dump({
                    "forward_pause_modes": dict(zip(("climb", "roof_cruise", "descend"), modes)),
                    **overrides,
                }), encoding="utf-8")
                return self.sim.control_command("core", graph, "map.pcd", route.name, "0.35", "0.20")

            all_off = command(("off", "off", "off"))
            self.assertIn("forward_detour_enabled:=false", all_off)
            self.assertFalse(any(arg.startswith("forward_obstacle_pause_config:=") for arg in all_off))
            for modes in (("hover_only", "off", "off"), ("stage_avoidance", "off", "off")):
                with self.assertRaisesRegex(RuntimeError, "分界"):
                    command(modes)
            with self.assertRaises(ValueError):
                command(("off", "off", "stage_avoidance"))
            points = yaml.safe_load(OFFSET_ROUTE)["waypoints"]
            points[0]["stop"] = True
            points[2].update(transition="start", stop=True)
            points[3].update(transition="end")
            points[4]["stop"] = True
            route.write_text(yaml.safe_dump({"waypoints": points}), encoding="utf-8")
            shared_policy = {
                "detour_scan_ascent": True,
                "detour_integration_roi": True,
                "sim_detour_choose_ascent_departure": True,
                "detour_ray_traverse_budget": 2400,
                "processing_budget_s": 0.17,
                "resolution_m": 0.12,
                "detour_keep_observed_clearance": True,
            }
            for modes, detour, ascent in (
                (("hover_only", "off", "hover_only"), "false", "false"),
                (("off", "stage_avoidance", "off"), "true", "false"),
                (("stage_avoidance", "off", "off"), "true", "true"),
                (("stage_avoidance", "hover_only", "off"), "true", "true"),
            ):
                with self.subTest(modes=modes):
                    launch = command(modes, **shared_policy)
                    self.assertIn(f"forward_detour_enabled:={detour}", launch)
                    self.assertIn(f"detour_scan_ascent:={ascent}", launch)
                    config = next(arg.split(":=", 1)[1] for arg in launch
                                  if arg.startswith("forward_obstacle_pause_config:="))
                    settings = yaml.safe_load(Path(config).read_text())
                    self.assertEqual(settings["forward_pause_modes"],
                                     dict(zip(("climb", "roof_cruise", "descend"), modes)))
                    self.assertEqual(settings["detour_ray_traverse_budget"], 2400)
                    self.assertEqual(settings["processing_budget_s"], 0.17)
                    self.assertEqual(settings["resolution_m"], 0.12)
                    self.assertIs(settings["detour_keep_observed_clearance"], True)
                    self.assertIs(settings["detour_integration_roi"], True)
                    self.assertIs(settings["sim_detour_choose_ascent_departure"], True)
            launch = command(("stage_avoidance", "off", "off"),
                             detour_scan_ascent=False, detour_ray_traverse_budget=0)
            self.assertIn("detour_scan_ascent:=false", launch)
            config = next(arg.split(":=", 1)[1] for arg in launch
                          if arg.startswith("forward_obstacle_pause_config:="))
            self.assertEqual(yaml.safe_load(Path(config).read_text())["detour_ray_traverse_budget"], 0)

    def test_current_build_detects_source_changes(self):
        with tempfile.TemporaryDirectory() as directory:
            self.sim.workspace = workspace = Path(directory)
            binary = workspace / "devel/lib/indooruav_waypoint/waypoint_tracker_node"
            binary.parent.mkdir(parents=True)
            source = workspace / "tracker.cpp"
            source.touch()
            binary.touch()
            binary.chmod(0o755)
            rules = workspace / "build/indooruav_waypoint/CMakeFiles/waypoint_tracker_node.dir/build.make"
            rules.parent.mkdir(parents=True)
            rules.write_text(f"{binary}: {source}\n\t@touch {binary}\n", encoding="utf-8")
            target = ("indooruav_waypoint", "waypoint_tracker_node", "indooruav_waypoint/waypoint_tracker_node")
            self.sim.require_current_build([target])
            newer_ns = binary.stat().st_mtime_ns + 1_000_000_000
            os.utime(source, ns=(newer_ns, newer_ns))
            with self.assertRaisesRegex(RuntimeError, "catkin_make"):
                self.sim.require_current_build([target])

    def test_control_uses_selected_route_start_and_speed(self):
        with tempfile.TemporaryDirectory() as directory:
            self.sim.routes = self.sim.maps = Path(directory)
            route = self.sim.routes / "offset.yaml"
            route.write_text(OFFSET_ROUTE, encoding="utf-8")
            (self.sim.maps / "map.pcd").touch()
            self.sim.control_paths = {}
            self.sim.control_route_hashes = {}
            self.sim.grounded = Mock(return_value=True)
            self.sim.pose = Mock(return_value=Point())
            self.sim.require_localized = Mock()
            command = self.sim.control_command("core", RosGraph(velocity_frame="LOCAL_NED"),
                                               "map.pcd", route.name, "0.44", "0.18")
            self.assertIn(f"waypoints:={route}", command)
            self.assertIn("start_x:=2.0", command)
            self.assertIn("start_y:=-3.0", command)
            self.assertIn("takeoff_altitude:=1.2", command)
            self.assertIn("xy_speed:=0.44", command)
            self.assertIn("z_speed:=0.18", command)
            self.sim.require_localized.assert_called_once()
            self.assertIn("yaw_speed_dps:=10.0", command)
            for key in ("core", "tracker"):
                with self.subTest(key=key):
                    graph = RosGraph(velocity_frame="LOCAL_NED")
                    command = self.sim.control_command(key, graph, "map.pcd", route.name, "0.44", "0.18", yaw="17.5")
                    self.assertIn("yaw_speed_dps:=17.5", command)
                    with self.assertRaisesRegex(ValueError, "航向角速度"):
                        self.sim.control_command(key, graph, "map.pcd", route.name, "0.44", "0.18", yaw="31")
            graph = RosGraph(nodes={"/controller_simulate_node"}, velocity_frame="LOCAL_NED")
            with self.assertRaises(RuntimeError):
                self.sim.control_command("tracker", graph, "map.pcd", route.name, "0.44", "0.18")


OFFSET_ROUTE = """
waypoints:
  - {x: 1, y: 1, z: 0.8, yaw_deg: 0, stop: false}
  - {x: 2, y: -3, z: 1.2, yaw_deg: 10, stop: true}
  - {x: 4, y: -4, z: 1.2, yaw_deg: 10, stop: false}
  - {x: 5, y: -4, z: 2.4, yaw_deg: 20, stop: true}
  - {x: 7, y: -5, z: 2.4, yaw_deg: 20, stop: false}
"""


class LegacyMapConversionTests(unittest.TestCase):
    def test_legacy_scripts_preserve_source_and_align_padded_image(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            scripts = root / "scripts"
            scripts.mkdir()
            output = root / "output"
            output.mkdir()
            pcd = root / "selected.pcd"
            pcd.write_bytes(b"selected PCD fixture")
            route = root / "route.yaml"
            source = "map3d_name: original\nwaypoints: [{x: 1, y: 1, z: 1, yaw_deg: 0, stop: true}]\n"
            route.write_text(source, encoding="utf-8")
            (scripts / "pcd_to_2d.py").write_text("""
from pathlib import Path
import sys
from PIL import Image
import yaml

_, argument = sys.argv
route = Path(argument)
data = yaml.safe_load(route.read_text())
base = Path(__file__).parent.parent
assert (base / 'map3d' / (data['map3d_name'] + '.pcd')).read_bytes() == b'selected PCD fixture'
out = base / 'map2d'
out.mkdir(exist_ok=True)
Image.new('RGB', (300, 200)).save(out / (route.stem + '.png'))
data.update(map2d_scale_x=0.02, map2d_scale_y=0.01,
            map2d_origin_px_x=100.0, map2d_origin_px_y=60.0, map2d_rotation_deg=0.0)
route.write_text(yaml.safe_dump(data))
""", encoding="utf-8")
            (scripts / "odometry_to_pixel_offline.py").write_text(r"""
from pathlib import Path
import sys
import yaml

_, argument, flag, output = sys.argv
assert flag == '--output'
data = yaml.safe_load(Path(argument).read_text())
wp = data['waypoints'][0]
px = data['map2d_origin_px_x'] + wp['x'] / data['map2d_scale_x']
py = data['map2d_origin_px_y'] - wp['y'] / data['map2d_scale_y']
Path(output).write_text(f'{{px: {px}, py: {py}}}\n')
""", encoding="utf-8")

            map2d, waypoint_pixels = root / "map2d", root / "waypoints_pixel"
            image, pixels, transform = convert_map(pcd, route, scripts, output, map2d, waypoint_pixels)
            self.assertEqual(transform, (0.02, 0.02, 100.0, 80.0, 0.0))
            self.assertEqual(image, map2d / "route.png")
            self.assertEqual(pixels, waypoint_pixels / "route_pixel.yaml")
            self.assertEqual(yaml.safe_load(pixels.read_text().strip()), {"px": 150.0, "py": 30.0})
            self.assertEqual(route.read_text(encoding="utf-8"), source)
            self.assertEqual(pcd.read_bytes(), b"selected PCD fixture")
            self.assertTrue(image.is_file())
            with self.assertRaises(FileExistsError):
                convert_map(pcd, route, scripts, output, map2d, waypoint_pixels)
            self.assertTrue(image.is_file())
            self.assertEqual(yaml.safe_load(pixels.read_text().strip()), {"px": 150.0, "py": 30.0})


class CoreRouteTests(unittest.TestCase):
    def test_offset_route_lands_at_last_stop(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "offset.yaml"
            path.write_text(OFFSET_ROUTE, encoding="utf-8")
            stops = bridge.route_stops(path)
        self.assertEqual(stops, [(2, -3, 1.2), (5, -4, 2.4)])
        core = bridge.MetroCoreBridge.__new__(bridge.MetroCoreBridge)
        core.lock = threading.Lock()
        core.stop_count = len(stops)
        core.first_stop, core.last_stop = stops
        core.phase = "Cruise"
        core._on_phase(SimpleNamespace(data="Land"))
        core._fresh = Mock(return_value=SimpleNamespace(connected=True, armed=True, mode=bridge.OFFBOARD))
        core._map_position = Mock(return_value=Point(x=0, y=0, z=1.2))
        self.assertFalse(core._ready_to_land())
        core._map_position.return_value = Point(x=5, y=-4, z=1.2)
        self.assertFalse(core._ready_to_land())
        core._map_position.return_value.z = 2.4
        self.assertTrue(core._ready_to_land())
        core._fresh.return_value = SimpleNamespace(data='{"state":"IDLE","total":3,"stop_total":2}')
        self.assertTrue(core._tracker_ready())
        core._on_phase(SimpleNamespace(data="Return"))
        core._on_phase(SimpleNamespace(data="Land"))
        core._on_phase(SimpleNamespace(data="Land"))
        self.assertEqual(core.landing_stop, stops[0])

    def test_forward_route_relay_normalizes_tracker_rotations(self):
        from copy import deepcopy
        from geometry_msgs.msg import PoseStamped
        from indooruav_avoidance.msg import RouteProgress

        relay = bridge.MetroCoreBridge.__new__(bridge.MetroCoreBridge)
        relay.forward_route = Mock()
        route = RouteProgress()
        route.header.stamp = rospy.Time(12, 50)
        route.odometry.header.stamp = rospy.Time(11, 900000000)
        route.odometry.header.frame_id = "map"
        route.odometry.child_frame_id = "body"
        route.odometry.pose.pose.position.x = 2.25
        route.odometry.pose.pose.orientation.z = 0.6 * 1.00000135
        route.odometry.pose.pose.orientation.w = 0.8 * 1.00000135
        waypoint = PoseStamped()
        waypoint.pose.orientation.w = 1.00000135
        route.effective_path.poses = [waypoint]
        route.task_id = "current-flight"
        route.segment_index = 5
        route.source_index = 6
        route.active = True
        route.policy_modes = "000"
        route._connection_header = {"callerid": "/outside_tracker"}
        relay._relay_forward_route(route)
        relay.forward_route.publish.assert_not_called()

        route._connection_header = {"callerid": "/waypoint_tracker_node"}
        expected = deepcopy(route)
        expected.odometry.pose.pose.orientation.z = 0.6
        expected.odometry.pose.pose.orientation.w = 0.8
        expected.effective_path.poses[0].pose.orientation.w = 1.0
        relay._relay_forward_route(route)
        relay.forward_route.publish.assert_called_once_with(expected)
        self.assertEqual(route.effective_path.poses[0].pose.orientation.w, 1.00000135)

        route.odometry.pose.pose.orientation.w = 0.5
        relay._relay_forward_route(route)
        relay.forward_route.publish.assert_called_once()

    def test_forward_tf_relay_preserves_exact_stamp_and_uses_localizer_only(self):
        from geometry_msgs.msg import TransformStamped
        from tf2_msgs.msg import TFMessage

        relay = bridge.MetroCoreBridge.__new__(bridge.MetroCoreBridge)
        relay.forward_tf = Mock()
        edge = TransformStamped()
        edge.header.frame_id = "map"
        edge.header.stamp = rospy.Time(11, 900000000)
        edge.child_frame_id = "local"
        edge.transform.translation.x = 2.25
        edge.transform.rotation.w = 1.00000135
        unrelated = TransformStamped()
        unrelated.header.frame_id = "world"
        unrelated.child_frame_id = "base_link"
        unrelated.transform.rotation.w = 1.0
        message = TFMessage([edge, unrelated])
        message._connection_header = {"callerid": "/gazebo"}
        relay._relay_forward_tf(message)
        relay.forward_tf.publish.assert_not_called()

        message._connection_header = {"callerid": "/localizer_node"}
        relay._relay_forward_tf(message)
        output = relay.forward_tf.publish.call_args.args[0]
        self.assertEqual(len(output.transforms), 1)
        self.assertEqual(output.transforms[0].header, edge.header)
        self.assertEqual(output.transforms[0].child_frame_id, edge.child_frame_id)
        self.assertEqual(output.transforms[0].transform.translation, edge.transform.translation)
        self.assertEqual(output.transforms[0].transform.rotation.w, 1.0)
        self.assertEqual(edge.transform.rotation.w, 1.00000135)

    def test_default_route_and_launch_start_match_fangz1(self):
        waypoint = SCRIPTS.parents[1] / "indooruav_waypoint/waypoints/fangz1.yaml"
        stops = bridge.route_stops(waypoint)
        self.assertEqual(len(stops), 12)
        self.assertEqual(stops[0], (0.106, 0.060, 2.274))
        self.assertEqual(stops[-1], (0.198, -0.738, 2.111))
        self.assertEqual(DEFAULT_ROUTE, waypoint.name)
        for name in ("metro_sim2_waypoint_tracking.launch", "metro_sim2_core.launch"):
            with self.subTest(launch=name):
                launch = ElementTree.parse(SCRIPTS.parent / "launch" / name)
                defaults = {arg.attrib["name"]: arg.attrib["default"]
                            for arg in launch.findall("arg") if "default" in arg.attrib}
                self.assertEqual(Path(defaults["waypoints"]).name, waypoint.name)
                self.assertEqual(tuple(float(defaults[key]) for key in
                                       ("start_x", "start_y", "takeoff_altitude")), stops[0])


class MetroLivoxScanTests(unittest.TestCase):
    def test_snapshot_preserves_header_and_replaces_gazebo_synthetic_point_times(self):
        from livox_ros_driver2.msg import CustomMsg, CustomPoint
        from metro_sim2_livox_scan import publish_snapshot

        stamp = rospy.Time(42, 50)
        message = CustomMsg(timebase=9, point_num=2,
                            points=[CustomPoint(x=1.0), CustomPoint(x=-2.0, offset_time=119995000)])
        message.header.stamp = stamp
        message.header.frame_id = "livox"
        replies = []
        publisher = SimpleNamespace(publish=replies.append)
        message._connection_header = {"callerid": "/other"}
        publish_snapshot(message, publisher)
        self.assertEqual(replies, [])
        message._connection_header = {"callerid": "/gazebo"}
        publish_snapshot(message, publisher)
        self.assertEqual(len(replies), 1)
        scan = replies[0]
        self.assertEqual(scan.header.stamp, stamp)
        self.assertEqual(scan.header.frame_id, "livox")
        self.assertEqual(scan.timebase, stamp.to_nsec())
        self.assertEqual([(point.x, point.offset_time) for point in scan.points], [(1.0, 0), (-2.0, 0)])


class CruiseSpeedPreferencesTests(unittest.TestCase):
    def test_new_launcher_recovers_last_valid_speeds(self):
        from sim_launcher_runtime import load_cruise_speeds, save_cruise_speeds

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / ".cruise-speeds.yaml"
            self.assertEqual(load_cruise_speeds(path), (0.35, 0.20, 10.0))
            path.write_text("xy: 0.82\nz: 0.47\n")
            self.assertEqual(load_cruise_speeds(path), (0.82, 0.47, 10.0))
            save_cruise_speeds(path, "0.82", "0.47", "17.5")
            self.assertEqual(load_cruise_speeds(path), (0.82, 0.47, 17.5))
            save_cruise_speeds(path, "0.", "0.40", "0.5")
            self.assertEqual(load_cruise_speeds(path), (0.82, 0.40, 17.5))
            save_cruise_speeds(path, "1.1", "NaN", "NaN")
            self.assertEqual(load_cruise_speeds(path), (0.82, 0.40, 17.5))


class MetroVisualizationTests(unittest.TestCase):
    def test_standalone_view_shows_hover_and_detour_topics(self):
        config = yaml.safe_load((SCRIPTS.parent / "config/metro_avoidance.rviz").read_text())
        manager = config["Visualization Manager"]
        self.assertEqual(manager["Global Options"]["Fixed Frame"], "map")
        displays = {item.get("Topic", item.get("Marker Topic")): item for item in manager["Displays"]}
        self.assertEqual(set(displays), {
            "/body_cloud",
            "/indooruav/avoidance/forward_pause/obstacle_points",
            "/indooruav/avoidance/forward_pause/remembered_obstacles",
            "/indooruav/avoidance/forward_pause/route_corridor",
            "/indooruav/avoidance/forward_pause/inflated_body",
            "/indooruav/avoidance/forward_detour/obstacle_points",
            "/indooruav/avoidance/forward_detour/remembered_obstacles",
            "/indooruav/avoidance/forward_detour/route_corridor",
            "/indooruav/avoidance/forward_detour/inflated_body",
        })
        for topic, display in displays.items():
            expected = "rviz/Marker" if topic.endswith(("route_corridor", "inflated_body")) else "rviz/PointCloud2"
            self.assertEqual(display["Class"], expected)
            self.assertTrue(display["Enabled"])

    def test_viewer_has_separate_node_name_and_stops_without_flight_checks(self):
        sim = Simulator.__new__(Simulator)
        sim.paths = {"simulate": SCRIPTS.parent}
        sim.read_graph = Mock(return_value=RosGraph(online=True, nodes={"/rviz"}))
        sim.owned = Mock(return_value=False)
        sim.spawn = Mock()
        sim.start("visualization")
        key, command = sim.spawn.call_args.args
        self.assertEqual(key, "visualization")
        self.assertEqual(command[-1], "__name:=metro_avoidance_rviz")
        sim.owned.return_value = True
        sim.terminate = Mock()
        sim.require_graph = Mock(side_effect=AssertionError("viewer stop must not depend on ROS"))
        sim.require_grounded_for_shutdown = Mock(side_effect=AssertionError("viewer stop must not check landing"))
        sim.stop("visualization")
        sim.terminate.assert_called_once_with("visualization")


class SharedAvoidanceConfigTests(unittest.TestCase):
    shared = ("# 配置说明\n"
              "forward_pause_modes:\n  climb: \"off\"  # 爬升\n  roof_cruise: hover_only\n  descend: \"off\"\n"
              "forward_pause_forward_margin_m: 0.0\nforward_pause_side_margin_m: 0.33  # 保留注释\n"
              "forward_pause_observation_distance_m: 7.0\nforward_pause_memory_confirm_scans: 3\n"
              "sensor_frame: real_lidar\nrisk_latency_s: -1.0\n"
              "max_source_age_s: 0.9\nmax_range_m: 12.0\nmax_cells: 123456\nheartbeat_timeout_s: 0.81\n")

    def test_merge_uses_shared_modes_and_memory_with_gazebo_calibration(self):
        from forward_pause_config import load_shared_settings, simulation_settings

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "spatial_observation.yaml"
            path.write_text(self.shared, encoding="utf-8")
            settings, _ = load_shared_settings(path)
            result = simulation_settings(SCRIPTS.parent / "config/metro_sim2_forward_pause.yaml", settings)
            self.assertEqual(result["forward_pause_modes"]["roof_cruise"], "hover_only")
            self.assertEqual(result["forward_pause_observation_distance_m"], 7.0)
            self.assertEqual(result["forward_pause_memory_confirm_scans"], 3)
            self.assertEqual(result["sensor_frame"], "livox")
            self.assertEqual(result["risk_latency_s"], 0.5)
            self.assertEqual(result["max_source_age_s"], 0.9)
            self.assertEqual(result["max_range_m"], 12.0)
            self.assertEqual(result["max_cells"], 123456)
            self.assertEqual(result["heartbeat_timeout_s"], 0.81)

    def test_visualization_flags_are_copied_from_shared_config(self):
        from forward_pause_config import load_shared_settings, simulation_settings

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "spatial_observation.yaml"
            path.write_text(self.shared + "forward_pause_visualization:\n  route_corridor: false\n", encoding="utf-8")
            settings, _ = load_shared_settings(path)
            result = simulation_settings(SCRIPTS.parent / "config/metro_sim2_forward_pause.yaml", settings)
            self.assertEqual(result["forward_pause_visualization"], {
                "live_points": True, "remembered_points": True, "route_corridor": False, "inflated_body": True,
            })

    def test_save_preserves_comments_and_rejects_concurrent_edit(self):
        from forward_pause_config import load_shared_settings, save_shared_settings

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "spatial_observation.yaml"
            path.write_text(self.shared, encoding="utf-8")
            settings, snapshot = load_shared_settings(path)
            settings["forward_pause_modes"]["climb"] = "hover_only"
            settings["forward_pause_side_margin_m"] = 0.41
            save_shared_settings(path, settings, snapshot)
            text = path.read_text(encoding="utf-8")
            self.assertIn('climb: "hover_only"  # 爬升', text)
            self.assertIn("forward_pause_side_margin_m: 0.41  # 保留注释", text)
            self.assertIn("sensor_frame: real_lidar\n", text)
            self.assertIn("risk_latency_s: -1.0\n", text)
            with self.assertRaisesRegex(RuntimeError, "配置已变化"):
                save_shared_settings(path, settings, snapshot)
            self.assertEqual(path.read_text(encoding="utf-8"), text)

    def test_rejects_noninteger_confirmation_and_invalid_observation_range(self):
        from forward_pause_config import load_shared_settings, simulation_settings, validate_settings

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "spatial_observation.yaml"
            path.write_text(self.shared, encoding="utf-8")
            settings, _ = load_shared_settings(path)
            with self.assertRaisesRegex(ValueError, "确认帧数"):
                validate_settings({**settings, "forward_pause_memory_confirm_scans": 3.5})
            with self.assertRaisesRegex(ValueError, "停车走廊"):
                simulation_settings(SCRIPTS.parent / "config/metro_sim2_forward_pause.yaml",
                                    {**settings, "forward_pause_observation_distance_m": 1.0})


class MetroLivoxPairingTests(unittest.TestCase):
    def test_waits_for_exact_scan_stamp_without_retimestamping(self):
        from livox_ros_driver2.msg import CustomMsg
        from metro_sim2_livox_observation import TfScanQueue

        scans = TfScanQueue()
        first, second = CustomMsg(), CustomMsg()
        first.header.stamp = rospy.Time(10)
        second.header.stamp = rospy.Time(10, 100000000)
        scans.add(first, 20.0)
        self.assertIsNone(scans.take(rospy.Time(10, 100000000), 20.2, 500000000, lambda stamp: False))
        scans.add(second, 20.3)
        result = scans.take(rospy.Time(10, 200000000), 20.48, 500000000,
                            lambda stamp: stamp == rospy.Time(10))
        self.assertIs(result, first)
        self.assertEqual(result.header.stamp, rospy.Time(10))
        self.assertIs(scans.take(rospy.Time(10, 300000000), 20.75, 500000000, lambda stamp: True), second)

    def test_expired_scans_and_pre_reset_scans_cannot_be_released(self):
        from livox_ros_driver2.msg import CustomMsg
        from metro_sim2_livox_observation import TfScanQueue

        scans = TfScanQueue()
        frame = CustomMsg()
        frame.header.stamp = rospy.Time(10)
        scans.add(frame, 20.)
        self.assertIsNone(scans.take(rospy.Time(10, 600000000), 20.2, 500000000, lambda stamp: True))
        fresh_stamp = CustomMsg()
        fresh_stamp.header.stamp = rospy.Time(10, 550000000)
        scans.add(fresh_stamp, 21.)
        self.assertIsNone(scans.take(rospy.Time(10, 600000000), 22.0, 500000000, lambda stamp: True))
        scans.add(frame, 22.)
        self.assertIsNone(scans.take(rospy.Time(10), 22.1, 500000000, lambda stamp: True))
        self.assertIsNone(scans.take(rospy.Time(10, 100000000), 22.2, 500000000, lambda stamp: True))


class MetroLivoxStatusTests(unittest.TestCase):
    @staticmethod
    def diagnostic(stamp, scan_stamp, result="accepted", stream="receiving"):
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
        from std_msgs.msg import Header

        values = [KeyValue("source_stamp_ns", str(scan_stamp)), KeyValue("sample_result", result),
                  KeyValue("stream_state", stream)]
        return DiagnosticArray(header=Header(stamp=rospy.Time(stamp)),
                               status=[DiagnosticStatus(level=1, values=values)])

    def test_newest_accepted_scan_in_one_tick_keeps_its_original_times(self):
        from metro_sim2_livox_observation import TickStatusPublisher

        received = []
        output = TickStatusPublisher(SimpleNamespace(publish=received.append))
        output.publish(self.diagnostic(10, 9100))
        output.advance(Clock(rospy.Time(9)))  # older clock delivery does not close tick 10
        output.publish(self.diagnostic(10, 9500))
        output.advance(Clock(rospy.Time(10)))
        self.assertEqual(received, [])
        output.advance(Clock(rospy.Time(11)))
        output.publish(self.diagnostic(10, 9600))  # delayed duplicate for an already sent tick
        output.advance(Clock(rospy.Time(12)))
        self.assertEqual(len(received), 1)
        self.assertEqual(received[0].header.stamp, rospy.Time(10))
        self.assertEqual(received[0].status[0].values[0].value, "9500")

    def test_same_tick_source_fault_and_actual_clock_rollback_stay_visible(self):
        from metro_sim2_livox_observation import TickStatusPublisher

        received = []
        output = TickStatusPublisher(SimpleNamespace(publish=received.append))
        output.publish(self.diagnostic(10, 9000, "source_changed"))
        output.publish(self.diagnostic(10, 9500))
        output.advance(Clock(rospy.Time(11)))
        output.publish(self.diagnostic(8, 7500, stream="input_stale"))
        output.advance(Clock(rospy.Time(9)))
        self.assertEqual([msg.header.stamp.to_sec() for msg in received], [10.0, 8.0])
        self.assertEqual(received[0].status[0].values[1].value, "source_changed")
        self.assertEqual(received[1].status[0].values[2].value, "input_stale")


class StopActionAckTests(unittest.TestCase):
    def test_only_valid_stop_requests_are_acknowledged_with_their_sequence(self):
        from std_msgs.msg import String
        from metro_sim_stop_action_ack import acknowledge_stop_action

        replies = []
        publisher = SimpleNamespace(publish=replies.append)
        for data in (
            "37,3,5,1,-40.0",
            "18,4",
            "19,3,4,2,-40.0",
            "20,3,4,1,nan",
            "-1,3,4,1,0",
            "4294967296,3,4,1,0",
            "21,0,4,1,0",
            "22,3,-4,1,0",
            "4294967295,1,0,0,0.0",
            "0,1,0,0,0.0",
        ):
            acknowledge_stop_action(String(data), publisher)

        self.assertEqual([message.data for message in replies], [37, 4294967295, 0])


if __name__ == "__main__":
    unittest.main()
