#!/usr/bin/env python3
"""Launcher checks that use ROS message types without a ROS master."""

from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import sys
import unittest
from unittest.mock import Mock

import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
import metro_sim2_core_bridge as bridge
from sim_launcher_runtime import CORE, MANUAL_INPUT, SETPOINTS, RosGraph, Simulator


class LauncherTests(unittest.TestCase):
    def setUp(self):
        self.sim = Simulator.__new__(Simulator)
        self.sim.owned = Mock(return_value=False)
        self.sim.log = Mock()
        self.sim.samples = {}
        self.sim.mavros_ground_stop = False
        self.sim.samples_lock = threading.Lock()
        self.sim.publisher_lock = threading.Lock()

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

    def test_unsaved_recording_blocks_stop(self):
        self.sim.owned.side_effect = lambda key: key == "recorder"
        self.sim.require_graph = Mock(return_value=RosGraph(online=True))
        self.sim.record = Mock()
        self.sim.record_state = Mock(return_value={"revision": "changed", "waypoint_count": 2})
        self.sim.recorder_saved_revision = "last-save"
        self.sim.terminate = Mock()
        with self.assertRaises(RuntimeError):
            self.sim.stop("recorder")
        self.sim.terminate.assert_not_called()
        self.sim.record_state.return_value["revision"] = "last-save"
        self.sim.stop("recorder")
        self.sim.terminate.assert_called_once_with("recorder")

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

    def test_existing_metro_route_is_three_stops(self):
        waypoint = SCRIPTS.parents[1] / "indooruav_waypoint/waypoints/metro_sim2_north_corridor.yaml"
        stops = bridge.route_stops(waypoint)
        self.assertEqual(len(stops), 3)
        self.assertEqual(stops[0], (0, 0, 1.8))
        self.assertEqual(stops[-1], (0, 0, 1.8))


if __name__ == "__main__":
    unittest.main()
