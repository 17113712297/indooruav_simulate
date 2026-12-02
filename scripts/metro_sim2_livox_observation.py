#!/usr/bin/env python3
"""Run the shared Livox adapter with one diagnostic per Gazebo clock tick."""

from collections import deque
from pathlib import Path
import runpy
import threading
import time

from livox_ros_driver2.msg import CustomMsg
from rosgraph_msgs.msg import Clock
import roslib.packages
import rospkg
import rospy


class TfScanQueue:
    """Keep a short window of scans while localization catches up on exact TF."""

    def __init__(self):
        self._lock = threading.Lock()
        self._scans = deque(maxlen=6)
        self._clock = rospy.Time()
        self._last_scan = rospy.Time()

    def add(self, message, received):
        with self._lock:
            if not message.header.stamp.is_zero() and message.header.stamp > self._last_scan:
                self._scans.append((message, received))

    def take(self, now, steady, max_age_ns, can_transform):
        with self._lock:
            if now < self._clock:
                self._scans.clear()
                self._last_scan = rospy.Time()
            self._clock = now
            self._scans = deque(
                ((scan, received) for scan, received in self._scans
                 if steady - received <= .9 and now.to_nsec() - scan.header.stamp.to_nsec() <= max_age_ns),
                maxlen=6,
            )
            if now.is_zero():
                return None
            for scan, _ in reversed(self._scans):
                stamp = scan.header.stamp
                if stamp <= now and can_transform(stamp):
                    self._last_scan = stamp
                    self._scans = deque(((item, receipt) for item, receipt in self._scans
                                         if item.header.stamp > stamp), maxlen=6)
                    return scan
        return None


class TickStatusPublisher:
    def __init__(self, publisher):
        self._output = publisher
        self._lock = threading.Lock()
        self._pending = None
        self._last_stamp = None

    @staticmethod
    def _accepted(message):
        if len(message.status) != 1:
            return False
        fields = {item.key: item.value for item in message.status[0].values}
        return fields.get("sample_result") == "accepted" and fields.get("stream_state") == "receiving"

    def _flush(self):
        self._output.publish(self._pending)
        self._last_stamp = self._pending.header.stamp
        self._pending = None

    def publish(self, message):
        stamp = message.header.stamp
        with self._lock:
            if stamp.is_zero() or stamp == self._last_stamp:
                return
            if self._pending is not None:
                if stamp == self._pending.header.stamp:
                    # Keep the newest scan in this tick unless a source fault occurred.
                    if self._accepted(self._pending) or not self._accepted(message):
                        self._pending = message
                    return
                self._flush()
            self._pending = message

    def advance(self, message):
        with self._lock:
            if self._pending is not None and self._pending.header.stamp < message.clock:
                # The clock callback can be behind the adapter's own ROS clock.
                self._flush()


def load_livox_observation():
    package = "indooruav_avoidance"
    script = Path(rospkg.RosPack().get_path(package)) / "scripts/livox_observation.py"
    if not script.is_file():
        candidates = roslib.packages.find_node(package, script.name)
        if not candidates:
            raise RuntimeError(f"Cannot find {package}/{script.name}")
        script = Path(candidates[0])
    module = runpy.run_path(str(script))
    # Catkin devel relays can execute the source in a separate namespace.
    return module.get("LivoxObservation") or module["context"]["LivoxObservation"]


def main():
    rospy.init_node("livox_observation")

    class SimLivoxObservation(load_livox_observation()):
        def __init__(self, custom_msg):
            self._scan_queue = TfScanQueue()
            super().__init__(custom_msg)

        def observe(self, message):
            self._scan_queue.add(message, time.monotonic())

        def process_pending_scans(self):
            while not rospy.is_shutdown() and not self.stop.wait(.02):
                scan = self._scan_queue.take(
                    rospy.Time.now(), time.monotonic(), self.max_age_ns,
                    lambda stamp: self.buffer.can_transform(self.map_frame, self.expected_frame, stamp),
                )
                if scan is not None:
                    super().observe(scan)

        def run(self):
            worker = threading.Thread(target=self.process_pending_scans, daemon=True)
            worker.start()
            try:
                super().run()
            finally:
                self.stop.set()
                worker.join()

        def publish_status(self):
            # The shared adapter serializes this hook across its scan and heartbeat threads.
            if not isinstance(self.status, TickStatusPublisher):
                self.status = TickStatusPublisher(self.status)
                self._sim_clock = rospy.Subscriber("/clock", Clock, self.status.advance, queue_size=1)
            super().publish_status()

    SimLivoxObservation(CustomMsg).run()


if __name__ == "__main__":
    main()
