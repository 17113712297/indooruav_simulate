#!/usr/bin/env python3
"""Run the shared Livox adapter with one diagnostic per Gazebo clock tick."""

from pathlib import Path
import runpy
import threading

from livox_ros_driver2.msg import CustomMsg
from rosgraph_msgs.msg import Clock
import roslib.packages
import rospkg
import rospy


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
        def publish_status(self):
            # The shared adapter serializes this hook across its scan and heartbeat threads.
            if not isinstance(self.status, TickStatusPublisher):
                self.status = TickStatusPublisher(self.status)
                self._sim_clock = rospy.Subscriber("/clock", Clock, self.status.advance, queue_size=1)
            super().publish_status()

    SimLivoxObservation(CustomMsg).run()


if __name__ == "__main__":
    main()
