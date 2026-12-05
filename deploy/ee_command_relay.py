#!/usr/bin/env python3
"""robot_runtime /ee/command -> ZMQ for fullbody_node --source ee (fullbody/ee_source.py). Robot, ROS 2 Foxy.

    source ~/robot_runtime/scripts/runtime-env.sh
    python3 -u deploy/ee_command_relay.py [--bind tcp://127.0.0.1:5593]
    (deploy/xr_fullbody_robot.sh ee starts it in its own tmux session, with the node)

Subscribes /ee/command (robot_runtime_interfaces/EECommand, what flux_dex3 publishes) and forwards every valid
message as one ZMQ frame (xr_camera_teleop/fullbody/ee_wire.py) on a bound PUB socket. No limits, no motor topic, no
timing logic: the node judges staleness by the receive time stamped here, so a stopped relay or a silent model looks
the same to it (hold, then STANDBY). Invalid messages (frame_id, NaN, quaternion) are dropped and counted.

Single writer: with SONIC in control, SONIC is the only /lowcmd and dex3/*/cmd writer; ee_runtime may run (it
publishes /ee/state for the model) only with its motor output disabled (enabled:=false). The relay watches /ee/status:
once ee_runtime reports `enabled: true` it stops forwarding for good (the node holds, then goes to STANDBY: SONIC's own
arms) and says so every status period; restart the relay after disabling ee_runtime. (ee_runtime itself refuses to
enable while another lowcmd stream is active; this is the second lock.)

Python 3.8, stdlib + rclpy + pyzmq (robot_runtime's requirements-foxy.txt), no numpy.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from xr_camera_teleop.fullbody import ee_wire  # noqa: E402  (stdlib only)


class Relay:
    """The relay without ROS: `on_command` / `on_status` take EECommand / EEStatus-shaped objects, `send` gets the
    frames to publish."""

    def __init__(self, send, clock=time.time):
        self.send, self.clock = send, clock
        self.forwarded = 0
        self.dropped = 0
        self.blocked = 0
        self.last_error = ""
        self.ee_runtime_enabled = False      # latched: ee_runtime reported motor output enabled
        self.status_seen = 0

    def on_status(self, msg):
        self.status_seen += 1
        if bool(getattr(msg, "enabled", False)):
            self.ee_runtime_enabled = True

    def on_command(self, msg):
        if self.ee_runtime_enabled:
            self.blocked += 1
            return None
        try:
            frame = ee_wire.encode(ee_wire.from_ros(msg, self.forwarded + 1, self.clock()))
        except ee_wire.EEWireError as e:
            self.dropped += 1
            self.last_error = str(e)
            return None
        self.send(frame)
        self.forwarded += 1
        return frame

    def report(self) -> str:
        s = "forwarded %d, dropped %d%s; ee_runtime status seen %d" % (
            self.forwarded, self.dropped, " (last: %s)" % self.last_error if self.last_error else "",
            self.status_seen)
        if self.ee_runtime_enabled:
            s += ("; BLOCKED %d: ee_runtime reported motor output ENABLED (two lowcmd writers with SONIC). "
                  "Disable it (ros2 service call /ee/set_enabled std_srvs/srv/SetBool '{data: false}') and restart "
                  "this relay." % self.blocked)
        return s


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bind", default=ee_wire.DEFAULT_ADDR, help="PUB address (default %(default)s)")
    ap.add_argument("--topic", default="/ee/command")
    ap.add_argument("--status-topic", default="/ee/status", help="ee_runtime status (single-writer lock)")
    ap.add_argument("--status-period", type=float, default=5.0)
    a = ap.parse_args(argv)

    import rclpy
    import zmq
    from rclpy.node import Node
    from robot_runtime_interfaces.msg import EECommand, EEStatus

    pub = zmq.Context.instance().socket(zmq.PUB)
    pub.setsockopt(zmq.LINGER, 0)
    pub.setsockopt(zmq.SNDHWM, 4)
    pub.bind(a.bind)
    relay = Relay(pub.send)

    rclpy.init()
    node = Node("ee_command_relay")

    def on_status(msg):
        was = relay.ee_runtime_enabled
        relay.on_status(msg)
        if relay.ee_runtime_enabled and not was:
            node.get_logger().error("ee_runtime motor output ENABLED: forwarding stopped. " + relay.report())

    def report():
        line = relay.report()
        if relay.ee_runtime_enabled:
            node.get_logger().error(line)
        else:
            node.get_logger().info(line)

    node.create_subscription(EECommand, a.topic, relay.on_command, 10)
    node.create_subscription(EEStatus, a.status_topic, on_status, 10)
    node.create_timer(a.status_period, report)
    node.get_logger().info("%s -> %s (single-writer lock on %s)" % (a.topic, a.bind, a.status_topic))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        report()
        node.destroy_node()
        rclpy.try_shutdown() if hasattr(rclpy, "try_shutdown") else rclpy.shutdown()
        pub.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
