#!/usr/bin/env python3
"""ros_graph.py OUT.json [seconds]: who publishes and subscribes to what in this ROS domain, for analyze_radio.py.

Per topic, every publisher and subscription with its program (the first 12 bytes of its GID: the DDS participant, one per process),
whether it is reliable, its node, and whether it is transient local. A topic that comes over the radio is sent once to every
program that subscribes to it, and acknowledged by those that subscribe reliably to a reliable publisher (at every message when
the publisher is transient local, else once per history depth). drones_postflight.yml runs this on the laptop and on every drone
while the stacks still run; it waits [seconds] (3) for discovery, and it subscribes to nothing.
"""
import json
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy


def main():
    rclpy.init()
    node = rclpy.create_node("radio_graph_snapshot")
    end = time.time() + (float(sys.argv[2]) if len(sys.argv) > 2 else 3.0)
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    def endpoints(infos):
        return [["".join("%02x" % b for b in list(i.endpoint_gid)[:12]), i.qos_profile.reliability == ReliabilityPolicy.RELIABLE,
                 i.node_namespace.rstrip("/") + "/" + i.node_name, i.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL]
                for i in infos]

    topics = {}
    for name, _ in node.get_topic_names_and_types():
        topics[name] = {"pub": endpoints(node.get_publishers_info_by_topic(name)),
                        "sub": endpoints(node.get_subscriptions_info_by_topic(name))}
    with open(sys.argv[1], "w") as f:
        json.dump({"time": time.time(), "topics": topics}, f)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
