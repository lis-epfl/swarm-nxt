#!/usr/bin/env python3
"""ros_graph.py OUT.json [least seconds] [most seconds]: who publishes and subscribes to what in this ROS domain, for analyze_radio.py.

Per topic, every publisher and subscription with its program (the first 12 bytes of its GID: the DDS participant, one per process),
whether it is reliable, its node, and whether it is transient local. A topic that comes over the radio is sent once to every
program that subscribes to it, and acknowledged by those that subscribe reliably to a reliable publisher (at every message when
the publisher is transient local, else once per history depth). drones_postflight.yml runs this on the laptop and on every drone
while the stacks still run; it subscribes to nothing.

Discovery takes longer on a busy drone, so the list is taken when it has stopped changing: after at least [least] seconds (3),
once the number of publishers and subscriptions has stood still for 2 s and every one of them has its node, and after [most]
seconds (12) whatever it looks like then. (A fixed 3 s gave nxt6 a list without its recorder's 82 subscriptions on 8 Dec 2026,
while nxt3's was complete.) "waited" and "unnamed" in the file say how it ended.
"""
import json
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

SETTLED = 2.0       # seconds without a change before the list is taken
UNNAMED = "_NODE_NAME_UNKNOWN_"     # the node of a publisher or subscription whose program is not fully discovered yet


def endpoints(infos):
    return [["".join("%02x" % b for b in list(i.endpoint_gid)[:12]), i.qos_profile.reliability == ReliabilityPolicy.RELIABLE,
             i.node_namespace.rstrip("/") + "/" + i.node_name, i.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL]
            for i in infos]


def snapshot(node):
    return {name: {"pub": endpoints(node.get_publishers_info_by_topic(name)),
                   "sub": endpoints(node.get_subscriptions_info_by_topic(name))}
            for name, _ in node.get_topic_names_and_types()}


def main():
    least = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0
    most = float(sys.argv[3]) if len(sys.argv) > 3 else 12.0
    rclpy.init()
    node = rclpy.create_node("radio_graph_snapshot")
    start = time.time()
    seen, since = None, start
    while True:
        end = time.time() + 0.5
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        topics = snapshot(node)
        every = [x for e in topics.values() for x in e["pub"] + e["sub"]]
        key = (len(every), sum(1 for x in every if UNNAMED in x[2]))
        now = time.time()
        if key != seen:
            seen, since = key, now
        if now - start >= most or (now - start >= least and now - since >= SETTLED and key[1] == 0):
            break
    with open(sys.argv[1], "w") as f:
        json.dump({"time": now, "waited": round(now - start, 1), "unnamed": key[1], "topics": topics}, f)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
