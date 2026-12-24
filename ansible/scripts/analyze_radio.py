#!/usr/bin/env python3
"""Radio traffic of each drone in flight, for analyze_logs.py (drones_postflight.yml).

Two views of the same link, per drone:
  measured  the kernel's counters of the drone's network interface, which the launch file logs once a second
            (radio/net_dev.log): everything the link carried, whatever sent it.
  counted   what the bridged topics account for, by part of the stack. Every topic of the bridge configs the flight ran with
            is taken (radio/bridge_config.yaml of each drone, copied by its launch file; host/radio/bridge_config.yaml of the
            laptop, copied by drones_postflight.yml): its messages from the recordings (the sending drone's bag; for the laptop's
            topics the receiving drone's bag; relloc's datagrams from the receiving drone's dump), once for every program that
            subscribes to it on the other side (radio/graph.json: the subscriptions of every topic with their program and
            reliability, taken by drones_postflight.yml while the stacks still ran). Fast DDS sends each subscribing program
            its own copy of a packet (one copy, however many subscriptions the program has), and a topic nothing subscribes to
            is not sent at all. With a radio domain (radio_domain in group_vars/all) only the bridges meet, so a message goes out
            once for every machine on which something subscribes to it: the pairs of export and import are found in the configs.
A bridged topic that cannot be counted is named under the table: nothing that can use the radio is left out silently, and what
the counters saw beyond the count (discovery, clock sync, ssh) is the "not counted" row.

Sizes: Fast DDS 2.6 over UDP, measured on 8 Dec 2026 on a virtual Ethernet link between two network namespaces, with the link's own
counters: the publisher (alone, and behind the real domain_bridge) on one side, one to three subscribing programs on the other,
100 to 1284 B messages at 10 to 480 Hz. A message is one packet of message + 100 B (RTPS 72, UDP 8, IP 20) per subscribing
program (16 B less with two programs or more: the packets then name no destination), and the interface counts 14 B of Ethernet
header on top of each packet. A program that subscribes reliably to a reliable
publisher acknowledges (a 92 B packet going back) when the publisher asks for it with a heartbeat (32 B on a data packet), and the
publisher asks when its history is full. A volatile publisher, as every reliable topic of the fleet has, empties its history at each
acknowledgement, so it asks once per history depth + 1 messages (depth 10, domain_bridge's default: 21.7 acknowledgements a second
at 240 Hz, 2.7 at 30 Hz, 0.9 at 10 Hz; depth 100: 2.3 at 240 Hz). A transient local publisher, or one with a depth of 1, asks at
every message: one acknowledgement per message, up to 120 a second.

A second table, TRAJECTORIES BETWEEN DRONES, counts what each drone's planner received of the others' trajectories (traj_full, or
traj_relloc for a drone it places through relloc), without recording them: each planner logs one latency per trajectory it takes from each other drone (planner_logs/
com_latency_<its agent id>.csv, a line per other agent id in order, written when the planner stops), and each drone's bag holds
the trajectories it sent (its own topic, recorded on the drone). The recorder's copy of another drone's trajectory would only
tell what the recorder received: it is a copy of its own on the radio. How a drone placed each other one (16 Dec 2026: room, relloc or
none) is in its swarm_tf_node summaries, recorded once a second (/<drone>/swarm_tf/links, a local topic): a drone it does not place
(none) is left out of the table, and for one it places through relloc the planner only takes what came while relloc held it.

    python3 analyze_radio.py <consolidated log folder>
"""
import glob
import math
import os
import re
import sys

import numpy as np

RTPS, RTPS_HEARTBEAT, UDP, IP, ETH = 72, 32, 8, 20, 14
RTPS_DESTINATION = 16           # of RTPS: the destination, named only when a single program subscribes
ACK = 64 + UDP + IP + ETH       # one acknowledgement on the link
ACK_MAX = 120.0                 # acknowledgements a second, at most, per subscribing program
ACK_DELAY = 0.005               # a subscriber answers a heartbeat after 5 ms; the data packets of that time carry one too
BRIDGE_DEPTH = 10               # the history depth domain_bridge publishes with when the topic's entry gives none
FRAGMENT = 1480                 # IP payload of one fragment (MTU 1500)
ARRAY_MSG = 16                  # std_msgs/UInt8MultiArray around relloc's datagram: encapsulation, empty layout, length

PARTS = ["relloc", "poses between drones", "planner", "MPC", "PX4 telemetry", "stack status", "mocap", "commands",
         "/tf from the laptop", "other bridged topics"]


def part_of(topic):
    if topic.startswith("/relloc/"):
        return "relloc"
    if topic.startswith("/swarm_pose/"):
        return "poses between drones"
    if topic == "/tf":
        return "/tf from the laptop"
    if "/optitrack_multiplexer_node/rigid_body/" in topic:
        return "mocap"
    if re.search(r"/(takeoff|land|arm|kill|goals|goal|start_planning|stop_planning)$|/fmu/in/|/mpc_controller/enable$", topic):
        return "commands"
    if re.match(r"/agent_\d+/", topic):
        return "planner"
    if "/mpc_controller/" in topic:
        return "MPC"
    if "/fmu/out/" in topic:
        return "PX4 telemetry"
    if re.search(r"/manager/state$|/latency_checker/heartbeat$|/drone_health$", topic):
        return "stack status"
    return "other bridged topics"


def on_link(n, programs=1):
    """(bytes, packets) of one copy of messages of n bytes (array) on the link, as the interface counts them, when this many
    programs subscribe to them on the other side."""
    ip = np.asarray(n, float) + RTPS - (RTPS_DESTINATION if programs > 1 else 0) + UDP
    k = np.maximum(1, np.ceil(ip / FRAGMENT))
    return ip + k * (IP + ETH), k


# ---------------------------------------------------------------- the files
def read_bridge(path):
    """The entries of a domain_bridge config, a topic that is listed twice (one entry per destination) twice:
    [{'topic', 'as' (its name on the other side), 'from', 'to' (domains), 'reliable', 'durable' (transient local; both None: as the
    publisher), 'depth' (of the history the bridge publishes with)}], or None."""
    import yaml
    try:
        with open(path) as f:
            node = yaml.compose(f.read())
        top = {k.value: v for k, v in node.value}
        base = {k: int(top[k].value) for k in ("from_domain", "to_domain") if k in top}
        out = []
        for k, v in top["topics"].value:
            opt = {a.value: b for a, b in v.value} if isinstance(v, yaml.MappingNode) else {}
            qos = {a.value: b.value for a, b in opt["qos"].value} if "qos" in opt else {}
            name = k.value if k.value.startswith("/") else "/" + k.value
            there = opt["remap"].value if "remap" in opt else name
            out.append({"topic": name, "as": there if there.startswith("/") else "/" + there,
                        "from": int(opt["from_domain"].value) if "from_domain" in opt else base.get("from_domain"),
                        "to": int(opt["to_domain"].value) if "to_domain" in opt else base.get("to_domain"),
                        "reliable": {"reliable": True, "best_effort": False}.get(qos.get("reliability")),
                        "durable": {"transient_local": True, "volatile": False}.get(qos.get("durability")),
                        "depth": int(qos["depth"]) if str(qos.get("depth", "")).isdigit() else BRIDGE_DEPTH})
        return out
    except Exception:
        return None


def through_radio_domain(entries, machines):
    """The entries (read_bridge's, with their owner) as sender -> receiver pairs. A domain that is no machine's own (machines) and that
    entries lead into and out of is a radio domain: what one machine exports into it and another imports from it becomes one entry
    marked 'single' (one subscriber on the radio, the other machine's bridge, however many programs it feeds there). Entries that go
    straight into a machine's domain stay as they are."""
    radio = {e["to"] for e in entries} & {e["from"] for e in entries} - set(machines)
    if not radio:
        return entries
    out = [e for e in entries if e["from"] not in radio and e["to"] not in radio]
    exports = {}
    for e in entries:
        if e["to"] in radio:
            exports.setdefault((e["to"], e["as"]), []).append(e)
    for i in entries:
        if i["from"] in radio:
            for e in exports.get((i["from"], i["topic"]), []):
                if e["from"] != i["to"]:
                    out.append(dict(e, **{"as": i["as"], "to": i["to"], "single": True}))
    return out


NO_TOPIC = (0, 0, None, False, 0, None)


def read_graph(path):
    """{topic: (programs that subscribe, how many of them reliably, whether a publisher offers it reliably (None without one),
    whether the recorder is one of the subscribers, publishers, whether a publisher offers it transient local (None when the file
    does not say))} of a graph.json, or None without one (or of a stack that was not running: nothing subscribed to anything)."""
    import json
    try:
        with open(path) as f:
            topics = json.load(f)["topics"]
        out = {}
        for name, e in topics.items():
            programs = {x[0] for x in e["sub"]}
            out[name] = (len(programs), len({x[0] for x in e["sub"] if x[1]}), any(x[1] for x in e["pub"]) if e["pub"] else None,
                         any("rosbag2_recorder" in str(x[2]) for x in e["sub"]), len(e["pub"]),
                         any(x[3] for x in e["pub"]) if e["pub"] and all(len(x) > 3 for x in e["pub"]) else None)
        return out if any(v[0] for v in out.values()) else None
    except Exception:
        return None


def graph_unnamed(path):
    """Publishers and subscriptions of a graph.json whose node was not known yet: the snapshot was taken before discovery had
    finished, and what it lists can be short of what subscribed. 0 without the file."""
    import json
    try:
        with open(path) as f:
            topics = json.load(f)["topics"]
        return sum(1 for e in topics.values() for x in e["pub"] + e["sub"] if "_NODE_NAME_UNKNOWN_" in str(x[2]))
    except Exception:
        return 0


def read_meta(drone_dir):
    """{topic: (reliable, transient local)} of the bag's metadata: what was recorded, and how its publisher offered it."""
    import yaml
    try:
        with open(os.path.join(drone_dir, "bag", "metadata.yaml")) as f:
            info = yaml.safe_load(f)["rosbag2_bagfile_information"]
        return {t["topic_metadata"]["name"]: tuple(bool(re.search(k + r":\s*1\b", str(t["topic_metadata"].get("offered_qos_profiles", ""))))
                                                   for k in ("reliability", "durability"))
                for t in info.get("topics_with_message_count", [])}
    except Exception:
        return {}


def read_sizes(drone_dir, topics):
    """{topic: (times, sizes)} of the bag's messages on these topics; nothing is decoded."""
    from mcap.reader import make_reader
    out = {t: ([], []) for t in topics}
    if not topics:
        return {}
    for path in sorted(glob.glob(os.path.join(drone_dir, "bag", "*.mcap"))):
        try:
            with open(path, "rb") as f:
                for _, ch, m in make_reader(f).iter_messages(topics=sorted(topics)):
                    o = out[ch.topic]
                    o[0].append(m.log_time * 1e-9)
                    o[1].append(len(m.data))
        except Exception:
            continue                                  # a file cut short: what was read stays
    return {t: (np.array(a), np.array(b, float)) for t, (a, b) in out.items()}


def read_counters(path):
    """(interface, [[t, rx bytes, rx packets, rx errors + drops, tx bytes, tx packets, tx errors + drops]]) of the interface the
    drone's default route uses (without one: the interface that carried most), or None."""
    try:
        with open(path) as f:
            lines = f.read().splitlines()
    except OSError:
        return None
    route, rows = None, {}
    for line in lines:
        if line.startswith("#"):
            m = re.search(r"default route: (\S+)", line)
            route = m.group(1) if m else route
            continue
        f = line.split()
        if len(f) != 10:
            continue
        try:
            v = [float(x) for x in [f[0]] + f[2:]]
        except ValueError:
            continue
        rows.setdefault(f[1], []).append([v[0], v[1], v[2], v[3] + v[4], v[5], v[6], v[7] + v[8]])
    rows = {k: np.array(v) for k, v in rows.items() if len(v) > 2}
    if not rows:
        return None
    if route not in rows:
        route = max(rows, key=lambda k: (rows[k][-1, 1] - rows[k][0, 1]) + (rows[k][-1, 4] - rows[k][0, 4]))
    return route, rows[route]


def relloc_received(drone_dir):
    """[(time, topic or None, bytes)] of every datagram relloc took off its transport, from its RX dump; None without one."""
    import analyze_relloc
    try:
        dumps = analyze_relloc.read_dumps(drone_dir)["rx"]
    except Exception:
        return None
    if not dumps:
        return None
    out = []
    for _, records, _ in dumps:
        for r in records:
            for t, src, g in (r.get("rx", ()) if isinstance(r, dict) else ()):
                out.append((t, src[1] if isinstance(src, tuple) and len(src) > 1 and isinstance(src[1], str) else None, len(g)))
    return out


# ---------------------------------------------------------------- the count
class Tally:
    """Per part of the stack and second of the drone's flight: bytes and packets sent and received."""

    def __init__(self, window):
        self.t0, self.t1 = window
        self.n = max(1, int(math.ceil(self.t1 - self.t0)))
        self.acc = {}

    def bins(self, t):
        ok = (t >= self.t0) & (t < self.t1)
        return ok, np.minimum((t[ok] - self.t0).astype(int), self.n - 1)

    def add(self, part, t, nbytes, packets, sent):
        a = self.acc.setdefault(part, np.zeros((self.n, 4)))
        ok, i = self.bins(t)
        np.add.at(a[:, 0 if sent else 2], i, np.broadcast_to(nbytes, t.shape)[ok])
        np.add.at(a[:, 1 if sent else 3], i, np.broadcast_to(packets, t.shape)[ok])

    def add_reliable(self, part, t, subscribers, sent, history, every):
        """What reliability adds to the messages at times t, which this drone sends (sent) or receives, per program that subscribes
        to them reliably: the acknowledgements, which go the other way, and the heartbeats that ask for them, on the data packets.
        The publisher asks at every message (every: transient local, or a history of one), else once per history + 1 messages."""
        a = self.acc.setdefault(part, np.zeros((self.n, 4)))
        _, i = self.bins(t)
        rate = np.bincount(i, minlength=self.n).astype(float)
        acks = subscribers * np.minimum(rate if every else rate / (history + 1.0), ACK_MAX)
        beats = subscribers * rate if every else acks * (1.0 + rate * ACK_DELAY)
        a[:, 0 if sent else 2] += beats * RTPS_HEARTBEAT
        a[:, 2 if sent else 0] += acks * ACK
        a[:, 3 if sent else 1] += acks


def analyse(log_dir):
    """Everything print_tables shows, or None when the logs hold nothing to show."""
    import analyze_vio
    log_dir = str(log_dir)
    drones, notes = {}, []
    for d in sorted(glob.glob(os.path.join(log_dir, "*", ""))):
        name = os.path.basename(os.path.normpath(d))
        num = re.search(r"(\d+)$", name)
        if name == "host" or num is None or not glob.glob(os.path.join(d, "bag", "*.mcap")):
            continue
        try:
            window = analyze_vio.flight_window(analyze_vio.read_bag(d, name))
        except Exception:
            window = None
        drones[name] = {"dir": d, "num": int(num.group(1)), "window": window, "meta": read_meta(d),
                        "bridge": read_bridge(os.path.join(d, "radio", "bridge_config.yaml")),
                        "graph": read_graph(os.path.join(d, "radio", "graph.json")),
                        "counters": read_counters(os.path.join(d, "radio", "net_dev.log"))}
    flown = {k: v for k, v in drones.items() if v["window"] is not None}
    if not flown or not any(v["bridge"] is not None or v["counters"] is not None for v in flown.values()):
        return None                                   # no flight, or logs from before the launch file kept these files
    host = {"bridge": read_bridge(os.path.join(log_dir, "host", "radio", "bridge_config.yaml")),
            "graph": read_graph(os.path.join(log_dir, "host", "radio", "graph.json"))}
    by_num = {v["num"]: k for k, v in drones.items()}
    by_num[0] = "host"
    for who, path in [(k, os.path.join(v["dir"], "radio", "graph.json")) for k, v in flown.items()] + [("the laptop", os.path.join(log_dir, "host", "radio", "graph.json"))]:
        if graph_unnamed(path):
            notes.append("%s: %d publishers and subscriptions of its snapshot have no node yet (taken before discovery had finished): "
                         "subscribers can be missing from it, and what is counted towards it can be low" % (who, graph_unnamed(path)))
    tally = {k: Tally(v["window"]) for k, v in flown.items()}

    entries = [dict(e, owner=k) for k, v in drones.items() for e in (v["bridge"] or [])]
    entries += [dict(e, owner="host") for e in (host["bridge"] or [])]
    entries = through_radio_domain(entries, by_num)
    for k, v in flown.items():
        if v["bridge"] is None:
            notes.append("%s: no radio/bridge_config.yaml in its logs, what it sends through its bridge is not counted" % k)
    if host["bridge"] is None:
        notes.append("no host/radio/bridge_config.yaml: what the laptop sends to the drones (mocap, commands) is not counted")

    # the bag topics to read: a drone's own topics in its bag, the laptop's topics in the bag of the drone that receives them
    want = {k: set() for k in drones}
    for e in entries:
        src, dst = by_num.get(e["from"]), by_num.get(e["to"])
        if part_of(e["topic"]) == "relloc":
            continue
        if src in drones:
            want[src].add(e["topic"])
        elif src == "host" and dst in drones:
            want[dst].add(e["as"])
    sizes = {k: read_sizes(drones[k]["dir"], want[k]) for k in drones}

    unknown_subscribers, idle, uncounted = set(), {}, set()
    for e in entries:
        src, dst = by_num.get(e["from"]), by_num.get(e["to"])
        part = part_of(e["as"])
        if part == "relloc" or src is None or dst is None or (src not in flown and dst not in flown):
            continue
        bag, name = (src, e["topic"]) if src != "host" else (dst, e["as"])
        t, n = sizes[bag].get(name, (np.array([]), np.array([])))
        there = (drones[bag]["graph"] or {}).get(name, NO_TOPIC)
        if drones[bag]["graph"] is not None and there[4] == 0 and len(t) == 0:
            continue                                  # nothing publishes it: nothing to send
        recorded = name in drones[bag]["meta"] or len(t) > 0 or there[3]     # in the bag, or would be if it were published
        graph = host["graph"] if dst == "host" else drones[dst]["graph"]
        reliable, durable = (x if x is not None else y for x, y in zip((e["reliable"], e["durable"]), drones[bag]["meta"].get(name, (False, False))))
        if graph is not None:
            copies, acked, offered = graph.get(e["as"], NO_TOPIC)[:3]
            acked = acked if (reliable if offered is None else offered) else 0
            if e["durable"] is None and graph.get(e["as"], NO_TOPIC)[5] is not None:
                durable = graph[e["as"]][5]           # as the bridge's publisher on that side offers it
        else:
            # Without the graph of the receiving side: one program uses the topic, and on a drone its recorder is a second one when
            # the bag has the topic; all acknowledge a reliable topic. A pose of another drone is read in the VIO world between
            # two relloc drones, else in the room by a drone with depth.
            unknown_subscribers.add("the laptop" if dst == "host" else dst)
            if dst == "host":
                copies = 1
            elif part == "poses between drones":
                both = all(os.path.isdir(os.path.join(drones[x]["dir"], "relloc")) for x in (src, dst))
                depth = any(x.startswith("/depth/") for x in drones[dst]["meta"])
                copies = int(both if "/vio/" in e["topic"] else (depth and not both))
            else:
                copies = 1 + int(e["as"] in drones[dst]["meta"])
            acked = copies if reliable else 0
        if e.get("single"):                           # the receiving machine's bridge is the only subscriber on the radio
            copies, acked = min(copies, 1), min(copies, 1) if reliable else 0
        where = "%s -> %s" % (src.replace("host", "laptop"), dst.replace("host", "laptop"))
        if copies == 0:
            # Offered and not sent. For the laptop it is worth saying what one subscriber (RViz) would put on the radio; between
            # drones it is the rule (of a drone's two pose topics another drone reads one at most).
            if dst == "host" and len(t) and src in flown:
                b, k = on_link(n)
                ok, _ = tally[src].bins(t)
                o = idle.setdefault(src, [set(), 0.0, 0.0])
                o[0].add(e["as"].rsplit("/", 1)[-1])
                o[1] += b[ok].sum() / tally[src].n
                o[2] += k[ok].sum() / tally[src].n
            continue
        if not recorded:
            uncounted.add("%s (%s)" % (e["as"], where))
            continue
        b, k = on_link(n, copies)
        for who, sent in ((src, True), (dst, False)):
            if who in flown:
                tally[who].add(part, t, copies * b, copies * k, sent)
                if acked:
                    tally[who].add_reliable(part, t, acked, sent, e["depth"], durable or e["depth"] <= 1)

    # relloc: exactly what its subscription received, whatever the transport; the sender from the topic's name
    for k, v in drones.items():
        if not os.path.isdir(os.path.join(v["dir"], "relloc")):
            continue
        got = relloc_received(v["dir"])
        if got is None:
            notes.append("%s: no relloc RX dump, relloc's datagrams to it are not counted" % k)
            continue
        if not got:
            continue
        t = np.array([g[0] for g in got])
        b, p = on_link(np.array([g[2] for g in got], float) + ARRAY_MSG)
        if k in flown:
            tally[k].add("relloc", t, b, p, False)
        sender = np.array([int(m.group(1)) if g[1] and (m := re.search(r"/d(\d+)$", g[1])) else -1 for g in got])
        for num in set(sender.tolist()):
            who = by_num.get(num)
            if who in flown:
                tally[who].add("relloc", t[sender == num], b[sender == num], p[sender == num], True)

    rows = []
    for k in sorted(flown, key=lambda x: drones[x]["num"]):
        acc, n = tally[k].acc, tally[k].n
        total = np.zeros((n, 4))
        for part in PARTS:
            if part in acc and acc[part].any():
                rows.append((k, part, acc[part]))
                total += acc[part]
        measured = None
        c = drones[k]["counters"]
        if c is not None:
            iface, a = c
            mid = 0.5 * (a[1:, 0] + a[:-1, 0])
            dt = np.diff(a[:, 0])
            d = np.diff(a[:, 1:], axis=0)
            ok = (mid >= tally[k].t0) & (mid < tally[k].t1) & (dt > 0.2) & (dt < 5.0) & (d >= 0).all(axis=1)
            if ok.sum() >= 3:
                r = d[ok] / dt[ok, None]              # per second: rx bytes, rx packets, rx errors, tx bytes, tx packets, tx errors
                measured = np.stack([r[:, 3], r[:, 4], r[:, 0], r[:, 1]], 1)
                rows.insert(len(rows) - sum(1 for x in rows if x[0] == k), (k, "measured (%s)" % iface, measured))
                bad = d[ok][:, [2, 5]].sum(0)
                if bad.any():
                    notes.append("%s: %s counted %d packets in error or dropped on reception, %d on sending" % (k, iface, bad[0], bad[1]))
        rows.append((k, "counted", total))
        if measured is not None:
            rows.append((k, "not counted", measured.mean(0) - total.mean(0)))
        elif drones[k]["counters"] is None:
            notes.append("%s: no radio/net_dev.log, nothing measured" % k)
    return {"rows": rows, "notes": notes, "idle": idle, "uncounted": sorted(uncounted), "unknown": sorted(unknown_subscribers),
            "graph_time": host["graph"] is not None}


def _cells(a):
    if a.ndim == 1:                                   # a difference of means: one figure per column
        return ["%.2f" % (8e-6 * a[0]), "%.0f" % a[1], "%.2f" % (8e-6 * a[2]), "%.0f" % a[3]]
    out = []
    for b, p in ((0, 1), (2, 3)):
        m = 8e-6 * a[:, b]
        out += ["%.2f / %.2f / %.2f" % (m.mean(), np.median(m), m.max()), "%.0f / %.0f" % (a[:, p].mean(), a[:, p].max())]
    return out


def print_tables(log_dir):
    """Print the radio table of one consolidated log folder. Returns the number of drones in it."""
    import analyze_vio
    res = analyse(log_dir)
    if res is None:
        return 0
    rows, last = [], None
    for drone, part, a in res["rows"]:
        rows.append([drone if drone != last else "", part] + _cells(a))
        last = drone
    notes = ["per second of the flight: Mbit/s mean / median / max, packets/s mean / max; not counted = measured - counted (means)",
             "measured = the counters of the drone's network interface, once a second: everything on the link",
             "counted = every bridged topic, a copy per program that subscribes to it on the other side (with a radio domain: per machine), headers and the "
             "acknowledgements of reliable topics included (analyze_radio.py); relloc from its dumps"]
    for drone, (names, mbit, pkts) in sorted(res["idle"].items()):
        notes.append("%s: not on the radio, nothing on the laptop subscribed to them: %s; one subscriber (RViz) would add %.2f Mbit/s, "
                     "%.0f packets/s" % (drone, ", ".join(sorted(names)), 8e-6 * mbit, pkts))
    if res["uncounted"]:
        notes.append("subscribed but not recorded, so not counted: " + ", ".join(res["uncounted"]))
    if res["unknown"]:
        notes.append("no radio/graph.json for %s: counted with one subscribing program per topic, and the recorder for a topic its "
                     "bag holds" % ", ".join(res["unknown"]))
    elif res["graph_time"]:
        notes.append("the laptop's subscriptions are those at postflight (RViz open then counts, opened and closed before it does not)")
    import textwrap
    analyze_vio.table("RADIO TRAFFIC (in flight)", ["Drone", "part", "sends Mbit/s", "packets/s", "receives Mbit/s", "packets/s"], rows,
                      [line for n in notes for line in textwrap.wrap(n, 150)])
    for n in res["notes"]:
        print("  ! " + n)
    return len({r[0] for r in res["rows"]})


# ---------------------------------------------------------------- trajectories between drones
def _own_traj_sent(drone_dir, agent):
    """(trajectories this drone's planner published, as agent_<agent>/traj_full in its bag; time of the bag's first message), from the
    files' summaries (a file without one, cut short, is read through as far as it goes); (None, None) without a bag."""
    from mcap.reader import make_reader
    paths = sorted(glob.glob(os.path.join(drone_dir, "bag", "*.mcap")))
    if not paths:
        return None, None
    topic, n, start = "/agent_%d/traj_full" % agent, 0, None
    for path in paths:
        with open(path, "rb") as f:
            try:
                s = make_reader(f).get_summary()
            except Exception:
                s = None
            t0 = None
            if s is not None and s.statistics is not None:
                n += sum(s.statistics.channel_message_counts.get(i, 0) for i, ch in s.channels.items() if ch.topic == topic)
                t0 = s.statistics.message_start_time * 1e-9 if s.statistics.message_count else None
            else:
                f.seek(0)
                try:
                    for _, _, m in make_reader(f).iter_messages(topics=[topic]):
                        n += 1
                        t0 = m.log_time * 1e-9 if t0 is None else t0
                except Exception:
                    pass
            if t0 is not None:
                start = t0 if start is None else min(start, t0)
    return n, start


def _planner_log(drone_dir, agent=None):
    """(agent id, com_latency file) of the drone's planner log: the file of this agent id when it is given, else the newest (files
    of another id are left from earlier runs); (None, None) without one."""
    found = [(int(m.group(1)), f) for f in glob.glob(os.path.join(drone_dir, "planner_logs", "com_latency_*.csv"))
             if (m := re.search(r"com_latency_(\d+)\.csv$", f))]
    if agent is not None:
        found = [x for x in found if x[0] == agent]
    return max(found, key=lambda x: os.path.getmtime(x[1])) if found else (None, None)


def peer_modes(drone_dir, name):
    """{other drone's number: (how this drone placed it: "room", "relloc" or "none", the share of its summaries in which relloc held
    it, for relloc)} from the drone's swarm_tf_node summaries (/<name>/swarm_tf/links, one a second); {} without them (a run before
    16 Dec 2026: every drone placed in the room)."""
    import json
    import struct
    from mcap.reader import make_reader
    topic, n, held, modes = "/%s/swarm_tf/links" % name, 0, {}, {}
    for path in sorted(glob.glob(os.path.join(drone_dir, "bag", "*.mcap"))):
        try:
            with open(path, "rb") as f:
                for _, _, m in make_reader(f).iter_messages(topics=[topic]):
                    size = struct.unpack_from("<I" if m.data[1] == 1 else ">I", m.data, 4)[0]   # CDR: encapsulation, length with its NUL
                    d = json.loads(bytes(m.data[8:8 + size - 1]).decode())
                    n += 1
                    for k, live in d.get("relloc", {}).items():
                        modes[int(k)] = "relloc"
                        held[int(k)] = held.get(int(k), 0) + (1 if live else 0)
                    modes.update({int(k): "room" for k in d.get("room", [])})
                    modes.update({int(k): "none" for k in d.get("none", [])})
        except Exception:
            continue
    return {k: (v, held.get(k, 0) / n if v == "relloc" and n else None) for k, v in modes.items()}


def planner_run(drone_dir):
    """(the drone's agent id, its com_latency file, the trajectories it sent, the time its recording began): what tells this run's
    files in planner_logs/ from the others. The drone never clears that folder (/tmp/planner_logs) and its agent id follows the
    inventory, so the folder can hold files of other ids and of earlier runs. The agent id: from the bag, the agent whose topics
    other than its trajectories the drone recorded (another drone's agent is only there as traj_full, before 16 Dec 2026, or as
    traj_relloc); else from the planner log's name."""
    ids = {int(m.group(1)) for t in read_meta(drone_dir)
           if (m := re.match(r"/agent_(\d+)/(.+)$", t)) and m.group(2) not in ("traj_full", "traj_relloc", "traj_vio")}
    bag_agent = next(iter(ids)) if len(ids) == 1 else None
    log_agent, log = _planner_log(drone_dir, bag_agent)
    agent = bag_agent if bag_agent is not None else log_agent
    sent, start = _own_traj_sent(drone_dir, agent) if agent is not None else (None, None)
    return agent, log, sent, start


def trajectory_rows(log_dir):
    """Rows and notes of the trajectory table, or None when no drone of the folder has a planner log."""
    drones = {}
    for d in sorted(glob.glob(os.path.join(str(log_dir), "*", ""))):
        name = os.path.basename(os.path.normpath(d))
        if name == "host":
            continue
        agent, log, sent, start = planner_run(d)
        if agent is not None:
            drones[name] = {"dir": d, "agent": agent, "log": log, "sent": sent, "start": start}
    by_agent = {v["agent"]: k for k, v in drones.items()}
    rows, notes = [], []
    for rx in sorted(drones, key=lambda k: drones[k]["agent"]):
        v = drones[rx]
        if v["log"] is None:
            if v["sent"]:
                notes.append("%s: no planner_logs/com_latency_*.csv (its planner did not run, or did not stop cleanly): what it received "
                             "is not known" % rx)
            continue
        if v["start"] is not None and os.path.getmtime(v["log"]) < v["start"] - 1.0:
            notes.append("%s: %s was written before this run's recording began (its planner did not stop cleanly this time): what it "
                         "received is not known" % (rx, os.path.relpath(v["log"], v["dir"])))
            continue
        with open(v["log"]) as f:
            lines = f.read().splitlines()
        others = [i for i in range(len(lines) + 1) if i != v["agent"]]
        if len(others) != len(lines):
            notes.append("%s: %s has %d lines, not one per other drone: not read" % (rx, os.path.basename(v["log"]), len(lines)))
            continue
        restarts = len(glob.glob(os.path.join(v["dir"], "agent_node_*.log")))
        if restarts > 1:
            notes.append("%s: its planner ran %d times in this run; received counts the last one only" % (rx, restarts))
        modes = peer_modes(v["dir"], rx)
        mine = []
        for k, line in zip(others, lines):
            lat = np.array([float(x) for x in line.split(",") if x.strip()])
            tx = by_agent.get(k)
            sent = drones[tx]["sent"] if tx is not None else None
            if not len(lat) and not sent:
                continue                              # nothing sent, nothing received: a drone that did not plan, or did not fly
            num = re.search(r"(\d+)$", tx) if tx is not None else None
            mode, held = modes.get(int(num.group(1)), (None, None)) if num else (None, None)
            if mode == "none":
                notes.append("%s does not place %s (no common frame: not both on the mocap, not both with relloc), so its planner does "
                             "not take %s's trajectories (by design): not in the table" % (rx, tx, tx))
                continue
            if mode == "relloc":
                notes.append("%s places %s through relloc: its planner takes %s's trajectories only while relloc holds it (in %.0f %% of "
                             "its summaries), so lost counts the ones held back too" % (rx, tx, tx, 100.0 * (held or 0.0)))
            mine.append(((tx or "agent %d" % k) + (" (relloc)" if mode == "relloc" else ""), sent, lat))
        for tx, sent, lat in mine:
            rows.append(_traj_row(rx, tx, sent, lat))
            if sent is None:
                notes.append("%s: no bag from %s in this folder, what it sent is not known" % (rx, tx))
            elif len(lat) > sent:
                notes.append("%s: received %d trajectories from %s, whose bag holds %d (its recorder missed some)" % (rx, len(lat), tx, sent))
        known = [(s_, l_) for _, s_, l_ in mine if s_ is not None]
        if len(mine) > 1 and known:
            rows.append(_traj_row(rx, "all", sum(s_ for s_, _ in known), np.concatenate([l_ for _, l_ in known])))
    if not rows and not notes:
        return None
    return rows, notes


def _traj_row(rx, tx, sent, lat):
    lost = sent - len(lat) if sent is not None and sent >= len(lat) else None
    return [rx, tx, "-" if sent is None else "%d" % sent, "%d" % len(lat),
            "-" if lost is None else "%d (%.1f %%)" % (lost, 100.0 * lost / sent) if sent else "-",
            "%.1f / %.1f / %.1f" % (np.median(lat), np.percentile(lat, 99), lat.max()) if len(lat) else "-"]


def print_trajectory_table(log_dir):
    """Print the trajectory table of one consolidated log folder. Returns its number of rows."""
    import analyze_vio
    res = trajectory_rows(log_dir)
    if res is None:
        return 0
    rows, notes = res
    # one name per receiving drone, as the other tables
    last = None
    for r in rows:
        r[0], last = ("" if r[0] == last else r[0]), r[0]
    import textwrap
    if rows:
        analyze_vio.table("TRAJECTORIES BETWEEN DRONES (whole run)", ["Drone", "from", "sent", "received", "lost", "latency ms median / p99 / max"],
                          rows,
                          [line for n in ["sent = the trajectories (traj_full) the other drone's planner published, from its bag; received = "
                                          "those this drone's planner took, from its planner log (planner_logs/com_latency_<id>.csv, one entry each)",
                                          "trajectories go reliably: a dropped packet is sent again, which shows as latency; one is lost only when "
                                          "the link stays down for longer than the bridge keeps (the last 10, about 1 s)",
                                          "latency = this drone's clock when its planner took the trajectory - its stamp (the sender's clock when it "
                                          "was built); both clocks follow the laptop's"]
                           for line in textwrap.wrap(n, 150)])
    for n in notes:
        print("  ! " + "\n    ".join(textwrap.wrap(n, 150)))
    return len(rows)


if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    print_tables(sys.argv[1])
    print_trajectory_table(sys.argv[1])
