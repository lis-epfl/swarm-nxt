#!/usr/bin/env python3
"""relloc tables of the post-flight analysis: the relative localization between drones (perception_pkgs branch relloc-flight,
relloc/README.md).

For every drone of a consolidated log folder that ran relloc: how its sender and receiver kept up, how the keyframes of each other drone
arrived, when and how long each drone held a lock on each other one, and how far off it placed them against the mocap. Called by
analyze_logs.py; also runs alone:

    python3 analyze_relloc.py --log-dir ~/data/consolidated_logs/latest

It reads, per drone:
  relloc/run.json                  written by the launch file: whether relloc was asked for, whether it started, why not
  relloc/relloc_<id>_<time>.jsonl  relloc's own log, written while it runs: every keyframe it made (sent or not, with where its time went),
                                   every keyframe header it heard from another drone (that drone's VIO pose), every solve, lock, withdrawal
                                   and change of its output, its counters every 5 s, and a last line at a clean stop
  relloc/tx_dump.pkl, rx_dump.pkl  relloc's dumps (perception_pkgs relloc/live/dump.py, streams of pickles: read only your own drones'):
                                   every keyframe it sent with its datagrams, and every datagram it received with its arrival time and
                                   topic. Matched byte for byte, B's TX against A's RX: which of B's keyframes reached A, whole or not
  bag/*.mcap                       the mocap and PX4's land detector (analyze_vio.read_bag, read once for both tables)
  vio/run.json                     the lever arm of the calibration's mount.json (the IMU's position from the rigid body's origin)
Nothing is printed when no drone ran relloc. Numbers are over the flight (PX4's land detector, takeoff to landing); a recording without
a flight gives them over the whole recording.

Accuracy: relloc's output for drone B on drone A maps B's VIO world into A's. The truth of where B is in A's VIO world at an instant is
B's position from the mocap, carried into A's VIO world through A's own VIO pose at that instant: no fit over the flight, so neither
drone's VIO drift counts against relloc. The mocap gives the rigid body; the VIO the IMU. The lever arm comes from mount.json; the
rotation between rigid body and IMU, which mount.json does not hold, is solved per drone on the flight (the VIO's attitude against the
mocap's, after a position fit). Graded: every keyframe header of B that A heard while A held a lock on B, with the output A held then.
"""
import argparse
import bisect
import collections
import glob
import hashlib
import json
import os
import pickle
import struct
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import analyze_vio as V  # noqa: E402  (reading the bag, the rigid fit, the table layout)

WRONG_CM = 20.0          # a lock or an output further off than this is wrong (relloc2's threshold throughout)
NEAR_S = 0.12            # A's own keyframe used for a header must be this close to the header's arrival


# ---------------------------------------------------------------- reading
def read_events(drone_dir):
    """relloc's log(s) of this start, in time order ([] when there is none). A restart of relloc within one start writes a second file."""
    ev = []
    for path in sorted(glob.glob(os.path.join(drone_dir, "relloc", "relloc_*.jsonl"))):
        with open(path, errors="replace") as f:
            for line in f:
                try:
                    e = json.loads(line)
                except ValueError:          # a last line cut by a crash or a power loss
                    continue
                e["_file"] = os.path.basename(path)
                ev.append(e)
    return ev


def read_dump(path):
    """(records, status) of one dump file: every complete record in order; status False when read to its end, True when it ends inside a
    record (crash, power loss), or the error that stopped the reading when a record cannot be rebuilt here."""
    out = []
    size = os.path.getsize(path)
    with open(path, "rb") as f:
        while f.tell() < size:
            try:
                out.append(pickle.load(f))
            except (EOFError, pickle.UnpicklingError):      # what a cut or a zero-filled tail raises
                return out, True
            except Exception as e:                           # e.g. a class this python lacks
                return out, "%s: %s" % (type(e).__name__, e)
    return out, False


def read_dumps(drone_dir):
    """{'tx': [(file, records, status), ...], 'rx': [...]}: oldest file first (a relloc restarted within one start writes its dumps
    under the name with the time appended)."""
    out = {}
    for w in ("tx", "rx"):
        files = sorted(glob.glob(os.path.join(drone_dir, "relloc", w + "_dump*.pkl")), key=os.path.getmtime)
        out[w] = [(os.path.basename(p),) + read_dump(p) for p in files]
    return out


H = (lambda b: hashlib.blake2b(b, digest_size=16).digest())   # a datagram's identity when matching dumps


def tx_index(d):
    """B's TX dump as ({datagram hash: (keyframe, index)}, {keyframe: datagrams}); ({}, {}) without one."""
    sent, nd = {}, {}
    for _, recs, _ in (d or {}).get("tx") or []:
        for r in recs:
            if "dg" in r:
                nd[r["k"]] = len(r["dg"])
                for j, g in enumerate(r["dg"]):
                    sent[H(g)] = (r["k"], j)
    return sent, nd


def readable(d, w):
    return bool((d or {}).get(w)) and not any(isinstance(st, str) for _, _, st in d[w])


# relloc's heartbeat (perception_pkgs relloc/live/graph.py, version 3): header, then one record per lock the drone holds
HB_HDR = struct.Struct("<2sBBBBIdfff6sB")     # magic, version, drone, epoch, flags, session, time, position, MAC, locks
HB_EDG = struct.Struct("<BBHfffffffBH")       # peer, peer epoch, lock id, ...


def hb_locks(g):
    """(drone, {(peer, lock id), ...}) of a relloc heartbeat datagram, None for any other datagram."""
    if len(g) < HB_HDR.size or g[:2] != b"RH":
        return None
    try:
        h = HB_HDR.unpack_from(g, 0)
        if h[1] != 3:
            return None
        return h[2], {(u[0], u[2]) for u in (HB_EDG.unpack_from(g, HB_HDR.size + i * HB_EDG.size) for i in range(h[11]))}
    except struct.error:
        return None


SETUP_S = 0.5    # a keyframe sent this soon after A changed what it asks of B is not counted as requested: the subscription is being set up


def requested_fn(evA, idB):
    """whether A asked for B's keyframe k sent at t: graph mode (A's start line has 'graph') every keyframe while A searched B and every
    4th while it updated it, from A's graph_jobs lines; pair mode and udp: every keyframe."""
    start = next((e for e in evA if e.get("ev") == "start"), {})
    if "graph" not in start:
        return lambda t, k: True
    jobs = sorted((e["t"], set(e.get("search") or ()), set(e.get("update") or ())) for e in evA if e.get("ev") == "graph_jobs")
    times = [j[0] for j in jobs]

    def req(t, k):
        i = bisect.bisect_right(times, t) - 1
        if i < 0 or t - jobs[i][0] < SETUP_S:
            return False
        return idB in jobs[i][1] or (idB in jobs[i][2] and k % 4 == 0)
    return req


def read_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def euler_R(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def Rz(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def project_rotation(M):
    U, _, Vt = np.linalg.svd(M)
    return U @ np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))]) @ Vt


def angle_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))))


def trio(v, fmt="%.0f"):
    """'a/b/c' of a list of numbers, '-' for a missing one (analyze_vio._trio takes no missing value)."""
    if v is None or all(x is None for x in v):
        return "-"
    return "/".join(V._f(None if x is None else float(x), fmt) for x in v)


def pct(v, q):
    v = [x for x in v if x is not None and np.isfinite(x)]
    return float(np.percentile(v, q)) if v else None


# ---------------------------------------------------------------- the mocap side of one drone
class Truth:
    """One drone's mocap (rigid body) and VIO (IMU) tied together: the rotation between rigid body and IMU solved on the flight, then
    at any instant the drone's VIO world in the room (rotation W, offset t) and its IMU's position in the room."""

    def __init__(self, mocap, lever, own_kf, window):
        self.ok = False; self.why = ""
        self.mc = mocap; self.L = np.asarray(lever if lever is not None else [0.0, 0.0, 0.0], float)
        if len(mocap) < 50:
            self.why = "no mocap in the bag"; return
        k = [e for e in own_kf if e.get("pose") is not None and (window is None or window[0] <= e["t_kf"] <= window[1])
             and mocap[0, 0] <= e["t_kf"] <= mocap[-1, 0]]
        if len(k) < 20:
            self.why = "fewer than 20 of relloc's keyframes with mocap in flight"; return
        t = np.array([e["t_kf"] for e in k])
        Rv = np.array([euler_R(*e["pose"][0:3]) for e in k]); pv = np.array([e["pose"][3:6] for e in k], float)
        Rm = self.R_rb(t); pm = V.interp(t, mocap[:, 0], mocap[:, 1:4])
        # the rigid body's origin in the VIO world, and a rigid fit of it onto the mocap: the VIO world in the room, near enough to
        # solve the rotation between rigid body and IMU from the attitudes
        po = pv - np.einsum("nij,j->ni", Rv, self.L)
        W0, _, _ = V.rigid_fit(po, pm)
        # R_imu_in_room = R_rb C = W R_vio  ->  C = R_rb^T W R_vio, averaged over the flight
        self.C = project_rotation(np.einsum("nji,jk,nkl->il", Rm, W0, Rv) / len(t))
        self.ok = True

    def R_rb(self, t):
        q = self.mc[:, 4:8]; t = np.atleast_1d(np.asarray(t, float))
        i = np.clip(np.searchsorted(self.mc[:, 0], t), 1, len(self.mc) - 1)
        t0, t1 = self.mc[i - 1, 0], self.mc[i, 0]; a = np.clip((t - t0) / np.maximum(t1 - t0, 1e-9), 0.0, 1.0)
        q0, q1 = q[i - 1].copy(), q[i].copy(); flip = np.sum(q0 * q1, axis=1) < 0; q1[flip] *= -1
        qa = (1 - a)[:, None] * q0 + a[:, None] * q1            # normalized lerp: the samples are 4-17 ms apart
        return np.array([V.quat_to_R(x) for x in qa])

    def covered(self, t):
        return self.mc[0, 0] <= t <= self.mc[-1, 0] and np.min(np.abs(self.mc[:, 0] - t)) < 0.05

    def imu_room(self, t):
        """the IMU's position and attitude in the room at t."""
        R = self.R_rb(t)[0]; p = V.interp(np.array([t]), self.mc[:, 0], self.mc[:, 1:4])[0]
        Ri = R @ self.C
        return p + Ri @ self.L, Ri

    def vio_in_room(self, t, Rv, pv):
        """this drone's VIO world in the room at t, from its VIO pose (Rv, pv: the IMU in the VIO world) and the mocap there."""
        p_imu, Ri = self.imu_room(t)
        W = project_rotation(Ri @ Rv.T)
        return W, p_imu - W @ pv


# ---------------------------------------------------------------- one drone's relloc
def drone_summary(d, ev, window):
    """compute and link numbers of one drone from its relloc log."""
    w = (lambda t: window is None or (t is not None and window[0] <= t <= window[1]))
    start = next((e for e in ev if e.get("ev") == "start"), {})
    own = [e for e in ev if e.get("ev") == "own_kf"]
    sent = [e for e in own if e.get("sent") and w(e.get("t_kf"))]
    sv = [e for e in ev if e.get("ev") == "solve" and w(e.get("t"))]
    cen = [e for e in ev if e.get("ev") == "census"]
    stop = next((e for e in reversed(ev) if e.get("ev") == "stop"), None)
    last = stop or (cen[-1] if cen else {})
    # skipped keyframes in flight: the census counter at the landing minus the one at the takeoff
    def counter_in_flight(key):
        if not cen:
            return None
        if window is None:
            return last.get(key)
        before = [c.get(key, 0) for c in cen if c["t"] <= window[0]]
        upto = [c.get(key, 0) for c in cen if c["t"] <= window[1]]
        return (upto[-1] if upto else 0) - (before[-1] if before else 0)
    prof = [e["prof"] for e in sent if e.get("prof")]
    lc = cen[-1] if cen else {}
    pipe = lc.get("pipeline") if isinstance(lc.get("pipeline"), dict) else {}
    xf = start.get("xfeat") or ""
    engine = ("DLA x2" if "DLA core 0+1" in xf else "DLA" if "DLA core" in xf else "GPU" if "TensorRT" in xf else "torch" if xf else "-")
    mps = start.get("mps") or {}
    return {
        "id": start.get("drone"), "engine": engine, "mps": ("yes, prio %s" % mps.get("client_priority")) if mps.get("server") else ("NO" if mps else "-"),
        "sent": len(sent), "skipped": counter_in_flight("kf_dropped_busy"), "kf_error": counter_in_flight("kf_error"),
        "send_ms": [pct([e["wait_ms"] + e["proc_ms"] for e in sent], 50), pct([e["wait_ms"] + e["proc_ms"] for e in sent], 90)],
        "xf_ms": pct([p.get("xf") for p in prof], 50), "tri_ms": pct([p.get("kf") for p in prof], 50),
        "solves": len(sv), "solve_ms": [pct([e["ms"] for e in sv], 50), pct([e["ms"] for e in sv], 90)],
        "stale": counter_in_flight("solve_stale"), "drops": sum((pipe.get("drops") or {}).values()) if pipe else None,
        "clean_stop": stop is not None, "end_t": ev[-1]["t"] if ev else None, "rx_error": last.get("rx_error"),
        "rx_peer": ((last.get("link") or {}).get("rx_peer") if stop else last.get("rx_peer")) or {},
    }


def pair_rows(A, B, evA, evB, sumA, sumB, TA, TB, winA, winB, dA=None, dB=None):
    """link, lock and accuracy numbers of drone A's view of drone B (A <- B); dA, dB: their dumps (read_dumps), when there are any."""
    idB = sumB["id"] if sumB else None
    hdr = [e for e in evA if e.get("ev") == "peer_kf" and e.get("peer") == idB]
    outs = [e for e in evA if e.get("ev") == "output" and e.get("peer") == idB]
    locks = [e for e in evA if e.get("ev") == "lock" and e.get("peer") == idB]
    wds = [e for e in evA if e.get("ev") == "withdraw" and e.get("peer") == idB]
    both = None
    if winA and winB:
        both = (max(winA[0], winB[0]), min(winA[1], winB[1]))
    inw = (lambda t: both is None or both[0] <= t <= both[1])
    r = {"pair": "%s <- %s" % (A, B)}
    # ---- link: the keyframes of B that A asked for in the window (requested_fn), how many it heard, and, with the dumps, how many of
    # their datagrams never reached it. Keyframes A did not ask for are not sent to it at all (a topic goes on the radio only while
    # someone subscribes to it), so they are not counted.
    heard = [h for h in hdr if inw(h["t_hdr"])]           # every header of B that A heard in the window (graded below)
    req = requested_fn(evA, idB)
    reqB = [e for e in evB if e.get("ev") == "own_kf" and e.get("sent") and inw(e["t_kf"]) and req(e["t"], e["k"])]
    reqk = {e["k"] for e in reqB}
    heardk = {h["kf"] for h in hdr}
    r["requested"] = len(reqB) if sumB else None
    r["heard"] = len([e for e in reqB if e["k"] in heardk])
    r["missed"] = (r["requested"] - r["heard"]) if sumB else None
    r["lost"] = None
    if readable(dA, "rx") and readable(dB, "tx") and reqk:
        sent, nd = tx_index(dB)
        got = collections.defaultdict(set)
        for _, recs, _ in dA["rx"]:
            for rec in recs:
                for _t, _src, g in rec.get("rx", ()):
                    m = sent.get(H(g))
                    if m and m[0] in reqk:
                        got[m[0]].add(m[1])
        exp = sum(nd[k] for k in reqk if k in nd)
        r["lost"] = 100.0 * (exp - sum(len(got[k]) for k in reqk if k in nd)) / exp if exp else None
    rx = (sumA["rx_peer"] or {}).get(str(idB), {}) if sumA else {}
    r["late_dup_bad"] = "%s/%s/%s" % (rx.get("late", "-"), rx.get("dup", "-"), rx.get("bad", "-")) if rx else "-"
    age = [1e3 * (h["t_arr"] - h["t_hdr"]) for h in hdr if inw(h["t_hdr"]) and (h["kf"] in reqk or not sumB)]
    r["age"] = [pct(age, 50), pct(age, 90)]
    # ---- locks: the first after both took off, how long A held a lock and a confirmed one, in the window
    t_from = both[0] if both else (hdr[0]["t_arr"] if hdr else None)
    first = next((l for l in locks if t_from is None or l["t"] >= t_from), None)
    r["first_lock"] = (first["t"] - t_from) if (first and t_from is not None) else None
    r["locks"] = len([l for l in locks if inw(l["t"])]); r["withdrawals"] = len([x for x in wds if inw(x["t"])])
    if both and outs:
        t = np.arange(both[0], both[1], 0.1); st = np.array([o["t"] for o in outs]); k = np.searchsorted(st, t, side="right") - 1
        status = np.array([outs[i]["status"] if i >= 0 else "none" for i in k])
        r["locked_pct"] = 100.0 * float(np.mean(np.isin(status, ("provisional", "confirmed", "adopted"))))
        r["confirmed_pct"] = 100.0 * float(np.mean(status == "confirmed"))
    r["at_end"] = outs[-1]["status"] if outs else "none"
    # ---- accuracy against the mocap: every header heard while A held an output for B
    r["graded"] = 0
    if not (TA and TA.ok and TB and TB.ok):
        r["acc_note"] = (TA.why if TA and not TA.ok else TB.why if TB and not TB.ok else "no mocap")
        return r
    ownA = sorted([e for e in evA if e.get("ev") == "own_kf" and e.get("pose") is not None], key=lambda e: e["t_kf"])
    tk = np.array([e["t_kf"] for e in ownA]) if ownA else np.zeros(0)
    e4, e6, ey, tg = [], [], [], []
    k = -1; so = sorted(outs, key=lambda o: o["t"])
    for h in heard:
        while k + 1 < len(so) and so[k + 1]["t"] <= h["t_arr"]:
            k += 1
        if k < 0:
            continue
        o = so[k]
        if o["status"] not in ("provisional", "confirmed", "adopted") or o.get("e4") is None:
            continue
        if not len(tk):
            break
        i = int(np.argmin(np.abs(tk - h["t_arr"])))
        if abs(tk[i] - h["t_arr"]) > NEAR_S or not TA.covered(tk[i]) or not TB.covered(h["t_hdr"]):
            continue
        a = ownA[i]; RvA = euler_R(*a["pose"][0:3]); pvA = np.array(a["pose"][3:6], float)
        hp = h["pose"]; RvB = euler_R(*hp[0:3]); pvB = np.array(hp[3:6], float)
        WA, tA = TA.vio_in_room(tk[i], RvA, pvA)
        pB_room, RiB = TB.imu_room(h["t_hdr"])
        p_true = WA.T @ (pB_room - tA)
        WB = project_rotation(RiB @ RvB.T); Rtrue = WA.T @ WB
        est4 = Rz(o["e4"][0]) @ pvB + np.asarray(o["e4"][1:4], float)
        e4.append(100.0 * float(np.linalg.norm(est4 - p_true)))
        dyaw = o["e4"][0] - np.degrees(np.arctan2(Rtrue[1, 0], Rtrue[0, 0]))   # heading of B's VIO world in A's: output - truth
        ey.append(abs((dyaw + 180.0) % 360.0 - 180.0))
        if o.get("e6") is not None:
            R6 = np.asarray(o["e6"][:9], float).reshape(3, 3); t6 = np.asarray(o["e6"][9:12], float)
            e6.append(100.0 * float(np.linalg.norm(R6 @ pvB + t6 - p_true)))
        tg.append(h["t_arr"])
    r["graded"] = len(e4)
    r["e4"] = [pct(e4, 50), pct(e4, 90), max(e4) if e4 else None]; r["e6"] = [pct(e6, 50), pct(e6, 90)]
    r["yaw"] = [pct(ey, 50), pct(ey, 90)]; r["over"] = 100.0 * float(np.mean(np.array(e4) > WRONG_CM)) if e4 else None
    # each lock graded by the first output graded after it (within 2 s): over WRONG_CM = a wrong lock
    tg = np.array(tg); at = []
    for l in [l for l in locks if inw(l["t"])]:
        j = int(np.searchsorted(tg, l["t"])) if len(tg) else 0
        at.append(e4[j] if j < len(tg) and tg[j] - l["t"] <= 2.0 else None)
    r["at_lock"] = at[0] if at else None
    r["wrong_locks"] = sum(1 for x in at if x is not None and x > WRONG_CM) if at else 0
    r["locks_graded"] = sum(1 for x in at if x is not None)
    return r


def dump_row(A, B, dA, dB, idB):
    """A <- B from the dumps: every datagram of B's keyframe topics in A's RX dump, matched byte for byte to the keyframes in B's TX dump."""
    H = (lambda b: hashlib.blake2b(b, digest_size=16).digest())
    sent, nd = {}, {}
    for fi, (_, recs, _) in enumerate(dB.get("tx") or []):
        for r in recs:
            if "dg" not in r:
                continue
            key = (fi, r["k"]); nd[key] = len(r["dg"])
            for j, g in enumerate(r["dg"]):
                sent[H(g)] = (key, j)
    kf_topics = ("/relloc/kf4/d%s" % idB, "/relloc/kf1/d%s" % idB); ctl_topic = "/relloc/ctl/d%s" % idB
    pair_topic = "/relloc/dg/d%s" % idB          # pair mode (RELLOC_GRAPH=0): B's keyframes, calibrations and estimates on one topic
    got = collections.defaultdict(set); via = collections.defaultdict(set); dup = ctl = unknown = 0; graph = udp = False
    for _, recs, _ in dA.get("rx") or []:
        for r in recs:
            for _t, src, g in r.get("rx", ()):
                tp = src[1] if isinstance(src, (tuple, list)) and len(src) == 2 and src[0] == "ros2" else None   # udp: (ip, port)
                udp = udp or tp is None
                if tp == ctl_topic:
                    ctl += 1; continue
                if tp is not None and tp not in kf_topics and tp != pair_topic:
                    continue
                m = sent.get(H(g))
                if m is None:
                    if tp == pair_topic:
                        ctl += 1                     # B's calibration or estimate
                    elif tp is not None:
                        unknown += 1
                    continue
                key, j = m
                dup += 1 if j in got[key] else 0
                got[key].add(j)
                if tp in kf_topics:
                    graph = True; via[key].add(tp.split("/")[2])
    full = sum(1 for k in got if len(got[k]) == nd[k]); exp = sum(nd[k] for k in got)
    return {"pair": "%s <- %s" % (A, B), "sent": len(nd), "reached": len(got), "complete": full, "partial": len(got) - full,
            "lost": 100.0 * (exp - sum(len(v) for v in got.values())) / exp if exp else None,
            "via": ("%d / %d" % (sum(1 for v in via.values() if "kf4" in v), sum(1 for v in via.values() if "kf1" in v))) if graph else "-",
            "dup": dup, "ctl": None if (udp and not ctl) else ctl, "unknown": unknown}   # udp: the source names no topic


def lock_rows(ran):
    """each lock A made on B: the newest of B's keyframes in it, from that keyframe's instant to B sending it, the radio, A's queue and
    solves up to the lock, and from the lock to the last other drone receiving a heartbeat of A's that carries it (graph mode: the
    heartbeats carry the locks; their RX dumps say when each arrived)."""
    byid = {x["sum"]["id"]: x for x in ran if x["sum"].get("id") is not None}
    ms = (lambda x, y: 1e3 * (y - x) if (x is not None and y is not None) else None)
    out = []
    for a in ran:
        ida, ev = a["sum"]["id"], a["ev"]
        for L in [e for e in ev if e.get("ev") == "lock"]:
            idb = L.get("peer"); b = byid.get(idb)
            js = [m[1] for m in (L.get("members") or []) if len(m) > 1]
            if not js:
                continue
            j = max(js)
            kfB = next((e for e in (b["ev"] if b else []) if e.get("ev") == "own_kf" and e.get("sent") and e.get("k") == j), None)
            t_kf = kfB["t_kf"] if kfB else next((s["t_peer"] for s in ev if s.get("ev") == "solve" and s.get("peer") == idb and s.get("j") == j), None)
            # sent: the TX dump's send time, else when the keyframe was ready (start + wait + processing: just before the send; the
            # own_kf line itself is written after the send and the bookkeeping that follows it)
            t_sent = (kfB["t_start"] + (kfB["wait_ms"] + kfB["proc_ms"]) / 1e3) if (kfB and kfB.get("t_start") is not None) else None
            t_arr = None
            if b and readable(a.get("dumps"), "rx") and readable(b.get("dumps"), "tx"):
                rec = next((r for _, recs, _ in b["dumps"]["tx"] for r in recs if r.get("k") == j and "dg" in r), None)
                if rec:
                    t_sent, hs = rec["t_sent"], {H(g) for g in rec["dg"]}
                    ts = [t for _, recs, _ in a["dumps"]["rx"] for x in recs for t, _s, g in x.get("rx", ()) if H(g) in hs]
                    t_arr = max(ts) if ts else None
            if t_arr is None:   # without the dumps: the keyframe's header (relloc's peer_kf)
                t_arr = next((h["t_arr"] for h in ev if h.get("ev") == "peer_kf" and h.get("peer") == idb and h.get("kf") == j), None)
            lid = next((e["lid"] for e in ev if e.get("ev") == "graph_edge" and e.get("what") == "own" and e.get("peer") == idb
                        and L["t"] - 0.01 <= e["t"] <= L["t"] + 0.2), None)
            reach, others = None, [x for x in ran if x is not a]
            if lid is not None and others and all(readable(x.get("dumps"), "rx") for x in others):
                got = []
                for x in others:
                    t_x = next((t for _, recs, _ in x["dumps"]["rx"] for rec in recs for t, _s, g in rec.get("rx", ())
                                if t >= L["t"] - 0.005 and (hb_locks(g) or (None, ()))[0] == ida and (idb, lid) in hb_locks(g)[1]), None)
                    got.append(t_x)
                reach = max(got) if all(t is not None for t in got) else None
            t0 = max(a["win"][0], b["win"][0]) if (b and a["win"] and b["win"]) else None
            out.append({"pair": "%s <- %s" % (a["name"], b["name"] if b else idb), "at": (L["t"] - t0) if t0 else None, "kf": j,
                        "built": ms(t_kf, t_sent), "radio": ms(t_sent, t_arr), "solved": ms(t_arr, L["t"]), "announced": ms(L["t"], reach),
                        "to_lock": ms(t_kf, L["t"]), "to_all": ms(t_kf, reach), "t": L["t"]})
    return sorted(out, key=lambda r: r["t"])


def print_tables(log_dir):
    """Print the relloc tables of one consolidated log folder. Returns the number of drones that ran relloc."""
    drones = []
    for d in sorted(glob.glob(os.path.join(str(log_dir), "*", ""))):
        name = os.path.basename(os.path.normpath(d))
        if name == "host":
            continue
        run = read_json(os.path.join(d, "relloc", "run.json"))
        ev = read_events(d)
        if run is None and not ev:
            continue
        drones.append({"name": name, "dir": d, "run": run, "ev": ev})
    if not drones:
        return 0
    notes = []
    for x in drones:
        try:
            bag = V.read_bag(x["dir"], x["name"])
        except Exception as e:                   # one drone's bag must not hide the others
            bag = None; notes.append("%s: bag not read (%s: %s)" % (x["name"], type(e).__name__, e))
        x["win"] = V.flight_window(bag) if bag is not None else None
        x["sum"] = drone_summary(x["name"], x["ev"], x["win"]) if x["ev"] else None
        vrun = read_json(os.path.join(x["dir"], "vio", "run.json")) or {}
        lever = ((vrun.get("mount") or {}).get("lever_arm_imu_m")) if isinstance(vrun.get("mount"), dict) else None
        own = [e for e in x["ev"] if e.get("ev") == "own_kf"]
        x["truth"] = Truth(bag["mocap"], lever, own, x["win"]) if (bag is not None and own) else None
        if x["run"] is not None and not x["run"].get("started", True):
            notes.append("%s: relloc not started: %s" % (x["name"], x["run"].get("problem") or "no reason given"))
        elif not x["ev"]:
            notes.append("%s: relloc was started but wrote no log" % x["name"])
        elif x["sum"] and not x["sum"]["clean_stop"]:
            notes.append("%s: relloc's log ends without a clean stop (crash, kill or power loss) at %s"
                         % (x["name"], time.strftime("%H:%M:%S", time.localtime(x["sum"]["end_t"])) if x["sum"]["end_t"] else "?"))
    ran = [x for x in drones if x["sum"]]
    if not ran:
        for n in notes:
            print("  ! relloc " + n)
        return len(drones)
    f = V._f
    where = "in flight" if all(x["win"] for x in ran) else "whole recording where there was no flight"
    V.table("RELLOC COMPUTE (%s)" % where,
            ["Drone", "XFeat on", "MPS", "keyframes sent", "skipped", "keyframe ms p50/p90", "XFeat / triang. ms", "solves", "solve ms p50/p90",
             "stale / dropped"],
            [[x["name"], x["sum"]["engine"], x["sum"]["mps"], "%d" % x["sum"]["sent"], f(x["sum"]["skipped"], "%d"), trio(x["sum"]["send_ms"]),
              "%s / %s" % (f(x["sum"]["xf_ms"], "%.0f"), f(x["sum"]["tri_ms"], "%.0f")), "%d" % x["sum"]["solves"], trio(x["sum"]["solve_ms"]),
              "%s / %s" % (f(x["sum"]["stale"], "%d"), f(x["sum"]["drops"], "%d"))] for x in ran],
            ["keyframe ms = from the image set to its packet (waiting for the VIO pose, decoding, XFeat, triangulation); a keyframe comes every",
             "250 ms, and one that arrives while the sender is busy and another waits replaces it (skipped); XFeat on: DLA x2 = both DLA cores",
             "solve ms = from the start of a solve to its result; stale = waited more than 1 s in the queue; dropped = for a drone locked meanwhile",
             "MPS = the CUDA MPS server the GPU is shared through (NO: relloc and the VIO took turns on the GPU)"])
    # ---- the dumps: what each drone sent and what each received, datagram for datagram (the LINK, LOCK LATENCY and DATAGRAMS tables)
    for x in ran:
        x["dumps"] = read_dumps(x["dir"])
        for w in ("tx", "rx"):
            for name, recs, st in x["dumps"][w]:
                if st is True:
                    notes.append("%s: relloc/%s ends inside a record (relloc did not stop cleanly): read up to there" % (x["name"], name))
                elif st:
                    notes.append("%s: relloc/%s not readable here after record %d (%s): not compared" % (x["name"], name, len(recs), st))
        last = next((e for e in reversed(x["ev"]) if e.get("ev") in ("stop", "census") and e.get("dumps")), None)
        for w, s in sorted(((last or {}).get("dumps") or {}).items()):
            if s.get("dropped") or s.get("error"):
                notes.append("%s: relloc's %s dump %s: %s records dropped (the disk fell behind or the file failed)%s"
                             % (x["name"], w.upper(), s.get("file"), s.get("dropped"), (", error " + s["error"]) if s.get("error") else ""))
    rows = []
    for a in ran:
        for b in ran:
            if a is b:
                continue
            try:
                rows.append(pair_rows(a["name"], b["name"], a["ev"], b["ev"], a["sum"], b["sum"], a["truth"], b["truth"], a["win"], b["win"],
                                      a["dumps"], b["dumps"]))
            except Exception as e:
                notes.append("%s <- %s: not analysed (%s: %s)" % (a["name"], b["name"], type(e).__name__, e))
    if rows:
        V.table("RELLOC LINK (while both fly)",
                ["Pair", "keyframes requested", "heard", "missed", "datagrams lost %", "late/dup/bad", "keyframe age ms p50/p90"],
                [[r["pair"], f(r.get("requested"), "%d"), "%d" % r["heard"], f(r.get("missed"), "%d"), f(r.get("lost"), "%.2f"), r["late_dup_bad"],
                  trio(r["age"])] for r in rows],
                ["A <- B: the keyframes of B that A asked for: in graph mode every one while A searched B (4 Hz) and every 4th while it updated",
                 "it (1 Hz), from A's graph_jobs lines, not counting one sent within %.1f s of a change (the subscription being set up); in pair" % SETUP_S,
                 "mode every one. A keyframe nobody asks for never goes on the radio. heard = its header reached A; missed = it never did",
                 "lost = the requested keyframes' datagrams missing from A's RX dump (- without the dumps); late/dup/bad: relloc's counters,",
                 "whole run; keyframe age = from the instant of B's keyframe to its arrival at A (B's sender, the radio, the clocks' offset)"])
        V.table("RELLOC LOCKS (while both fly)",
                ["Pair", "first lock s", "locks", "withdrawals", "locked %", "confirmed %", "at the end"],
                [[r["pair"], f(r.get("first_lock"), "%.2f"), "%d" % r["locks"], "%d" % r["withdrawals"], f(r.get("locked_pct"), "%.0f"),
                  f(r.get("confirmed_pct"), "%.0f"), r["at_end"]] for r in rows],
                ["first lock = seconds from the later of the two takeoffs to A's first lock on B; locked = share of the time A published B",
                 "confirmed = B's own estimate agreed (20 cm / 2 deg): what a consumer should act on"])
    try:
        lrows = lock_rows(ran)
    except Exception as e:
        lrows = []; notes.append("lock latency not analysed (%s: %s)" % (type(e).__name__, e))
    if lrows:
        V.table("RELLOC LOCK LATENCY (each lock, ms)",
                ["Pair", "lock at s", "B's keyframe", "built", "radio", "solved", "announced", "keyframe -> lock", "keyframe -> all drones"],
                [[r["pair"], f(r["at"], "%.2f"), "%d" % r["kf"], f(r["built"], "%.0f"), f(r["radio"], "%.0f"), f(r["solved"], "%.0f"),
                  f(r["announced"], "%.0f"), f(r["to_lock"], "%.0f"), f(r["to_all"], "%.0f")] for r in lrows],
                ["B's keyframe = the newest of B's keyframes in A's lock (A's own keyframes in it can be newer); lock at = s from the later takeoff",
                 "built = from the keyframe's instant to B sending it (VIO pose, XFeat, triangulation); radio = to its last datagram at A (its",
                 "header without the dumps); solved = A's queue and solves up to the lock; announced = to the last other drone receiving a",
                 "heartbeat of A's that carries the lock (their RX dumps; - without them or in pair mode); keyframe -> all drones = the whole chain"])
        V.table("RELLOC ACCURACY vs mocap (cm, while A holds a lock on B)",
                ["Pair", "graded", "where B is: 4-DoF p50/p90/max", "6-DoF p50/p90", "yaw deg p50/p90", "over %d cm %%" % WRONG_CM, "at the first lock",
                 "wrong locks"],
                [[r["pair"], "%d" % r["graded"], trio(r.get("e4"), "%.1f") if r.get("graded") else "-",
                  trio(r.get("e6"), "%.1f") if r.get("graded") else "-", trio(r.get("yaw"), "%.2f") if r.get("graded") else "-",
                  f(r.get("over"), "%.1f"), f(r.get("at_lock"), "%.1f"),
                  ("%d of %d" % (r.get("wrong_locks", 0), r.get("locks_graded", 0))) if r.get("graded") else "-"] for r in rows],
                ["graded = B's keyframe headers A heard while it published B; error = A's output applied to B's VIO position, against B's mocap",
                 "position carried into A's VIO world through A's own VIO pose at that instant (no fit: VIO drift is not counted)",
                 "rigid body to IMU: the lever arm of mount.json, the rotation solved on the flight; wrong = over %d cm" % WRONG_CM])
        for r in rows:
            if r.get("acc_note"):
                notes.append("%s: accuracy not graded: %s" % (r["pair"], r["acc_note"]))
    drows = []
    for a in ran:
        for b in ran:
            if a is b or not (a["dumps"]["rx"] and b["dumps"]["tx"]):
                continue
            if any(isinstance(st, str) for _, _, st in a["dumps"]["rx"] + b["dumps"]["tx"]):
                continue                             # an unreadable dump: noted above, its datagrams would read as missing

            try:
                drows.append(dump_row(a["name"], b["name"], a["dumps"], b["dumps"], b["sum"]["id"]))
            except Exception as e:
                notes.append("%s <- %s: dumps not analysed (%s: %s)" % (a["name"], b["name"], type(e).__name__, e))
    if drows:
        V.table("RELLOC DATAGRAMS (from the dumps, whole run)",
                ["Pair", "B's keyframes sent", "reached A", "complete / partial", "datagrams lost %", "via kf4 / kf1", "duplicates",
                 "control from B"],
                [[r["pair"], "%d" % r["sent"], "%d" % r["reached"], "%d / %d" % (r["complete"], r["partial"]), f(r["lost"], "%.2f"), r["via"],
                  "%d" % r["dup"], f(r["ctl"], "%d")] for r in drows],
                ["A <- B: B's TX dump against A's RX dump, datagram for datagram. reached = B's keyframes A received any datagram of: all of them",
                 "while A searched B (4 Hz), every 4th while it updated (1 Hz); lost = the datagrams missing from those keyframes; duplicates =",
                 "datagrams received twice (one keyframe's 4 Hz and 1 Hz copies at a switch); control = B's heartbeats and calibrations"])
        for r in drows:
            if r["unknown"]:
                notes.append("%s: %d datagrams on B's keyframe topics are not in B's TX dump (records dropped, or the file cut)"
                             % (r["pair"], r["unknown"]))
    for n in notes:
        print("  ! relloc " + n)
    return len(drones)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="relloc tables of a consolidated log folder")
    ap.add_argument("--log-dir", required=True, help="Path to consolidated logs")
    if print_tables(ap.parse_args().log_dir) == 0:
        print("No drone in this folder ran relloc.")
    sys.exit(0)
