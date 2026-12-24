#!/usr/bin/env python3
"""Is every ROS program on this machine woken for its messages?

    mailbox_check.py [-v] [-t SECONDS] [-w SECONDS]     exit 0: all are, 1: at least one is not, 2: could not check

Run by drones_preflight.yml and drones_relaunch.yml after the start (tasks/mailbox-after-start.yml).

WHAT IT LOOKS FOR. On one machine, ROS programs hand each other their messages through shared memory
(Fast DDS). Every program has a mailbox for it, the file /dev/shm/fastrtps_port<N>, with a counter of
the free places in it. A sender wakes the program only if that counter says the mailbox was empty
before its message; otherwise it takes the program to be awake already. In a damaged file the
counter never comes back to "empty": the program is never woken, and finds its messages only when it
looks by itself, every 333 ms. It keeps running and nothing reports it. The file stays when the
programs are stopped, and the next program that gets the number N is hit, a different one at each
start (nxt3, 24 Dec 2026: the command converter, vision_pose_node, the bridge, the flight controller;
hit in the air, the command converter would give PX4 new commands three times a second).

HOW. With -w it first waits, at most that long, until programs run and the last one was started SETTLED
seconds ago. Then it reads the counters every few milliseconds for a while. A mailbox is healthy if it
was empty at least once every LIMIT seconds: on nxt3 with everything running, none was filled for longer
than 27 ms in 45 s. A program that is stuck, and does not read its messages for that long, is
reported as well.

It only reads /dev/shm and /proc: it joins no ROS network (a ROS program that starts on a drone holds
up the VIO) and changes nothing. Messages from and to PX4 and over the radio do not use these files.
It knows the file layout of Fast DDS 2.6 (ROS 2 Humble) and says so if it meets another one.
"""
import argparse
import glob
import mmap
import os
import struct
import sys
import time

LIMIT = 0.2      # s a mailbox may go without being empty
PERIOD = 0.003   # s between two looks
SETTLED = 5.0    # s the program started last has to be running before the check, with -w
WAITERS = 512    # places in the list of sleeping readers (Fast DDS's RobustInterprocessCondition)
WAITER_SIZE = 40  # bytes of each: a semaphore (32), next (4), previous (4)


def lock_holders():
    """Inode of every flock()ed file -> pid. A mailbox's reader holds the lock on <file>_el."""
    holders = {}
    with open('/proc/locks') as f:
        for line in f:
            p = line.split()
            if len(p) > 5 and p[1] == 'FLOCK' and p[5].count(':') == 2:
                holders[int(p[5].rsplit(':', 1)[1])] = int(p[4])
    return holders


def age(pid):
    """Seconds since a program was started; 0 if it has ended."""
    try:
        with open(f'/proc/{pid}/stat') as f:
            started = int(f.read().rsplit(')', 1)[1].split()[19]) / os.sysconf('SC_CLK_TCK')
        with open('/proc/uptime') as f:
            return float(f.read().split()[0]) - started
    except OSError:
        return 0.0


def readers():
    """(file, pid) of every mailbox that a running program reads. Files without one are left over."""
    holders, found = lock_holders(), []
    for path in sorted(glob.glob('/dev/shm/fastrtps_port*')):
        if path.endswith(('_el', '_sl')):
            continue
        try:
            pid = holders.get(os.stat(path + '_el').st_ino)
        except FileNotFoundError:
            continue
        if pid is not None:
            found.append((path, pid))
    return found


def program(pid):
    """Name of a program: its node name if the launch file gave one, else what was started."""
    try:
        with open(f'/proc/{pid}/cmdline') as f:
            args = [a for a in f.read().split('\0') if a]
    except OSError:
        return f'pid {pid}'
    node = [a.split(':=', 1)[1] for a in args if a.startswith('__node:=')]
    if node:
        return node[0]
    names = [os.path.basename(a) for a in args if not a.startswith('-')]
    if len(names) > 1 and names[0].startswith('python'):
        names = names[1:]
    return ' '.join(names[:2 if names[0] == 'ros2' else 1]) if names else f'pid {pid}'


class Mailbox:
    """One open mailbox file. Raises ValueError if its layout is not the known one."""

    def __init__(self, path, pid):
        self.port = int(path.rsplit('port', 1)[1])
        self.name, self.pid = program(pid), pid
        with open(path, 'rb') as f:
            self.mem = mmap.mmap(f.fileno(), 0, prot=mmap.PROT_READ)
        self.counter = self._find_counter()
        self.not_empty_since, self.longest, self.most = None, 0.0, 0

    def _u32(self, offset):
        return struct.unpack_from('<I', self.mem, offset)[0]

    def _find_counter(self):
        """Offset of the ring's {write position, free places}, followed by {places, readers}.

        The file's header (PortNode) is found by its list of sleeping readers, whose places number
        each other, and by the port number at a fixed distance before it."""
        size = len(self.mem)
        n = 300     # any place in the middle of the list: its next is n + 1, its previous n - 1
        for s in range(72, size - WAITERS * WAITER_SIZE - 16, 8):
            if (self._u32(s - 36) == self.port and self._u32(s + n * WAITER_SIZE + 32) == n + 1
                    and self._u32(s + n * WAITER_SIZE + 36) == n - 1):
                break
        else:
            raise ValueError('header not found')
        places, ring = self._u32(s - 20), self._u32(s - 40)
        # the ring's address is stored relative to the start of the memory segment, a little after the file's
        for o in range(ring, min(ring + 256, size - 16), 8):
            if self._u32(o + 8) == places > 0 and self._u32(o + 12) in (0, 1, 2) and self._u32(o) & 0x7fffffff < places:
                self.places = places
                return o
        raise ValueError('counter not found')

    def look(self, now):
        free = self._u32(self.counter + 4)
        if free == self.places:
            self.not_empty_since = None
            return
        if self.not_empty_since is None:
            self.not_empty_since = now
        self.longest = max(self.longest, now - self.not_empty_since)
        self.most = max(self.most, self.places - free)


def main():
    ap = argparse.ArgumentParser(description='Is every ROS program on this machine woken for its messages?')
    ap.add_argument('-t', type=float, default=1.4, metavar='SECONDS', help='how long to look (default 1.4)')
    ap.add_argument('-w', type=float, default=0, metavar='SECONDS', help='wait at most this long for the start to be over')
    ap.add_argument('-v', action='store_true', help='list every program')
    a = ap.parse_args()

    give_up, found = time.monotonic() + a.w, readers()
    while time.monotonic() < give_up and (not found or min(age(pid) for _, pid in found) < SETTLED):
        time.sleep(0.5)
        found = readers()

    boxes, unknown = [], []
    for path, pid in found:
        try:
            boxes.append(Mailbox(path, pid))
        except FileNotFoundError:
            pass                # the program has just ended
        except (OSError, ValueError, struct.error) as e:
            unknown.append(f'{os.path.basename(path)} ({program(pid)}): {e}')

    looks, start = 0, time.monotonic()
    while boxes and time.monotonic() - start < a.t:
        now = time.monotonic()
        for b in boxes:
            b.look(now)
        looks += 1
        time.sleep(PERIOD)

    late = [b for b in boxes if b.longest > LIMIT]
    for b in boxes if a.v else late:
        print(f"{'NOT WOKEN' if b in late else 'ok'}: {b.name} (pid {b.pid}, mailbox {b.port}): "
              f'not empty for up to {b.longest * 1e3:.0f} ms, up to {b.most} messages by its counter')
    for u in unknown:
        print(f'COULD NOT CHECK {u}')
    if not boxes:
        print('COULD NOT CHECK: no running program with a mailbox found')
    else:
        print(f'{len(boxes)} programs checked, ' + (f'{len(late)} not woken for their messages' if late else 'all woken in time')
              + f' ({looks} looks in {a.t:g} s)')
    return 1 if late else 2 if unknown or not boxes else 0


if __name__ == '__main__':
    sys.exit(main())
