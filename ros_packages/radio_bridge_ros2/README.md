# radio_bridge_ros2

The bridge of the fleet's radio domain (`radio_domain` in `ansible/group_vars/all`). Every machine keeps its programs in its own ROS
domain; the bridges are the only programs that meet, in the radio domain. A message crosses the radio once per machine that uses it.

    radio_bridge <config.yaml>

The config has the format of `domain_bridge` (`name`, `from_domain`, `to_domain`, `topics` with `type`, `remap`, `from_domain`,
`to_domain`, `qos`) plus one key per topic:

| key | meaning |
|---|---|
| `on_demand: true` | the topic crosses only while a program on the receiving side subscribes to it (set up within 0.2 s, removed 1 s after the last one is gone); topic lists show it all the time |

`drone_bridge_config.yaml.j2` and `host_bridge_config.yaml.j2` write it: exports without `on_demand`, imports with it.

* **QoS**: the topic's `qos`, else what its publishers offer when it is set up (best effort if one of them is, transient local only if
  all are), keep last 10.
* **Networks**: the machine's own networks and 127.0.0.1, not Tailscale's, a VPN's or Docker's: Fast DDS sends every packet to each
  address a receiver announces, so with Tailscale up it went out twice. The addresses are read at the start, the log's first line names
  them. 127.0.0.1 has to stay: the machine's own programs reach the bridge there. Set `FASTRTPS_DEFAULT_PROFILES_FILE` to override.
* **Priority**: the drone's launch file runs it under `SCHED_RR` 45 (above the VIO, below the programs it feeds), because the mocap and
  the commands come through it. At normal priority, with the processors loaded as in flight, 99 % of the mocap took 14 ms instead of 3.
* **Restart**: both launch files start it again 0.2 s after it died. A drone is then without mocap and commands for about 0.5 s;
  after a restart of the laptop's bridge it takes up to 4 s, as with `domain_bridge`.
* **Looking into a drone**: its programs still answer on the network, so `ROS_DOMAIN_ID=<drone number>` on the laptop shows all its
  topics, as before; that adds discovery traffic while it is open.
* Every machine of the fleet must use the same setting, and the same version of the messages: a topic whose definition differs between
  two machines does not arrive, without an error.
