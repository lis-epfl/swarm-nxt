// radio_bridge: the bridge of the fleet's radio domain (group_vars/all: radio_domain).
//
// Reads the YAML of domain_bridge (name, from_domain, to_domain; topics with type, remap, from_domain, to_domain, qos) plus one key per
// topic, and bridges with rclcpp's generic publishers and subscriptions (serialized messages, nothing decoded):
//
//   on_demand: true   the topic crosses only while something subscribes to it on the receiving side: the subscription on the sending
//                     side is created when a subscription to the (remapped) topic appears in the to-domain and removed one second
//                     after the last one is gone (checked five times a second), and created again for the next. The publisher on the
//                     receiving side is there as soon as the topic is offered on the sending side, so that topic lists (ros2 topic
//                     list, RViz, Foxglove) show it; it puts nothing on the radio. A type that is not installed on the receiving side
//                     only matters, and is only reported, once something subscribes.
//   (without it)      bridged from the moment the topic has a publisher in the from-domain, as domain_bridge does.
//
// Why: in the radio domain each drone's bridge imports the other drones' and the laptop's topics. Bridged unconditionally, every import
// would be on the radio all the time. Several topics are meant to go on the radio only on request: relloc's keyframes (kf4 / kf1, while
// a drone searches or updates another), one of the two pose and trajectory streams of a pair, the laptop's RViz topics. With on_demand
// they keep that: a topic crosses only while a program on the receiving side subscribes to it, as when the drones published straight into
// each other's domains. domain_bridge 0.5.0 has the options (wait_for_subscription, auto_remove) but not in its YAML, and its auto_remove
// did not remove the subscription after a clean unsubscribe on the laptop (19 Dec 2026), so the bridging is done here.
//
// QoS: the topic's qos if the config gives one, else what all publishers in the from-domain offer when the topic is set up (best effort if
// one of them is, transient local only if all are), keep last 10 (domain_bridge's defaults).
//
// Networks: ROS runs on the machine's own networks and on 127.0.0.1 (where the programs of this machine reach the bridge), not on those
// of a VPN or of containers. Fast DDS announces every address a machine has and sends every packet to each address of the receiver: with
// Tailscale on the laptop and on one of two drones a third of all packets were second copies (24 Dec 2026). The addresses are those at the
// start. A profile given from outside (FASTRTPS_DEFAULT_PROFILES_FILE) is used as it is.
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialized_message.hpp"
#include "yaml-cpp/yaml.h"

using namespace std::chrono_literals;

struct Entry
{
  std::string name, out, type;
  std::size_t from, to;
  bool on_demand = false;
  bool qos_given = false;
  bool no_type = false;           // its message type is not installed here (tried once; again when something subscribes)
  rclcpp::QoS qos{10};
  rclcpp::Node::SharedPtr from_node, to_node;
  std::shared_ptr<rclcpp::GenericPublisher> pub;
  std::shared_ptr<rclcpp::GenericSubscription> sub;
  rclcpp::Time last_wanted{0, 0, RCL_STEADY_TIME};
  std::size_t crossed = 0;
};

static rclcpp::QoS qos_from_yaml(const YAML::Node & q)
{
  const std::string history = q["history"] ? q["history"].as<std::string>() : "keep_last";
  const std::size_t depth = q["depth"] ? q["depth"].as<std::size_t>() : 10;
  rclcpp::QoS qos = history == "keep_all" ? rclcpp::QoS(rclcpp::KeepAll()) : rclcpp::QoS(rclcpp::KeepLast(depth));
  if (q["reliability"]) {
    q["reliability"].as<std::string>() == "best_effort" ? qos.best_effort() : qos.reliable();
  }
  if (q["durability"]) {
    q["durability"].as<std::string>() == "transient_local" ? qos.transient_local() : qos.durability_volatile();
  }
  return qos;
}

// Writes the Fast DDS profile for the networks described above and names it in this process's environment, which Fast DDS reads with the
// first participant. Returns what it kept and left out, for the log; path is the file to delete once the participants exist.
static std::string own_networks_only(std::string & path)
{
  if (std::getenv("FASTRTPS_DEFAULT_PROFILES_FILE")) {return "as the given Fast DDS profile says";}
  static const char * const skip[] = {"tailscale", "docker", "br-", "veth", "virbr", "tun", "wg", "cscotun"};
  std::vector<std::string> keep;
  std::string kept, left;
  bool network = false;
  ifaddrs * all = nullptr;
  if (getifaddrs(&all) != 0) {return "every network (the addresses could not be read)";}
  for (const ifaddrs * i = all; i; i = i->ifa_next) {
    if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET || !(i->ifa_flags & IFF_UP)) {continue;}
    char a[INET_ADDRSTRLEN] = "";
    inet_ntop(AF_INET, &reinterpret_cast<const sockaddr_in *>(i->ifa_addr)->sin_addr, a, sizeof(a));
    const std::string name = i->ifa_name;
    bool vpn = false;
    for (const char * s : skip) {vpn = vpn || name.rfind(s, 0) == 0;}
    if (vpn) {left += " " + name + " " + a; continue;}
    keep.push_back(a);
    kept += " " + name + " " + a;
    network = network || !(i->ifa_flags & IFF_LOOPBACK);
  }
  freeifaddrs(all);
  if (!network) {return "every network (none was up at the start)";}
  path = "/tmp/radio_bridge_" + std::to_string(getpid()) + ".xml";
  std::ofstream f(path);
  f << "<?xml version=\"1.0\" encoding=\"UTF-8\" ?>\n<profiles xmlns=\"http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles\">"
    "<transport_descriptors><transport_descriptor><transport_id>own_networks</transport_id><type>UDPv4</type><interfaceWhiteList>";
  for (const auto & a : keep) {f << "<address>" << a << "</address>";}
  f << "</interfaceWhiteList></transport_descriptor><transport_descriptor><transport_id>shm</transport_id><type>SHM</type>"
    "</transport_descriptor></transport_descriptors><participant profile_name=\"own_networks\" is_default_profile=\"true\"><rtps>"
    "<useBuiltinTransports>false</useBuiltinTransports><userTransports><transport_id>shm</transport_id><transport_id>own_networks"
    "</transport_id></userTransports></rtps></participant></profiles>\n";
  f.close();
  if (!f) {return "every network (the profile could not be written to " + path + ")";}
  setenv("FASTRTPS_DEFAULT_PROFILES_FILE", path.c_str(), 1);
  return kept.substr(1) + (left.empty() ? "" : ", not on" + left);
}

int main(int argc, char ** argv)
{
  auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  if (args.size() != 2) {
    std::fprintf(stderr, "usage: radio_bridge <config.yaml>\n");
    return 2;
  }
  const YAML::Node yaml = YAML::LoadFile(args[1]);
  std::string profile;
  const std::string networks = own_networks_only(profile);     // before the first participant
  const std::string name = yaml["name"] ? yaml["name"].as<std::string>() : "radio_bridge";
  const auto from_default = yaml["from_domain"] ? yaml["from_domain"].as<std::size_t>() : 0;
  const auto to_default = yaml["to_domain"] ? yaml["to_domain"].as<std::size_t>() : 0;

  // one context and node per domain
  std::map<std::size_t, rclcpp::Node::SharedPtr> nodes;
  std::vector<rclcpp::Context::SharedPtr> contexts;
  auto node_for = [&](std::size_t domain) {
      auto it = nodes.find(domain);
      if (it != nodes.end()) {return it->second;}
      auto ctx = std::make_shared<rclcpp::Context>();
      rclcpp::InitOptions io;
      io.auto_initialize_logging(false).set_domain_id(domain);
      ctx->init(0, nullptr, io);
      contexts.push_back(ctx);
      rclcpp::NodeOptions no;
      no.context(ctx).start_parameter_services(false).start_parameter_event_publisher(false);
      auto node = std::make_shared<rclcpp::Node>(name + "_" + std::to_string(domain), no);
      nodes[domain] = node;
      return node;
    };

  std::vector<std::shared_ptr<Entry>> entries;
  if (yaml["topics"]) {
    for (const auto & it : yaml["topics"]) {
      const auto & t = it.second;
      auto e = std::make_shared<Entry>();
      e->from = t["from_domain"] ? t["from_domain"].as<std::size_t>() : from_default;
      e->to = t["to_domain"] ? t["to_domain"].as<std::size_t>() : to_default;
      e->type = t["type"].as<std::string>();
      e->on_demand = t["on_demand"] && t["on_demand"].as<bool>();
      e->from_node = node_for(e->from);
      e->to_node = node_for(e->to);
      e->name = e->from_node->get_node_topics_interface()->resolve_topic_name(it.first.as<std::string>());
      e->out = e->to_node->get_node_topics_interface()->resolve_topic_name(
        t["remap"] ? t["remap"].as<std::string>() : it.first.as<std::string>());
      if (t["qos"]) {e->qos = qos_from_yaml(t["qos"]); e->qos_given = true;}
      entries.push_back(e);
    }
  }
  if (!profile.empty()) {std::remove(profile.c_str());}        // read by now
  std::size_t n_od = 0;
  for (auto & e : entries) {n_od += e->on_demand;}
  auto log = rclcpp::get_logger(name);
  RCLCPP_INFO(log, "%s: %zu topics (%zu on demand) between %zu domains, on %s", args[1].c_str(), entries.size(), n_od, nodes.size(),
    networks.c_str());

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  for (auto & [d, n] : nodes) {executor.add_node(n);}

  // the control loop, in the first domain's node
  rclcpp::Clock steady(RCL_STEADY_TIME);
  auto control = nodes.begin()->second;
  auto timer = control->create_wall_timer(200ms, [&]() {
        const auto now = steady.now();
        for (auto & e : entries) {
          try {
            bool wanted = true;
            if (e->on_demand) {
              wanted = !e->to_node->get_subscriptions_info_by_topic(e->out).empty();
              if (wanted) {e->last_wanted = now;}
            }
            // the publisher on the receiving side once the topic has a publisher in the from-domain (for its QoS: nothing to bridge
            // without one)
            if (!e->pub && (wanted || !e->no_type)) {
              const auto pubs = e->from_node->get_publishers_info_by_topic(e->name);
              if (pubs.empty()) {continue;}
              if (!e->qos_given) {
                // the weakest of what the publishers offer, so that every one of them is heard
                bool reliable = true, latched = true;
                for (const auto & i : pubs) {
                  reliable = reliable && i.qos_profile().reliability() != rclcpp::ReliabilityPolicy::BestEffort;
                  latched = latched && i.qos_profile().durability() == rclcpp::DurabilityPolicy::TransientLocal;
                }
                rclcpp::QoS q(rclcpp::KeepLast(10));
                reliable ? q.reliable() : q.best_effort();
                latched ? q.transient_local() : q.durability_volatile();
                e->qos = q;
              }
              try {
                e->pub = e->to_node->create_generic_publisher(e->out, e->type, e->qos);
              } catch (const std::exception &) {
                e->no_type = true;
                if (wanted) {throw;}
              }
            }
            if (!e->pub) {continue;}
            if (wanted && !e->sub) {
              auto pub = e->pub;
              auto ent = e.get();
              e->sub = e->from_node->create_generic_subscription(e->name, e->type, e->qos,
                  [pub, ent](std::shared_ptr<rclcpp::SerializedMessage> m) {pub->publish(*m); ++ent->crossed;});
              e->last_wanted = now;
              RCLCPP_INFO(log, "bridging %s (domain %zu) -> %s (domain %zu)%s", e->name.c_str(), e->from, e->out.c_str(), e->to,
                e->on_demand ? ": a subscriber appeared" : "");
            } else if (!wanted && e->sub && (now - e->last_wanted).seconds() > 1.0) {
              e->sub.reset();
              RCLCPP_INFO(log, "stopped %s (domain %zu): no subscriber in domain %zu for 1 s (%zu messages crossed)", e->name.c_str(),
                e->from, e->to, e->crossed);
            }
          } catch (const std::exception & ex) {
            RCLCPP_WARN_THROTTLE(log, *control->get_clock(), 10000, "%s: %s", e->name.c_str(), ex.what());
          }
        }
      });

  executor.spin();
  for (auto & c : contexts) {c->shutdown("done");}
  rclcpp::shutdown();
  return 0;
}
