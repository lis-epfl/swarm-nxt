// swarm_tf_node: the /tf a drone's planner needs, made on the drone, instead of the laptop's /tf (every rigid body at 240 Hz sent to
// every drone). The planner's map builder (mapping_util) is the only reader of /tf on a drone: it publishes no map before it has
// world -> <own frame>, and with depth it also wants world -> <every other drone> to cut them out of its point cloud.
//
//   own pose   PX4's odometry, the estimate the drone flies on (NED/FRD -> z up/FLU, as the planner reads PX4), on /tf as
//              world -> <own_frame> at PX4's rate, from the moment PX4 says its position is valid.
//   relation   where this drone's VIO world lies in that world: from each VIO pose and PX4's pose at the same instant, over the last
//              window_s, the rotation T Rz(psi) (T the room tilt of the calibration, psi the circular mean of yaw(T^-1 R_px4 R_vio^-1))
//              and the pin from the mean positions. With pose_at_imu (vision_pose_node's, since 18 Dec 2026) PX4 flies the IMU body on
//              the mocap as on the VIO: the VIO is taken as it comes. Without it (as before) PX4 on the mocap flies the rigid body: the
//              VIO's IMU is moved back to the rigid body's origin by the lever arm and mount_yaw is added to psi (which, on the VIO,
//              counted the mount yaw twice). Refreshed at every VIO pose, it follows the VIO's drift.
//   send       rate_hz times a second, PX4's latest pose, unless it was sent already, on /swarm_pose/room/d<own_id>
//              (in its world, the room), and with send_vio the same pose in the own VIO world (relation^-1 applied to it: fresh, and
//              in the frame relloc's transforms map) on /swarm_pose/vio/d<own_id>. The fleet bridge offers both to every other drone;
//              one is on the radio only while that drone's swarm_tf_node subscribes to it. Named by the drone's number, as relloc's
//              topics: a recorder pattern like /nxt1 would also take /swarm_pose/nxt10, and a second subscriber is a second copy
//              of every packet on the radio.
//   peers      relloc_peers: a peer's VIO-world pose through relloc's transform for it (<relloc_prefix><id>/transform: its VIO world
//              -> this drone's, published when it changes, about once a second), then through this drone's relation; only while
//              relloc says it holds a route to that peer: its position for the peer (<relloc_prefix><id>/position, 10 Hz, one per
//              heartbeat of the peer) came within lock_timeout_s. room_peers: a peer's pose in its world used as it is (all the
//              drones' worlds are the room: the mocap, or a VIO placed in the room). On /tf as world -> <peer frame>, stamped with the
//              peer's sample time (the drones' clocks follow the laptop's, as for the mocap); a pose not newer than the last one
//              published for that peer is left out.
//
//   trajectories  (own_agent, relloc_peer_agents; 16 Dec 2026) the planners' trajectories between two relloc drones that do not
//              both fly on the mocap: this drone's own (/agent_<own_agent>/traj_full, in the world it flies in) goes out converted
//              into its VIO world (relation^-1, exact: the drone knows its own) on /agent_<own_agent>/traj_vio, which the bridge offers
//              to every other relloc drone; a peer's arrives on /agent_<k>/traj_vio and is put into this drone's world through relloc's
//              transform for it and this drone's relation, on /agent_<k>/traj_relloc (local), only while relloc holds a route to it
//              (the lock_timeout_s rule of the poses). On the 8 Dec 2026 flight (vio_nav emulated) that mapping put the trajectories'
//              points 3.7 cm (median) / 12.5 cm (worst) from where the senders were, against 7.8 / 17.5 cm and growing as received.
//   tracked    tracked_topic (local, 10 Hz): the relloc peers placed through relloc right now, frame names separated by spaces. The
//              planner waits for and avoids those of them (room peers always), the map builder cuts them out of its depth cloud.
//   links      links_topic (1 Hz, ~100 bytes, for the ground station's swarm map): this drone's number and, per other drone, how it is
//              placed: relloc (live or not), room (both on the mocap), none (no common frame: kept in the depth map, not avoided by
//              trajectory).
//
// Replay of the 7 Dec 2026 21:59 flight (nxt3 + nxt6, a ROS domain each, domain_bridge between them): each drone placed the other at
// 30 Hz, 5.1-5.2 cm (median, 9.0-9.3 p90) from that drone's PX4 position; relloc's transforms alone grade 3.4-3.7 cm.
#include <algorithm>
#include <cmath>
#include <deque>
#include <map>
#include <sstream>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <multi_agent_planner_msgs/msg/trajectory.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

using geometry_msgs::msg::PointStamped;
using geometry_msgs::msg::PoseWithCovarianceStamped;
using geometry_msgs::msg::TransformStamped;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleOdometry;
using tf2_msgs::msg::TFMessage;
using multi_agent_planner_msgs::msg::Trajectory;
using StringMsg = std_msgs::msg::String;

namespace {

struct Pose {
  double t = 0.0;  // s
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
};

double Yaw(const Eigen::Quaterniond &q) {
  const Eigen::Matrix3d R = q.toRotationMatrix();
  return std::atan2(R(1, 0), R(0, 0));
}

Eigen::Quaterniond Rz(double a) { return Eigen::Quaterniond(Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ())); }

Eigen::Quaterniond Tilt(double x, double y) {  // vision_pose_core's: about the axis (x, y, 0), by its length (radians)
  const double a = std::hypot(x, y);
  if (a == 0.0) return Eigen::Quaterniond::Identity();
  return Eigen::Quaterniond(Eigen::AngleAxisd(a, Eigen::Vector3d(x / a, y / a, 0.0)));
}

double Sec(const builtin_interfaces::msg::Time &s) { return s.sec + 1e-9 * s.nanosec; }

// a planner trajectory moved by x -> R x + t: positions, velocities and accelerations of every state, the yaw as the heading turned by
// R; stamps and timing untouched (the planners' synchronisation reads them)
Trajectory Moved(const Trajectory &in, const Eigen::Quaterniond &R, const Eigen::Vector3d &t) {
  Trajectory out = in;
  const Eigen::Matrix3d M = R.toRotationMatrix();
  for (auto &st : out.states) {
    if (st.position.size() >= 3) {
      const Eigen::Vector3d p = M * Eigen::Vector3d(st.position[0], st.position[1], st.position[2]) + t;
      st.position[0] = p.x(), st.position[1] = p.y(), st.position[2] = p.z();
    }
    if (st.velocity.size() >= 3) {
      const Eigen::Vector3d v = M * Eigen::Vector3d(st.velocity[0], st.velocity[1], st.velocity[2]);
      st.velocity[0] = v.x(), st.velocity[1] = v.y(), st.velocity[2] = v.z();
    }
    if (st.acceleration.size() >= 3) {
      const Eigen::Vector3d a = M * Eigen::Vector3d(st.acceleration[0], st.acceleration[1], st.acceleration[2]);
      st.acceleration[0] = a.x(), st.acceleration[1] = a.y(), st.acceleration[2] = a.z();
    }
  }
  const Eigen::Vector3d h = M * Eigen::Vector3d(std::cos(in.yaw), std::sin(in.yaw), 0.0);
  out.yaw = std::atan2(h.y(), h.x());
  return out;
}

builtin_interfaces::msg::Time Stamp(double t) {
  builtin_interfaces::msg::Time s;
  s.sec = static_cast<int32_t>(std::floor(t));
  s.nanosec = static_cast<uint32_t>(std::min(999999999.0, std::round((t - std::floor(t)) * 1e9)));
  return s;
}

}  // namespace

class SwarmTf : public rclcpp::Node {
 public:
  SwarmTf() : Node("swarm_tf") {
    own_ = declare_parameter<std::string>("own_frame", "");
    world_ = declare_parameter<std::string>("world_frame", "world");
    const double hz = declare_parameter<double>("rate_hz", 30.0);
    const int64_t own_id = declare_parameter<int64_t>("own_id", -1);
    const bool send_vio = declare_parameter<bool>("send_vio", false);
    const auto room_peers = declare_parameter<std::vector<std::string>>("room_peers", std::vector<std::string>{});
    const auto room_ids = declare_parameter<std::vector<int64_t>>("room_peer_ids", std::vector<int64_t>{});
    const auto peers = declare_parameter<std::vector<std::string>>("relloc_peers", std::vector<std::string>{});
    const auto peer_ids = declare_parameter<std::vector<int64_t>>("relloc_peer_ids", std::vector<int64_t>{});
    const auto relloc_prefix = declare_parameter<std::string>("relloc_prefix", "");
    const auto vio_topic = declare_parameter<std::string>("vio_topic", "/vio/poseimu");
    const auto lever = declare_parameter<std::vector<double>>("vio_lever_arm", {0.0, 0.0, 0.0});
    const double mount_yaw_deg = declare_parameter<double>("mount_yaw_deg", 0.0);
    // vision_pose_node's pose_at_imu: PX4 flies the IMU body (true) or, on the mocap, the rigid body (false)
    pose_at_imu_ = declare_parameter<bool>("pose_at_imu", true);
    const auto tilt_deg = declare_parameter<std::vector<double>>("room_tilt_deg", {0.0, 0.0});
    window_ = declare_parameter<double>("window_s", 1.0);
    min_pairs_ = static_cast<size_t>(declare_parameter<int>("min_pairs", 3));
    max_clock_ = declare_parameter<double>("max_clock_s", 0.2);
    lock_timeout_ = declare_parameter<double>("lock_timeout_s", 0.5);
    // a change of relloc's transform that moves the peer's present position by more than this (the planner's slack cap for
    // relloc pairs, 5 cm; relloc's own steps outside lock changes are ~0.2 cm) is a jump: the peer is marked
    // "<frame>!" once in the tracked set, and the planner and the map builder take it as joining again (16 Dec 2026)
    jump_m_ = declare_parameter<double>("relloc_jump_m", 0.05);
    own_agent_ = declare_parameter<int64_t>("own_agent", -1);  // this drone's planner index: its topics are /agent_<index>/...
    const auto peer_agents = declare_parameter<std::vector<int64_t>>("relloc_peer_agents", std::vector<int64_t>{});
    const auto none_ids = declare_parameter<std::vector<int64_t>>("none_peer_ids", std::vector<int64_t>{});
    const auto room_mode_ids = declare_parameter<std::vector<int64_t>>("room_mode_ids", std::vector<int64_t>{});  // links: room pairs
    const auto tracked_topic = declare_parameter<std::string>("tracked_topic", own_.empty() ? "" : "/" + own_ + "/swarm_tf/tracked");
    const auto links_topic = declare_parameter<std::string>("links_topic", own_.empty() ? "" : "/" + own_ + "/swarm_tf/links");
    if (own_.empty() || own_id < 0) throw std::invalid_argument("own_frame and own_id (the drone's number) are needed");
    if (room_peers.size() != room_ids.size()) throw std::invalid_argument("room_peers and room_peer_ids must have the same length");
    if (lever.size() != 3 || tilt_deg.size() != 2) throw std::invalid_argument("vio_lever_arm needs 3 values, room_tilt_deg 2");
    if (peers.size() != peer_ids.size()) throw std::invalid_argument("relloc_peers and relloc_peer_ids must have the same length");
    if (!peer_agents.empty() && peer_agents.size() != peers.size())
      throw std::invalid_argument("relloc_peer_agents (when given) must have the length of relloc_peers");
    own_id_ = own_id;
    for (const auto n : (room_mode_ids.empty() ? room_ids : room_mode_ids)) room_ids_.push_back(static_cast<int>(n));
    for (const auto n : none_ids) none_ids_.push_back(static_cast<int>(n));
    // with pose_at_imu PX4 and the VIO describe the same body: nothing to move or turn
    lever_ = pose_at_imu_ ? Eigen::Vector3d::Zero() : Eigen::Vector3d(lever[0], lever[1], lever[2]);
    mount_yaw_ = pose_at_imu_ ? 0.0 : mount_yaw_deg * M_PI / 180.0;
    tilt_ = Tilt(tilt_deg[0] * M_PI / 180.0, tilt_deg[1] * M_PI / 180.0);

    tf_ = create_publisher<TFMessage>("/tf", 100);  // reliable: the map builder subscribes reliable
    const auto sensor = rclcpp::SensorDataQoS();
    local_ = create_subscription<VehicleLocalPosition>("/fmu/out/vehicle_local_position", sensor,
                                                       [this](VehicleLocalPosition::ConstSharedPtr m) { valid_ = m->xy_valid && m->z_valid; });
    odom_ = create_subscription<VehicleOdometry>("/fmu/out/vehicle_odometry", sensor,
                                                 [this](VehicleOdometry::ConstSharedPtr m) { OnPx4(*m); });
    vio_ = create_subscription<PoseWithCovarianceStamped>(vio_topic, sensor, [this](PoseWithCovarianceStamped::ConstSharedPtr m) { OnVio(*m); });
    // the bridge offers both to every other drone (drone_bridge_config.yaml.j2); on the radio only while one subscribes
    radio_ = create_publisher<TransformStamped>("/swarm_pose/room/d" + std::to_string(own_id), sensor);
    if (send_vio) radio_vio_ = create_publisher<TransformStamped>("/swarm_pose/vio/d" + std::to_string(own_id), sensor);
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / hz), [this] { Send(); });
    // this drone's own trajectory into its VIO world, for the relloc drones (the bridge offers it to them; on the radio only while one
    // subscribes, and one does only for a pair that does not both fly on the mocap: drone_launch.py.j2)
    if (send_vio && own_agent_ >= 0) {
      const std::string a = "/agent_" + std::to_string(own_agent_);
      traj_vio_pub_ = create_publisher<Trajectory>(a + "/traj_vio", 10);
      traj_own_sub_ = create_subscription<Trajectory>(a + "/traj_full", 10, [this](Trajectory::ConstSharedPtr m) { OnOwnTraj(*m); });
    }
    if (!tracked_topic.empty()) tracked_pub_ = create_publisher<StringMsg>(tracked_topic, 10);
    if (!links_topic.empty()) links_pub_ = create_publisher<StringMsg>(links_topic, 10);
    status_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { PublishStatus(); });
    for (size_t i = 0; i < room_peers.size(); ++i) {
      const std::string frame = room_peers[i];
      if (frame.empty() || frame == own_) continue;
      peer_subs_.push_back(create_subscription<TransformStamped>("/swarm_pose/room/d" + std::to_string(room_ids[i]), sensor, [this, frame](TransformStamped::ConstSharedPtr m) {
        PublishPeer(frame, Sec(m->header.stamp), Eigen::Vector3d(m->transform.translation.x, m->transform.translation.y, m->transform.translation.z),
                    Eigen::Quaterniond(m->transform.rotation.w, m->transform.rotation.x, m->transform.rotation.y, m->transform.rotation.z).normalized());
      }));
    }
    for (size_t i = 0; i < peers.size(); ++i) {
      const std::string frame = peers[i];
      const int id = static_cast<int>(peer_ids[i]);
      if (frame.empty() || frame == own_) continue;
      const std::string base = relloc_prefix + std::to_string(id);
      subs_.push_back(create_subscription<TransformStamped>(base + "/transform", 10, [this, id](TransformStamped::ConstSharedPtr m) {
        Pose n;
        n.q = Eigen::Quaterniond(m->transform.rotation.w, m->transform.rotation.x, m->transform.rotation.y, m->transform.rotation.z).normalized();
        n.p = Eigen::Vector3d(m->transform.translation.x, m->transform.translation.y, m->transform.translation.z);
        const auto old = xf_.find(id);
        if (old != xf_.end() && Live(id)) {
          const Eigen::Vector3d v = peer_vio_[id];   // the peer's latest position in its VIO world (0 before the first)
          if (((n.q * v + n.p) - (old->second.q * v + old->second.p)).norm() > jump_m_) jumped_[id] = true;
        }
        xf_[id] = n;
      }));
      pos_subs_.push_back(create_subscription<PointStamped>(base + "/position", 10, [this, id](PointStamped::ConstSharedPtr) { alive_[id] = Now(); }));
      peer_subs_.push_back(create_subscription<TransformStamped>("/swarm_pose/vio/d" + std::to_string(id), sensor,
                                                                 [this, id, frame](TransformStamped::ConstSharedPtr m) { OnPeer(id, frame, *m); }));
      relloc_frames_[id] = frame;
      if (!peer_agents.empty()) {
        const std::string a = "/agent_" + std::to_string(peer_agents[i]);
        traj_relloc_pubs_[id] = create_publisher<Trajectory>(a + "/traj_relloc", 10);
        traj_subs_.push_back(create_subscription<Trajectory>(a + "/traj_vio", 10, [this, id](Trajectory::ConstSharedPtr m) { OnPeerTraj(id, *m); }));
      }
    }
    RCLCPP_INFO(get_logger(), "own frame %s (d%ld), sending at %.0f Hz (also in the VIO world: %s), %zu peers through relloc, %zu in the room, pose point %s, VIO moved by [%.3f %.3f %.3f] m and turned by %.2f deg, room tilt [%.2f %.2f] deg",
                own_.c_str(), static_cast<long>(own_id), hz, send_vio ? "yes" : "no", peers.size(), room_peers.size(),
                pose_at_imu_ ? "the IMU" : "the rigid body's origin", -lever_.x(), -lever_.y(), -lever_.z(), mount_yaw_ * 180.0 / M_PI,
                tilt_deg[0], tilt_deg[1]);
    RCLCPP_INFO(get_logger(), "trajectories: own into the VIO world %s, %zu peers' through relloc; %zu drones without a common frame (not placed); tracked on '%s', links on '%s'",
                traj_vio_pub_ ? "yes" : "no", traj_relloc_pubs_.size(), none_ids_.size(), tracked_topic.c_str(), links_topic.c_str());
  }

 private:
  double Now() { return get_clock()->now().seconds(); }

  void Publish(const std::string &child, double t, const Eigen::Vector3d &p, const Eigen::Quaterniond &q) {
    TFMessage m;
    m.transforms.resize(1);
    auto &x = m.transforms[0];
    x.header.stamp = Stamp(t);
    x.header.frame_id = world_;
    x.child_frame_id = child;
    x.transform.translation.x = p.x();
    x.transform.translation.y = p.y();
    x.transform.translation.z = p.z();
    x.transform.rotation.w = q.w();
    x.transform.rotation.x = q.x();
    x.transform.rotation.y = q.y();
    x.transform.rotation.z = q.z();
    tf_->publish(m);
  }

  void PublishPeer(const std::string &frame, double t, const Eigen::Vector3d &p, const Eigen::Quaterniond &q) {
    double &last = peer_t_[frame];
    if (t <= last || !std::isfinite(p.sum() + q.coeffs().sum())) return;  // a repeated or late pose: tf2 would refuse or sort it in
    last = t;
    Publish(frame, t, p, q);
  }

  void OnPx4(const VehicleOdometry &m) {
    const auto &p = m.position;
    const auto &q = m.q;
    if (!valid_ || !std::isfinite(p[0] + p[1] + p[2] + q[0] + q[1] + q[2] + q[3])) return;
    double t = 1e-6 * static_cast<double>(m.timestamp_sample);
    const double now = Now();
    if (std::abs(now - t) > max_clock_) t = now;  // PX4's clock not (yet) synchronised to this computer's
    Pose s;
    s.t = t;
    s.p = Eigen::Vector3d(p[0], -p[1], -p[2]);
    s.q = Eigen::Quaterniond(q[0], q[1], -q[2], -q[3]).normalized();
    if (!px4_.empty() && s.t <= px4_.back().t) return;
    px4_.push_back(s);
    while (!px4_.empty() && px4_.front().t < t - 2.0) px4_.pop_front();
    Publish(own_, s.t, s.p, s.q);
  }

  bool Px4At(double t, Pose *out) const {  // PX4's pose at t, interpolated
    if (px4_.size() < 2 || t < px4_.front().t || t > px4_.back().t) return false;
    auto it = std::lower_bound(px4_.begin(), px4_.end(), t, [](const Pose &a, double v) { return a.t < v; });
    if (it == px4_.begin()) it = std::next(it);
    const Pose &b = *it, &a = *std::prev(it);
    const double u = (b.t > a.t) ? (t - a.t) / (b.t - a.t) : 0.0;
    out->t = t;
    out->p = a.p + u * (b.p - a.p);
    out->q = a.q.slerp(u, b.q);
    return true;
  }

  void OnVio(const PoseWithCovarianceStamped &m) {
    const double t = Sec(m.header.stamp);
    const auto &P = m.pose.pose;
    Pose v;
    v.t = t;
    v.q = Eigen::Quaterniond(P.orientation.w, P.orientation.x, P.orientation.y, P.orientation.z).normalized();
    v.p = Eigen::Vector3d(P.position.x, P.position.y, P.position.z) - v.q * lever_;  // the point PX4 flies (lever_ 0 with pose_at_imu)
    Pose x;
    if (!std::isfinite(v.p.sum() + v.q.coeffs().sum()) || !Px4At(t, &x)) return;
    pairs_.push_back({v, x});
    while (!pairs_.empty() && pairs_.front().first.t < t - window_) pairs_.pop_front();
    if (pairs_.size() < min_pairs_) return;
    double s = 0.0, c = 0.0;
    Eigen::Vector3d pv = Eigen::Vector3d::Zero(), pm = Eigen::Vector3d::Zero();
    for (const auto &pr : pairs_) {
      const double y = Yaw(tilt_.conjugate() * pr.second.q * pr.first.q.conjugate());
      s += std::sin(y);
      c += std::cos(y);
      pv += pr.first.p;
      pm += pr.second.p;
    }
    pv /= static_cast<double>(pairs_.size());
    pm /= static_cast<double>(pairs_.size());
    rel_q_ = (tilt_ * Rz(std::atan2(s, c) + mount_yaw_)).normalized();
    rel_p_ = pm - rel_q_ * pv;
    rel_ok_ = true;
  }

  static TransformStamped Msg(double t, const std::string &frame, const std::string &child, const Eigen::Vector3d &p, const Eigen::Quaterniond &q) {
    TransformStamped m;
    m.header.stamp = Stamp(t);
    m.header.frame_id = frame;
    m.child_frame_id = child;
    m.transform.translation.x = p.x();
    m.transform.translation.y = p.y();
    m.transform.translation.z = p.z();
    m.transform.rotation.w = q.w();
    m.transform.rotation.x = q.x();
    m.transform.rotation.y = q.y();
    m.transform.rotation.z = q.z();
    return m;
  }

  void Send() {
    if (px4_.empty() || px4_.back().t <= sent_t_ || Now() - px4_.back().t > 0.1) return;  // sent already, or over 100 ms old
    const Pose &s = px4_.back();
    sent_t_ = s.t;
    radio_->publish(Msg(s.t, world_, own_, s.p, s.q));
    if (radio_vio_ && rel_ok_)
      radio_vio_->publish(Msg(s.t, own_ + "/vio", own_, rel_q_.conjugate() * (s.p - rel_p_), (rel_q_.conjugate() * s.q).normalized()));
  }

  // relloc holds a route to the peer: its transform is known and its position for the peer came within lock_timeout_s
  bool Live(int id) {
    const auto x = xf_.find(id);
    const auto a = alive_.find(id);
    return rel_ok_ && x != xf_.end() && a != alive_.end() && Now() - a->second <= lock_timeout_;
  }

  void OnOwnTraj(const Trajectory &m) {  // the world it flies in -> its VIO world: relation^-1
    if (!rel_ok_ || !traj_vio_pub_) return;
    const Eigen::Quaterniond Ri = rel_q_.conjugate();
    traj_vio_pub_->publish(Moved(m, Ri, -(Ri * rel_p_)));
  }

  void OnPeerTraj(int id, const Trajectory &m) {  // its VIO world -> this drone's (relloc) -> the world this drone flies in (relation)
    const auto pub = traj_relloc_pubs_.find(id);
    if (pub == traj_relloc_pubs_.end() || !Live(id)) return;
    const Pose &x = xf_[id];
    pub->second->publish(Moved(m, (rel_q_ * x.q).normalized(), rel_q_ * x.p + rel_p_));
  }

  void PublishStatus() {
    std::ostringstream tr;
    for (const auto &f : relloc_frames_) {
      if (Live(f.first)) {
        tr << (tr.tellp() > 0 ? " " : "") << f.second << (jumped_[f.first] ? "!" : "");
        jumped_[f.first] = false;
      }
    }
    if (tracked_pub_) {
      StringMsg m;
      m.data = tr.str();
      tracked_pub_->publish(m);
    }
    if (!links_pub_ || ++status_n_ % 10 != 0) return;  // the links once a second
    std::ostringstream js;
    js << "{\"d\":" << own_id_ << ",\"relloc\":{";
    bool first = true;
    for (const auto &f : relloc_frames_) {
      js << (first ? "" : ",") << "\"" << f.first << "\":" << (Live(f.first) ? 1 : 0);
      first = false;
    }
    js << "},\"room\":[";
    for (size_t i = 0; i < room_ids_.size(); ++i) js << (i ? "," : "") << room_ids_[i];
    js << "],\"none\":[";
    for (size_t i = 0; i < none_ids_.size(); ++i) js << (i ? "," : "") << none_ids_[i];
    js << "]}";
    StringMsg m;
    m.data = js.str();
    links_pub_->publish(m);
  }

  void OnPeer(int id, const std::string &frame, const TransformStamped &m) {
    if (!Live(id)) return;
    const auto x = xf_.find(id);
    const Eigen::Vector3d v(m.transform.translation.x, m.transform.translation.y, m.transform.translation.z);
    peer_vio_[id] = v;
    const Eigen::Quaterniond qv = Eigen::Quaterniond(m.transform.rotation.w, m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z).normalized();
    const Eigen::Vector3d p_vio = x->second.q * v + x->second.p;                 // its VIO world -> this drone's (relloc)
    const Eigen::Vector3d p = rel_q_ * p_vio + rel_p_;                            // this drone's VIO world -> its world
    const Eigen::Quaterniond q = (rel_q_ * x->second.q * qv).normalized();
    PublishPeer(frame, Sec(m.header.stamp), p, q);
  }

  std::string own_, world_;
  bool pose_at_imu_ = true;
  Eigen::Vector3d lever_ = Eigen::Vector3d::Zero();
  double mount_yaw_ = 0.0, window_ = 1.0, max_clock_ = 0.2, lock_timeout_ = 0.5, sent_t_ = 0.0;
  size_t min_pairs_ = 3;
  Eigen::Quaterniond tilt_ = Eigen::Quaterniond::Identity(), rel_q_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d rel_p_ = Eigen::Vector3d::Zero();
  bool valid_ = false, rel_ok_ = false;
  std::deque<Pose> px4_;
  std::deque<std::pair<Pose, Pose>> pairs_;  // (VIO, PX4) at the same instant
  std::map<int, Pose> xf_;                    // relloc's latest transform per peer id
  std::map<int, Eigen::Vector3d> peer_vio_;   // the peer's latest position in its own VIO world
  std::map<int, bool> jumped_;                // relloc's transform jumped since the last tracked set
  double jump_m_ = 0.05;
  std::map<int, double> alive_;               // when relloc last published a position for the peer (its route to it is live)
  int64_t own_agent_ = -1, own_id_ = -1;
  unsigned status_n_ = 0;
  std::vector<int> room_ids_, none_ids_;
  std::map<int, std::string> relloc_frames_;  // relloc peer number -> frame
  rclcpp::Publisher<Trajectory>::SharedPtr traj_vio_pub_;
  rclcpp::Subscription<Trajectory>::SharedPtr traj_own_sub_;
  std::map<int, rclcpp::Publisher<Trajectory>::SharedPtr> traj_relloc_pubs_;
  std::vector<rclcpp::Subscription<Trajectory>::SharedPtr> traj_subs_;
  rclcpp::Publisher<StringMsg>::SharedPtr tracked_pub_, links_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  std::map<std::string, double> peer_t_;      // stamp of the last pose published for a peer frame
  rclcpp::Publisher<TFMessage>::SharedPtr tf_;
  rclcpp::Publisher<TransformStamped>::SharedPtr radio_, radio_vio_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr local_;
  rclcpp::Subscription<VehicleOdometry>::SharedPtr odom_;
  rclcpp::Subscription<PoseWithCovarianceStamped>::SharedPtr vio_;
  std::vector<rclcpp::Subscription<TransformStamped>::SharedPtr> subs_, peer_subs_;
  std::vector<rclcpp::Subscription<PointStamped>::SharedPtr> pos_subs_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SwarmTf>());
  rclcpp::shutdown();
  return 0;
}
