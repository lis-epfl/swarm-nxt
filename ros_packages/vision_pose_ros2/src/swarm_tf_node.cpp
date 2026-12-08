// swarm_tf_node: the /tf a drone's planner needs, made on the drone, instead of the laptop's /tf (every rigid body at 240 Hz sent to
// every drone). The planner's map builder (mapping_util) is the only reader of /tf on a drone: it publishes no map before it has
// world -> <own frame>, and with depth it also wants world -> <every other drone> to cut them out of its point cloud.
//
//   own pose   PX4's odometry, the estimate the drone flies on (NED/FRD -> z up/FLU, as the planner reads PX4), on /tf as
//              world -> <own_frame> at PX4's rate, from the moment PX4 says its position is valid.
//   relation   where this drone's VIO world lies in that world: from each VIO pose and PX4's pose at the same instant, over the last
//              window_s, the rotation T Rz(psi) (T the room tilt of the calibration, psi the circular mean of yaw(T^-1 R_px4 R_vio^-1)
//              plus mount_yaw) and the pin from the mean positions; the VIO's IMU moved back to the rigid body's origin by the lever arm
//              (vision_pose_node's conventions: on mocap PX4 flies the rigid body). Refreshed at every VIO pose, it follows the VIO's
//              drift.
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
// Replay of the 7 Dec 2026 21:59 flight (nxt3 + nxt6, a ROS domain each, domain_bridge between them): each drone placed the other at
// 30 Hz, 5.1-5.2 cm (median, 9.0-9.3 p90) from that drone's PX4 position; relloc's transforms alone grade 3.4-3.7 cm.
#include <algorithm>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

using geometry_msgs::msg::PointStamped;
using geometry_msgs::msg::PoseWithCovarianceStamped;
using geometry_msgs::msg::TransformStamped;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleOdometry;
using tf2_msgs::msg::TFMessage;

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
    const auto tilt_deg = declare_parameter<std::vector<double>>("room_tilt_deg", {0.0, 0.0});
    window_ = declare_parameter<double>("window_s", 1.0);
    min_pairs_ = static_cast<size_t>(declare_parameter<int>("min_pairs", 3));
    max_clock_ = declare_parameter<double>("max_clock_s", 0.2);
    lock_timeout_ = declare_parameter<double>("lock_timeout_s", 0.5);
    if (own_.empty() || own_id < 0) throw std::invalid_argument("own_frame and own_id (the drone's number) are needed");
    if (room_peers.size() != room_ids.size()) throw std::invalid_argument("room_peers and room_peer_ids must have the same length");
    if (lever.size() != 3 || tilt_deg.size() != 2) throw std::invalid_argument("vio_lever_arm needs 3 values, room_tilt_deg 2");
    if (peers.size() != peer_ids.size()) throw std::invalid_argument("relloc_peers and relloc_peer_ids must have the same length");
    lever_ = Eigen::Vector3d(lever[0], lever[1], lever[2]);
    mount_yaw_ = mount_yaw_deg * M_PI / 180.0;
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
        auto &x = xf_[id];
        x.q = Eigen::Quaterniond(m->transform.rotation.w, m->transform.rotation.x, m->transform.rotation.y, m->transform.rotation.z).normalized();
        x.p = Eigen::Vector3d(m->transform.translation.x, m->transform.translation.y, m->transform.translation.z);
      }));
      pos_subs_.push_back(create_subscription<PointStamped>(base + "/position", 10, [this, id](PointStamped::ConstSharedPtr) { alive_[id] = Now(); }));
      peer_subs_.push_back(create_subscription<TransformStamped>("/swarm_pose/vio/d" + std::to_string(id), sensor,
                                                                 [this, id, frame](TransformStamped::ConstSharedPtr m) { OnPeer(id, frame, *m); }));
    }
    RCLCPP_INFO(get_logger(), "own frame %s (d%ld), sending at %.0f Hz (also in the VIO world: %s), %zu peers through relloc, %zu in the room, lever arm [%.3f %.3f %.3f] m, mount yaw %.2f deg, room tilt [%.2f %.2f] deg",
                own_.c_str(), static_cast<long>(own_id), hz, send_vio ? "yes" : "no", peers.size(), room_peers.size(), lever_.x(), lever_.y(), lever_.z(), mount_yaw_deg, tilt_deg[0], tilt_deg[1]);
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
    v.p = Eigen::Vector3d(P.position.x, P.position.y, P.position.z) - v.q * lever_;  // the rigid body's origin, as the mocap and PX4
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

  void OnPeer(int id, const std::string &frame, const TransformStamped &m) {
    const auto x = xf_.find(id);
    const auto a = alive_.find(id);
    if (!rel_ok_ || x == xf_.end() || a == alive_.end() || Now() - a->second > lock_timeout_) return;
    const Eigen::Vector3d v(m.transform.translation.x, m.transform.translation.y, m.transform.translation.z);
    const Eigen::Quaterniond qv = Eigen::Quaterniond(m.transform.rotation.w, m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z).normalized();
    const Eigen::Vector3d p_vio = x->second.q * v + x->second.p;                 // its VIO world -> this drone's (relloc)
    const Eigen::Vector3d p = rel_q_ * p_vio + rel_p_;                            // this drone's VIO world -> its world
    const Eigen::Quaterniond q = (rel_q_ * x->second.q * qv).normalized();
    PublishPeer(frame, Sec(m.header.stamp), p, q);
  }

  std::string own_, world_;
  Eigen::Vector3d lever_ = Eigen::Vector3d::Zero();
  double mount_yaw_ = 0.0, window_ = 1.0, max_clock_ = 0.2, lock_timeout_ = 0.5, sent_t_ = 0.0;
  size_t min_pairs_ = 3;
  Eigen::Quaterniond tilt_ = Eigen::Quaterniond::Identity(), rel_q_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d rel_p_ = Eigen::Vector3d::Zero();
  bool valid_ = false, rel_ok_ = false;
  std::deque<Pose> px4_;
  std::deque<std::pair<Pose, Pose>> pairs_;  // (VIO, PX4) at the same instant
  std::map<int, Pose> xf_;                    // relloc's latest transform per peer id
  std::map<int, double> alive_;               // when relloc last published a position for the peer (its route to it is live)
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
