#include "lixvo/slam.hpp"
#include "lixvo/frontend_health.hpp"
#include "lixvo/local_optimizer.hpp"
#include <condition_variable>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <filesystem>
#include <fstream>
#include <map>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <thread>

namespace lixvo {
using Odom = nav_msgs::msg::Odometry;
using Points = sensor_msgs::msg::PointCloud2;
using Inertial = sensor_msgs::msg::Imu;
using Wheels = sensor_msgs::msg::JointState;
using Trigger = std_srvs::srv::Trigger;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
Time stamp(const std_msgs::msg::Header &h) {
  return rclcpp::Time(h.stamp).nanoseconds();
}
class Adapter : public rclcpp::Node {
  std::unique_ptr<Slam> slam;
  std::unique_ptr<Windows> windows;
  Filter filter;
  LocalOptimizer localOptimizer;
  std::optional<FrontendHealth> health;
  std::optional<GeometryHealth> geometry;
  FrontendHealth::Level reported = FrontendHealth::Level::Waiting;
  rclcpp::Publisher<Diagnostics>::SharedPtr healthPub;
  rclcpp::TimerBase::SharedPtr healthTimer;
  std::optional<Pose> localOptCorrection;
  std::optional<Time> lastImuTime;
  bool imuMode = false, started = false, graphUsesLocalOpt = false;
  std::string graphOdomSource = "eskf";
  std::deque<Imu> startup;
  std::map<Time, Pose> poses;
  std::map<Time, Points::ConstSharedPtr> clouds;
  std::map<Time, Pose> future;
  std::map<Time, Wheel> pendingWheels;
  Mat wheelGeometry, imuRotation;
  Mat lioToBody = Mat::Identity();
  Vec imuOffset = Vec::Zero(), wheelOffset = Vec::Zero();
  Vec radii;
  double wheelNoise;
  std::string savePath, stablePath;
  bool saveOnExit = false;
  rclcpp::Publisher<Points>::SharedPtr mapCloud;
  Time lastMapCloud = 0;
  rclcpp::Subscription<Odom>::SharedPtr odomSub;
  rclcpp::Subscription<Points>::SharedPtr cloudSub;
  rclcpp::Subscription<Inertial>::SharedPtr imuSub;
  rclcpp::Subscription<Wheels>::SharedPtr wheelSub;
  rclcpp::Publisher<Odom>::SharedPtr local, global, localOptimized;
  rclcpp::Service<Trigger>::SharedPtr saveService;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf;
  struct Input {
    Time t;
    Pose pose;
    Points::ConstSharedPtr points;
  };
  std::deque<Input> queue;
  std::optional<Pose> correction;
  std::mutex mutex;
  std::condition_variable ready;
  bool stop = false, save = false, awaitingRelocalization = false;
  std::thread backend;

  void reportHealth(bool periodic = false) {
    using Level = FrontendHealth::Level;
    using Diagnostic = diagnostic_msgs::msg::DiagnosticStatus;
    const auto &s = health->status();
    if (!periodic && reported == s.level)
      return;
    Diagnostics msg;
    msg.header.stamp = now();
    msg.status.reserve(2);
    auto &d = msg.status.emplace_back();
    d.name = "lixvo/FAST-LIO2";
    d.hardware_id = "lidar_odom";
    switch (s.level) {
    case Level::Waiting:
      d.level = Diagnostic::STALE;
      d.message = "WAITING";
      break;
    case Level::Ok:
      d.level = Diagnostic::OK;
      d.message = "OK";
      break;
    case Level::Degraded:
      d.level = Diagnostic::WARN;
      d.message = "DEGRADED";
      break;
    case Level::Lost:
      d.level = Diagnostic::ERROR;
      d.message = "LOST";
      break;
    }
    auto add = [&](const char *key, std::string value) {
      auto &entry = msg.status.back().values.emplace_back();
      entry.key = key;
      entry.value = std::move(value);
    };
    add("reason", s.reason);
    add("stamp_ns", s.stamp ? std::to_string(*s.stamp) : "n/a");
    add("age_s", std::to_string(s.age));
    add("unhealthy_s", std::to_string(s.unhealthySeconds));
    add("innovation_m", s.positionInnovation ? std::to_string(*s.positionInnovation) : "n/a");
    add("innovation_rad", s.rotationInnovation ? std::to_string(*s.rotationInnovation) : "n/a");
    add("consecutive_bad", std::to_string(s.bad));
    add("consecutive_good", std::to_string(s.good));
    add("rejected", std::to_string(s.rejected));
    if (reported != s.level) {
      if (s.level == Level::Ok)
        RCLCPP_INFO(get_logger(), "FRONTEND_HEALTH OK");
      else
        RCLCPP_WARN(get_logger(), "FRONTEND_HEALTH %s reason=%s bad=%u rejected=%zu",
                    d.message.c_str(), s.reason, s.bad, s.rejected);
      reported = s.level;
    }
    std::optional<GeometryHealth> window;
    {
      std::lock_guard<std::mutex> lock(mutex);
      window = geometry;
    }
    auto &g = msg.status.emplace_back();
    g.name = "lixvo/window_geometry";
    g.hardware_id = "lidar";
    if (!window || !s.stamp || *s.stamp - window->stamp > second || s.age >= 1.) {
      g.level = Diagnostic::STALE;
      g.message = "NO_RECENT_WINDOW";
    } else {
      g.level = window->degraded() ? Diagnostic::WARN : Diagnostic::OK;
      g.message = window->planes < 10 ? "SPARSE" : window->degraded() ? "DEGENERATE" : "OK";
      add("stamp_ns", std::to_string(window->stamp));
      add("planes", std::to_string(window->planes));
      add("min_max_ratio", std::to_string(window->ratio));
      add("weak_body_x", std::to_string(window->weakest.x()));
      add("weak_body_y", std::to_string(window->weakest.y()));
      add("weak_body_z", std::to_string(window->weakest.z()));
    }
    healthPub->publish(msg);
  }
  void invalidOdom() {
    if (health) {
      health->invalid(now().nanoseconds());
      reportHealth();
    }
  }

  void pair() {
    while (!clouds.empty() && !poses.empty()) {
      auto c = clouds.begin();
      auto p = poses.begin();
      if (c->first == p->first) {
        std::lock_guard<std::mutex> lock(mutex);
        if (queue.size() == 12) {
          queue.pop_front();
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                               "backend overloaded, dropping oldest scan");
        }
        queue.push_back({p->first, p->second, c->second});
        ready.notify_one();
        clouds.erase(c);
        poses.erase(p);
      } else if (c->first < p->first)
        clouds.erase(c);
      else
        poses.erase(p);
    }
    while (clouds.size() > 32)
      clouds.erase(clouds.begin());
    while (poses.size() > 32)
      poses.erase(poses.begin());
  }
  void mappingUpdate(const Snapshot &state) {
    const auto &p = *slam->mappingProgress();
    RCLCPP_INFO(get_logger(), "mapping distance=%.2fm local_icp=%zu revisits=%zu/2 ready=%d",
                p.distance, p.localEdges, p.revisits, p.ready);
    if (p.ready && !stablePath.empty()) {
      state.save(stablePath);
      RCLCPP_INFO(get_logger(), "saved stable map %s", stablePath.c_str());
      stablePath.clear();
    }
    const auto t = state.nodes.back().map.end;
    if (!mapCloud->get_subscription_count() || (lastMapCloud && t - lastMapCloud < 2 * second))
      return;
    // Decimated visualization only. The saved graph retains its local clouds.
    Cloud points = state.fused(.12);
    Points msg;
    msg.header.frame_id = "map";
    msg.header.stamp = rclcpp::Time(t);
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> xyz(msg, "x");
    for (const auto &v : points) {
      xyz[0] = v.x();
      xyz[1] = v.y();
      xyz[2] = v.z();
      ++xyz;
    }
    mapCloud->publish(msg);
    lastMapCloud = t;
  }
  void run() {
    for (;;)
      try {
        Input input{};
        bool write = false;
        {
          std::unique_lock<std::mutex> lock(mutex);
          ready.wait(lock, [&] { return stop || save || !queue.empty(); });
          if (stop && queue.empty() && !save)
            return;
          if (save) {
            write = true;
            save = false;
          } else {
            input = std::move(queue.front());
            queue.pop_front();
          }
        }
        if (write) {
          if (!slam->correction())
            throw std::runtime_error("map not initialized or aligned");
          slam->snapshot().save(savePath);
          RCLCPP_INFO(get_logger(), "saved %s", savePath.c_str());
          continue;
        }
        const auto &msg = *input.points;
        Scan scan{input.t, input.pose, {}};
        sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
        for (; x != x.end(); ++x, ++y, ++z) {
          Vec p(*x, *y, *z);
          if (p.allFinite() && p.norm() <= 13.)
            scan.points.push_back(lioToBody * p - imuOffset);
        }
        if (scan.points.empty())
          continue;
        for (auto &s : windows->push(std::move(scan))) {
          auto time = std::chrono::steady_clock::now();
          size_t count = s.frames.size();
          if (healthPub) {
            const auto info = geometryHealth(s);
            std::lock_guard<std::mutex> lock(mutex);
            geometry = info;
          }
          const size_t edgesBefore = slam->snapshot().edges.size();
          bool key = slam->process(std::move(s));
          auto &state = slam->snapshot();
          const auto &coarse = slam->coarseStats();
          if (coarse.attempts || coarse.confirmed)
            RCLCPP_INFO(get_logger(), "BTC_COARSE v%lu attempts=%zu seeds=%zu proposed=%d confirmed=%d",
                        state.version, coarse.attempts, coarse.seeds, coarse.proposed, coarse.confirmed);
          const auto aligned = slam->correction();
          if (awaitingRelocalization && aligned) {
            awaitingRelocalization = false;
            const auto &edge = state.edges.back();
            RCLCPP_INFO(get_logger(),
                        "RELOCALIZATION_SUCCESS map_node=%d live_node=%d map_from_odom_xyz="
                        "%.3f,%.3f,%.3f yaw=%.2fdeg",
                        edge.i, edge.j, aligned->translation().x(), aligned->translation().y(),
                        aligned->translation().z(),
                        std::atan2((*aligned)(1, 0), (*aligned)(0, 0)) * 180. / M_PI);
          }
          for (size_t k = edgesBefore; k < state.edges.size(); ++k) {
            const auto &edge = state.edges[k];
            if (!edge.loop || !edge.active)
              continue;
            const auto &support = slam->loopSupport();
            const auto &noise = slam->loopNoise();
            const bool recount = state.config.btcPostIcpInliers && !state.config.legacy;
            RCLCPP_INFO(get_logger(),
                        "LOOP_SUCCESS from_node=%d to_node=%d translation=%.3f,%.3f,%.3f "
                        "yaw=%.2fdeg sigma_xyz=%.3f sigma_rot=%.3f "
                        "seed_inliers=%d/%d btc_post=%d/%d btc_distributed=%d "
                        "keys=%zu/%zu triangles=%zu/%zu baseline_xy_m=%.3f yaw_lateral_corr=%.4f "
                        "support_var_add=%.3f direction_var_add=%.3f",
                        edge.i, edge.j, edge.z.translation().x(), edge.z.translation().y(),
                        edge.z.translation().z(), std::atan2(edge.z(1, 0), edge.z(0, 0)) * 180. / M_PI,
                        edge.position, edge.rotation, support.forwardSeed, support.reverseSeed,
                        recount ? support.forward : -1, recount ? support.reverse : -1,
                        support.distributed, state.nodes[edge.i].features.keys.size(),
                        state.nodes[edge.j].features.keys.size(),
                        state.nodes[edge.i].features.triangles.size(),
                        state.nodes[edge.j].features.triangles.size(), noise.baseline,
                        noise.yawLateralCorrelation, noise.supportVariance, noise.directionVariance);
          }
          auto dt = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - time);
          RCLCPP_INFO(get_logger(),
                      "v%lu scans=%zu key=%d nodes=%zu stable=%zu factors=%zu gaps=%zu backend=%.2fms "
                      "key_corners=%d key_triangles=%d",
                      state.version, count, key, state.nodes.size(), state.stable.size(),
                      state.edges.size(), windows->gaps, dt.count(),
                      key ? int(state.nodes.back().features.keys.size()) : -1,
                      key ? int(state.nodes.back().features.triangles.size()) : -1);
          {
            std::lock_guard<std::mutex> lock(mutex);
            correction = aligned;
          }
          if (key && slam->mappingProgress() && rclcpp::ok())
            mappingUpdate(state);
        }
      } catch (const std::exception &e) {
        RCLCPP_ERROR(get_logger(), "backend: %s", e.what());
      }
  }
  void publish(Time t, const Pose &p) {
    Odom msg;
    msg.header.stamp = rclcpp::Time(t);
    msg.child_frame_id = "lixvo_body";
    if (imuMode) {
      const Vec velocity = p.linear().transpose() * filter.current().v;
      const Vec omega = filter.angularVelocity();
      auto &twist = msg.twist.twist;
      twist.linear.x = velocity.x();
      twist.linear.y = velocity.y();
      twist.linear.z = velocity.z();
      twist.angular.x = omega.x();
      twist.angular.y = omega.y();
      twist.angular.z = omega.z();
    }
    auto send = [&](const Pose &x, const char *parent, const char *child) {
      geometry_msgs::msg::TransformStamped tr;
      msg.header.frame_id = parent;
      tr.header = msg.header;
      tr.child_frame_id = child;
      auto &v = tr.transform.translation;
      auto &q = tr.transform.rotation;
      v.x = x.translation().x();
      v.y = x.translation().y();
      v.z = x.translation().z();
      Eigen::Quaterniond rot(x.linear());
      q.x = rot.x();
      q.y = rot.y();
      q.z = rot.z();
      q.w = rot.w();
      tf->sendTransform(tr);
    };
    auto output = [&](const Pose &x, auto pub) {
      auto &v = msg.pose.pose.position;
      auto &q = msg.pose.pose.orientation;
      v.x = x.translation().x();
      v.y = x.translation().y();
      v.z = x.translation().z();
      Eigen::Quaterniond rot(x.linear());
      q.x = rot.x();
      q.y = rot.y();
      q.z = rot.z();
      q.w = rot.w();
      pub->publish(msg);
    };
    send(p, "odom", "lixvo_body");
    output(p, local);
    std::optional<Pose> c;
    {
      std::lock_guard<std::mutex> lock(mutex);
      c = correction;
    }
    if (c) {
      const Pose mapFromEskf =
          graphUsesLocalOpt && localOptCorrection ? *c * *localOptCorrection : *c;
      send(mapFromEskf, "map", "odom");
      output(mapFromEskf * p, global);
    }
    if (localOptCorrection) {
      msg.header.frame_id = "odom";
      output(*localOptCorrection * p, localOptimized);
    }
  }
  void fuse() {
    if (!started && !future.empty() && !startup.empty()) {
      auto [t, p] = *future.begin();
      if (startup.back().t < t)
        return;
      if (startup.front().t > t) {
        future.erase(future.begin());
        return;
      }
      auto first = std::lower_bound(startup.begin(), startup.end(), t,
                                    [](const Imu &m, Time time) { return m.t < time; });
      Imu initial = *first;
      if (first->t > t) {
        const auto &prev = *(first - 1);
        const double u = double(t - prev.t) / (first->t - prev.t);
        initial.gyro = prev.gyro + u * (first->gyro - prev.gyro);
        initial.accel = prev.accel + u * (first->accel - prev.accel);
      }
      filter.start(t, p, initial);
      if (health) {
        health->observe(now().nanoseconds(), t, p);
        reportHealth();
      }
      poses[t] = p;
      future.erase(future.begin());
      started = true;
      for (auto &m : startup)
        if (m.t > t && !filter.predict(m)) {
          reset();
          return;
        }
      startup.clear();
      RCLCPP_INFO(get_logger(), "Local ESKF initialized from FAST-LIO2 and external IMU");
    }
    if (!started)
      return;
    while (!pendingWheels.empty() && pendingWheels.begin()->first <= filter.current().t) {
      if (!filter.wheel(pendingWheels.begin()->second))
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "wheel sample outside IMU history, duplicate or invalid");
      pendingWheels.erase(pendingWheels.begin());
    }
    while (!future.empty() && future.begin()->first <= filter.current().t) {
      auto [t, p] = *future.begin();
      future.erase(future.begin());
      // Sample the IMU prediction at the observation stamp before ESKF
      // correction and replay. The latest propagated state may be much newer.
      const auto prediction = health ? filter.at(t) : std::nullopt;
      const bool accepted = filter.lio(t, p);
      if (health) {
        health->observe(now().nanoseconds(), t, p, prediction, accepted);
        reportHealth();
      }
      if (accepted) {
        const auto posterior = filter.stateAt(t);
        Pose graphPose = posterior ? posterior->pose : p;
        if (imuMode && posterior) {
          if (auto optimized = localOptimizer.update(t, *posterior, p)) {
            localOptCorrection = *optimized * posterior->pose.inverse();
            graphPose = *optimized;
          }
        }
        if (posterior)
          poses[t] = graphUsesLocalOpt ? graphPose : posterior->pose;
      } else
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "rejected duplicate, stale, or discontinuous FAST-LIO pose");
    }
    pair();
  }
  void reset() {
    RCLCPP_ERROR(get_logger(), "IMU gap, reinitializing from FAST-LIO2");
    started = false;
    startup.clear();
    future.clear();
    pendingWheels.clear();
    lastImuTime.reset();
    localOptimizer = LocalOptimizer{};
    localOptCorrection.reset();
    poses.clear();
    clouds.clear();
  }
  void onImu(const Inertial &m) {
    auto &g = m.angular_velocity;
    auto &a = m.linear_acceleration;
    Imu sample{stamp(m.header), imuRotation * Vec(g.x, g.y, g.z), imuRotation * Vec(a.x, a.y, a.z)};
    if (!sample.gyro.allFinite() || !sample.accel.allFinite())
      return;
    if (lastImuTime && sample.t <= *lastImuTime)
      return;
    if (lastImuTime && sample.t - *lastImuTime > 10000000)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "external IMU timestamp gap %.1f ms",
                           (sample.t - *lastImuTime) * 1e-6);
    lastImuTime = sample.t;
    if (imuMode)
      localOptimizer.addImu(sample);
    if (!started) {
      if (!startup.empty() && startup.back().t >= sample.t)
        return;
      startup.push_back(sample);
      while (startup.front().t < sample.t - 2 * second)
        startup.pop_front();
    } else if (sample.t <= filter.current().t)
      return;
    else if (!filter.predict(sample)) {
      reset();
      return;
    }
    fuse();
    if (started)
      publish(filter.current().t, filter.current().pose);
  }
  void onOdom(const Odom &msg) {
    if (msg.child_frame_id != "body") {
      RCLCPP_ERROR_ONCE(get_logger(), "expected FAST-LIO2 body");
      invalidOdom();
      return;
    }
    auto &p = msg.pose.pose.position;
    auto &o = msg.pose.pose.orientation;
    Pose x = Pose::Identity();
    x.translation() << p.x, p.y, p.z;
    Eigen::Quaterniond q(o.w, o.x, o.y, o.z);
    if (!x.translation().allFinite() || !(std::abs(q.norm() - 1) < .01)) {
      invalidOdom();
      return;
    }
    // FAST-LIO starts in the initial IMU axes. Express both ends of the
    // relative transform in chassis axes, then shift both origins to the ESKF IMU.
    x.translation() = lioToBody * x.translation();
    x.linear() = lioToBody * q.normalized().toRotationMatrix() * lioToBody.transpose();
    x.translation() += x.linear() * imuOffset - imuOffset;
    Time t = stamp(msg.header);
    if (!imuMode) {
      if (health) {
        health->observe(now().nanoseconds(), t, x);
        reportHealth();
      }
      poses[t] = x;
      pair();
      publish(t, x);
    } else {
      future[t] = x;
      if (future.size() > 32)
        future.erase(future.begin());
      fuse();
    }
  }

public:
  Adapter() : Node("lixvo") {
    auto rpy = declare_parameter<std::vector<double>>("lio_mount_rpy_deg", {0., 0., 0.});
    if (rpy.size() != 3 || !std::all_of(rpy.begin(), rpy.end(), [](double a){ return std::isfinite(a); }))
      throw std::invalid_argument("lio_mount_rpy_deg requires three finite angles");
    constexpr double rad = M_PI / 180.;
    lioToBody = Eigen::AngleAxisd(rpy[2] * rad, Vec::UnitZ()) *
                Eigen::AngleAxisd(rpy[1] * rad, Vec::UnitY()) *
                Eigen::AngleAxisd(rpy[0] * rad, Vec::UnitX());
    Config c;
    WindowConfig w;
    SlamOptions runtime;
    runtime.localIcpRegularization = declare_parameter("local_icp_regularization", false);
    runtime.btcCoarseRegistration = declare_parameter("btc_coarse_registration", false);
    runtime.loopAdaptiveCovariance = declare_parameter("loop_adaptive_covariance", false);
    runtime.loopLongBaselineGuard = declare_parameter("loop_long_baseline_guard", false);
    const bool monitor = declare_parameter("frontend_health", false);
    w.width = declare_parameter<int>("window_ms", 900) * 1000000LL;
    w.hop = declare_parameter<int>("hop_ms", 300) * 1000000LL;
    w.gap = declare_parameter<int>("max_gap_ms", 180) * 1000000LL;
    w.path = declare_parameter("max_path_m", w.path);
    w.turn = declare_parameter("max_turn_rad", w.turn);
    w.voxel = declare_parameter("voxel_m", w.voxel);
    c.legacy = declare_parameter("legacy_features", false);
#if !LIXVO_HAS_RESTRICTED_DESCRIPTORS
    if (!c.legacy)
      throw std::invalid_argument(
          "legacy_features must be true in the compliant build. "
          "Use -DWITH_RESTRICTED_DESCRIPTORS=ON only after reviewing THIRD_PARTY.md");
#endif
    c.btcPlanes = declare_parameter("btc_planes", c.btcPlanes);
    c.btcSummary = declare_parameter("btc_min_occupied", c.btcSummary);
    c.btcResolution = declare_parameter("btc_resolution_m", c.btcResolution);
    c.btcNms = declare_parameter("btc_nms_m", c.btcNms);
    c.btcAdaptiveCorners = declare_parameter("btc_adaptive_corners", c.btcAdaptiveCorners);
    c.btcPostIcpInliers = declare_parameter("btc_post_icp_inliers", c.btcPostIcpInliers);
    c.neighbors = declare_parameter("btc_neighbors", c.neighbors);
    auto &sc = c.context;
    sc.height = declare_parameter("sc_height_m", sc.height);
    sc.range = declare_parameter("sc_range_m", sc.range);
    sc.voxel = declare_parameter("sc_voxel_m", sc.voxel);
    sc.shift = declare_parameter("sc_shift_m", sc.shift);
    sc.copies = declare_parameter("sc_copies", sc.copies);
    sc.searchRatio = declare_parameter("sc_search_ratio", sc.searchRatio);
    sc.shortlist = declare_parameter("sc_shortlist", sc.shortlist);
    sc.rings = declare_parameter("sc_rings", sc.rings);
    sc.sectors = declare_parameter("sc_sectors", sc.sectors);
    sc.longitudinal = declare_parameter("sc_longitudinal", sc.longitudinal);
    sc.lateral = declare_parameter("sc_lateral", sc.lateral);
    sc.countKey = declare_parameter("sc_count_key", sc.countKey);
    c.keys = declare_parameter("keys", c.keys);
    c.triangles = declare_parameter("triangles", c.triangles);
    c.capacity = declare_parameter("capacity", c.capacity);
    c.roi = declare_parameter("roi", true);
    c.loops = declare_parameter("loops", true);
    c.candidates = declare_parameter("candidates", c.candidates);
    c.keyDistance = declare_parameter("key_distance_m", c.keyDistance);
    c.keyTurn = declare_parameter("key_turn_rad", c.keyTurn);
    c.minDice = declare_parameter("min_dice", c.minDice);
    c.minOverlap = declare_parameter("min_overlap", c.minOverlap);
    auto path = declare_parameter<std::string>("load_map", "");
    auto vocab = declare_parameter<std::string>("vocabulary", "");
    savePath = declare_parameter<std::string>("save_path", "lixvo.map");
    stablePath = declare_parameter<std::string>("stable_map_path", "");
    saveOnExit = declare_parameter("save_on_exit", false);
    if (path.empty() && !stablePath.empty() && std::filesystem::exists(stablePath))
      path = stablePath;
    if (!stablePath.empty() && std::filesystem::absolute(savePath).lexically_normal() ==
                                   std::filesystem::absolute(stablePath).lexically_normal())
      throw std::invalid_argument("stable_map_path must differ from save_path");
    if (!path.empty()) {
      auto old = Snapshot::load(path);
      // Existing map descriptors and track indices stay intact. These two
      // session switches affect live queries and verification only.
      old.config.btcAdaptiveCorners = c.btcAdaptiveCorners;
      old.config.btcPostIcpInliers = c.btcPostIcpInliers;
      w = old.windows;
      if (!old.config.loops)
        throw std::runtime_error("cannot localize with loops disabled");
      Relocalization options;
      options.radius = declare_parameter("relocalization_radius_m", options.radius);
      options.yawTolerance = declare_parameter("relocalization_yaw_deg", 45.) * rad;
      auto seed = declare_parameter<std::vector<double>>("map_from_odom_xyyaw_deg", std::vector<double>{});
      if (!seed.empty()) {
        if (seed.size() != 3)
          throw std::invalid_argument("map_from_odom_xyyaw_deg requires [x_m, y_m, yaw_deg]");
        Pose transform = Pose::Identity();
        transform.translation() << seed[0], seed[1], 0.;
        transform.linear() = Eigen::AngleAxisd(seed[2] * rad, Vec::UnitZ()).toRotationMatrix();
        options.mapFromOdom = transform;
        RCLCPP_INFO(get_logger(), "Using window odometry for relocalization, map <- odom: %.2f %.2f %.1f deg",
                    seed[0], seed[1], seed[2]);
      }
      slam = std::make_unique<Slam>(std::move(old), options, runtime);
      awaitingRelocalization = true;
      RCLCPP_INFO(get_logger(), "RELOCALIZATION_SEARCH map=%s nodes=%zu factors=%zu mode=%s",
                  path.c_str(), slam->snapshot().nodes.size(), slam->snapshot().edges.size(),
                  options.mapFromOdom ? "odom_aided" : "blind");
    } else {
      Vocabulary words;
      if (!vocab.empty()) {
        std::ifstream in(vocab);
        std::string tag;
        in >> tag;
        if (tag != vocabularyTag(c))
          throw std::runtime_error("incompatible vocabulary");
        Bits b;
        while (in >> b)
          if (b)
            words.push_back(b);
        if (words.empty())
          throw std::runtime_error("no words");
      }
      const bool online = declare_parameter("online_mapping", true);
      if (!stablePath.empty() && (!online || !c.loops))
        throw std::invalid_argument("stable_map_path requires online_mapping and loops");
      slam = std::make_unique<Slam>(c, words, w, online, runtime);
      if (online)
        mapCloud = create_publisher<Points>("lixvo/map_cloud", rclcpp::QoS(1).transient_local());
      RCLCPP_INFO(get_logger(), "Starting a new map, local submap optimization=%d", online);
    }
    RCLCPP_INFO(get_logger(), "feature pipeline: %s",
                slam->snapshot().config.legacy ? "legacy r4z16" : "BTC z50 + Scan Context++");
    if (!slam->snapshot().config.legacy)
      RCLCPP_INFO(get_logger(), "btc_adaptive_corners=%d btc_post_icp_inliers=%d",
                  c.btcAdaptiveCorners, c.btcPostIcpInliers);
    if (runtime.btcCoarseRegistration && slam->snapshot().config.legacy)
      RCLCPP_WARN(get_logger(), "BTC coarse registration unavailable with legacy features");
    RCLCPP_INFO(get_logger(), "local_icp_regularization=%d btc_coarse_registration=%d frontend_health=%d",
                runtime.localIcpRegularization, runtime.btcCoarseRegistration && !slam->snapshot().config.legacy,
                monitor);
    RCLCPP_INFO(get_logger(), "loop_adaptive_covariance=%d loop_long_baseline_guard=%d",
                runtime.loopAdaptiveCovariance && !slam->snapshot().config.legacy,
                runtime.loopLongBaselineGuard);
    if (monitor) {
      health.emplace(now().nanoseconds());
      healthPub = create_publisher<Diagnostics>("lixvo/frontend_health", 10);
      healthTimer = create_wall_timer(std::chrono::milliseconds(200), [this] {
        health->poll(now().nanoseconds());
        reportHealth(true);
      });
    }
    windows = std::make_unique<Windows>(w);
    tf = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    local = create_publisher<Odom>("lixvo/odom", 10);
    global = create_publisher<Odom>("lixvo/global", 10);
    localOptimized = create_publisher<Odom>("lixvo/local_opt", 10);
    odomSub = create_subscription<Odom>("/Odometry", 32, [this](Odom::ConstSharedPtr m) { onOdom(*m); });
    cloudSub = create_subscription<Points>(
        "/cloud_registered_body", rclcpp::SensorDataQoS(), [this](Points::ConstSharedPtr m) {
          if (m->header.frame_id != "body" || m->data.empty() || m->point_step < 12 ||
              m->row_step != uint64_t(m->width) * m->point_step ||
              m->data.size() != size_t(m->row_step) * m->height || m->is_bigendian) {
            RCLCPP_WARN_ONCE(get_logger(), "expected packed XYZ body cloud");
            return;
          }
          for (auto field : {"x", "y", "z"})
            if (std::none_of(m->fields.begin(), m->fields.end(), [&](auto &f) {
                  return f.name == field && f.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
                         f.offset <= m->point_step - 4;
                }))
              return;
          clouds[stamp(m->header)] = m;
          pair();
        });
    imuMode = declare_parameter("use_external_imu", false);
    graphOdomSource = declare_parameter<std::string>("global_odom_source", "eskf");
    if (graphOdomSource != "eskf" && graphOdomSource != "local_opt")
      throw std::invalid_argument("global_odom_source must be 'eskf' or 'local_opt'");
    graphUsesLocalOpt = graphOdomSource == "local_opt";
    if (graphUsesLocalOpt && !imuMode)
      throw std::invalid_argument("global_odom_source=local_opt requires use_external_imu=true");
    auto offset = [this](const std::string &name) -> Vec {
      auto v = declare_parameter<std::vector<double>>(name, {0., 0., 0.});
      if (v.size() != 3 || !Eigen::Map<const Vec>(v.data()).allFinite())
        throw std::invalid_argument(name + " requires three finite offsets in metres");
      return Eigen::Map<const Vec>(v.data());
    };
    if (imuMode) {
      imuOffset = offset("lio_to_external_imu_m");
      auto r = declare_parameter<std::vector<double>>("imu_to_body", {1, 0, 0, 0, 1, 0, 0, 0, 1});
      if (r.size() != 9)
        throw std::invalid_argument("imu_to_body expects 9 values");
      imuRotation = Eigen::Map<Mat>(r.data()).transpose();
      if (!imuRotation.isUnitary() || imuRotation.determinant() < 0)
        throw std::invalid_argument("invalid IMU rotation");
      imuSub = create_subscription<Inertial>("/mg365/imu", rclcpp::SensorDataQoS().keep_last(500),
                                             [this](Inertial::ConstSharedPtr m) { onImu(*m); });
    }
    const bool useWheels = declare_parameter("use_wheels", false);
    if (useWheels) {
      wheelOffset = offset("imu_to_wheel_origin_m");
      auto g = declare_parameter<std::vector<double>>("wheel_geometry", std::vector<double>{});
      auto r = declare_parameter<std::vector<double>>("wheel_radii", std::vector<double>{});
      wheelNoise = declare_parameter("wheel_sigma", .05);
      if (!imuMode || g.size() != 9 || r.size() != 3)
        throw std::invalid_argument("wheel input requires ESKF, geometry and radii");
      wheelGeometry = Eigen::Map<Mat>(g.data()).transpose();
      radii = Eigen::Map<Vec>(r.data());
      if (!wheelGeometry.allFinite() || !wheelGeometry.fullPivLu().isInvertible() ||
          wheelGeometry.fullPivLu().rcond() < 1e-4 || !radii.allFinite() || !(radii.array() > 0).all() ||
          !std::isfinite(wheelNoise) || !(wheelNoise > 0))
        throw std::invalid_argument("invalid wheel calibration");
      wheelSub = create_subscription<Wheels>("/wheel_states", 32, [this](Wheels::ConstSharedPtr m) {
        if (!started || m->velocity.size() != 3)
          return;
        Vec speed = radii.cwiseProduct(Eigen::Map<const Vec>(m->velocity.data()));
        const Time t = stamp(m->header);
        if (!speed.allFinite() || t > filter.current().t + 100000000 || pendingWheels.size() >= 64) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                               "invalid or unsynchronized wheel sample");
          return;
        }
        pendingWheels.emplace(t, Wheel{t, speed, wheelGeometry, wheelNoise, wheelOffset});
        fuse();
      });
    }
    RCLCPP_INFO(get_logger(), "Local odom: %s, wheels=%d | global: GTSAM iSAM2 Pose3, source=%s",
                imuMode ? "ESKF (M-G365 + FAST-LIO2)" : "FAST-LIO2", useWheels,
                graphOdomSource.c_str());
    if (imuMode)
      RCLCPP_INFO(get_logger(),
                  "Additional local fusion: 2s GTSAM fixed-lag IMU preintegration with "
                  "Schur covariance marginalization; ESKF remains on /lixvo/odom");
    saveService = create_service<Trigger>(
        "lixvo/save", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
          std::lock_guard<std::mutex> lock(mutex);
          res->success = correction.has_value() && !save;
          if (res->success) {
            save = true;
            ready.notify_one();
            res->message = "queued: " + savePath;
          } else
            res->message = "map not aligned or save already queued";
        });
    backend = std::thread(&Adapter::run, this);
  }
  ~Adapter() override {
    {
      std::lock_guard<std::mutex> lock(mutex);
      stop = true;
      ready.notify_one();
    }
    backend.join();
    if (saveOnExit && slam->correction()) {
      try {
        slam->snapshot().save(savePath);
        RCLCPP_INFO(get_logger(), "saved full online graph snapshot %s (%zu nodes, %zu factors)",
                    savePath.c_str(), slam->snapshot().nodes.size(), slam->snapshot().edges.size());
      } catch (const std::exception &e) {
        RCLCPP_ERROR(get_logger(), "map save on exit: %s", e.what());
      }
    }
  }
};
} // namespace lixvo
int main(int argc, char **argv) try {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<lixvo::Adapter>());
  rclcpp::shutdown();
} catch (std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
