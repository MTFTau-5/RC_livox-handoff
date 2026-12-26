#include "lixvo/slam.hpp"
#include "lixvo/frontend_health.hpp"
#include <chrono>
#include <filesystem>
#include <iostream>
#include <random>
#include <stdexcept>
#include <unistd.h>
using namespace lixvo;
#define CHECK(x)                                                                                        \
  do {                                                                                                  \
    if (!(x))                                                                                           \
      throw std::runtime_error(std::string(#x) + " line " + std::to_string(__LINE__));                  \
  } while (0)
Pose pose(double x = 0, double y = 0, double yaw = 0) {
  Pose p = Pose::Identity();
  p.translation() << x, y, 0;
  p.linear() = expSO3(Vec(0, 0, yaw));
  return p;
}
void windows() {
  Windows w;
  int n = 0;
  Vec point(4, -1, 1);
  for (int i = 0; i < 20; i++) {
    double t = i * .1;
    auto p = pose(t, 0, t);
    for (auto &s : w.push({i * 100000000LL, p, {p.inverse() * point}})) {
      CHECK(s.frames.size() == 9 && s.frames.front() == n * 300000000LL &&
            s.frames.back() == s.end - 100000000);
      for (auto &q : s.cloud)
        CHECK((s.odom * q - point).norm() < 1e-9);
      ++n;
    }
  }
  CHECK(n == 4);
  CHECK(w.push({1900000000, pose(), {point}}).empty() && w.rejected == 1);
  CHECK(w.push({3 * second, pose(), {point}}).empty() && w.gaps == 1);
  Windows fast;
  for (int i = 0; i <= 10; i++)
    for (auto &s : fast.push({i * 95000000LL, pose(i * .3), {point}})) {
      CHECK(s.frames.size() == 5 && std::abs(s.odom.translation().x() - 900. / 95 * .3) < 1e-9);
    }
}
void filter() {
  Filter a, b;
  Imu m{0, Vec::Zero(), Vec(0, 0, 9.80665)};
  for (auto *f : {&a, &b})
    f->start(0, pose(), m);
  for (int i = 1; i <= 80; i++) {
    m.t = i * 10000000;
    CHECK(a.predict(m) && b.predict(m));
    if (i == 31)
      CHECK(a.lio(305000000, pose(.1)));
    if (i == 60)
      CHECK(a.lio(m.t, pose(.18)) && b.lio(m.t, pose(.18)));
  }
  CHECK(b.lio(305000000, pose(.1)));
  CHECK(b.current().pose.matrix().isApprox(a.current().pose.matrix()));
  CHECK(!b.lio(305000000, pose(.1)) && b.at(305000000));
  Wheel w{m.t, Vec::Zero(), Mat::Zero(), .05};
  CHECK(!b.wheel(w));
  w.geometry << 1, 0, .25, 0, 1, .2, -1, 0, .25;
  CHECK(b.wheel(w));
  CHECK(!a.predict(m));

  // A delayed wheel observation between IMU ticks must reproduce the
  // synchronous solution, including angular velocity at a displaced axle.
  Filter delayed, sync;
  const Vec lever(-.15, 0, -1.);
  auto measurement = [](Time t) {
    return Imu{t, Vec(0, 0, t * 1e-8), Vec(0, 0, 9.80665)};
  };
  for (auto *f : {&delayed, &sync})
    f->start(0, pose(), measurement(0));
  const Time mid = 15000000;
  Vec speed = measurement(mid).gyro.cross(lever);
  speed.z() = measurement(mid).gyro.z();
  Wheel wheel{mid, w.geometry * speed, w.geometry, .02, lever};
  for (int i = 1; i <= 8; i++) {
    if (i == 2) {
      CHECK(sync.predict(measurement(mid)));
      CHECK(sync.wheel(wheel));
    }
    CHECK(sync.predict(measurement(i * 10000000)));
    CHECK(delayed.predict(measurement(i * 10000000)));
  }
  CHECK(delayed.wheel(wheel));
  CHECK(delayed.current().cov.isApprox(sync.current().cov));
  CHECK(delayed.current().pose.matrix().isApprox(pose(0, 0, .032).matrix()));
  CHECK(delayed.current().v.norm() < 1e-10);
  CHECK(std::abs(delayed.angularVelocity().z() - .8) < 1e-10);
  CHECK(!delayed.predict(measurement(second)));
}
Cloud room() {
  Cloud c;
  for (int i = -60; i <= 60; i++)
    for (int j = -60; j <= 60; j++) {
      c.emplace_back(i * .075, j * .075, -1);
      if (j >= -13 && j < 32) {
        c.emplace_back(-4.5, i * .075, j * .075);
        c.emplace_back(i * .075, 4.5, j * .075);
        c.emplace_back(4.5, i * .075, j * .075);
        c.emplace_back(i * .075, -4.5, j * .075);
      }
    }
  for (int k = 0; k < 21; k++) {
    double x = -3.6 + (k % 5) * 1.6 + .07 * (k % 3), y = -3.7 + (k / 5) * 1.65 + .13 * (k % 4);
    for (int i = -3; i <= 3; i++)
      for (int j = -12; j < 4 + (k * 7) % 25; j++) {
        c.emplace_back(x + .07 * i, y, j * .075);
        c.emplace_back(x, y + .07 * i, j * .075);
      }
  }
  return c;
}
Submap scan(Time t, Pose actual = pose(), Pose odom = pose()) {
  static const auto cloud = room();
  Submap s{t - 900000000, t, odom, {t - 900000000, t - 500000000, t - 100000000}, {}};
  for (auto &p : cloud)
    s.cloud.push_back(actual.inverse() * p);
  return s;
}
void registration() {
  CHECK(dice(0, 0) == 0 && std::abs(dice(3, 7) - .8) < 1e-8);
  CHECK(train({0, 3, 3, 4}, 5).size() == 2);
  Config c;
  auto s = scan(second);
  auto f = extract(s, c);
  CHECK(f.keys.size() >= 10 && f.triangles.size() <= 240);
  for (Pose z : {pose(), pose(.3, -.6, M_PI / 2), pose(.26, .12, .32)}) {
    auto q = scan(2 * second, z);
    auto start = std::chrono::steady_clock::now();
    auto g = extract(q, c);
    auto m = verify(f, s.cloud, g, q.cloud, c);
    std::cout
        << "keys " << g.keys.size() << " inliers " << (m ? m->inliers : 0) << " elapsed ms "
        << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count()
        << std::endl;
    CHECK(m && (m->z.translation() - z.translation()).norm() < .04 && angle(z.inverse() * m->z) < .02);
  }
  {
    Pose z = pose(.26, .12, .32);
    auto q = scan(2 * second, z);
    Pose prior = z * pose(.03, -.02, .01);
    auto seeded = verify(f, s.cloud, extract(q, c), q.cloud, c, prior);
    CHECK(seeded && seeded->inliers >= 4 &&
          (seeded->z.translation() - z.translation()).norm() < .04 &&
          angle(z.inverse() * seeded->z) < .02);
    auto forward = verifyCandidates(f, s.cloud, extract(q, c), q.cloud, c, prior);
    auto reverse = verifyCandidates(extract(q, c), q.cloud, f, s.cloud, c, prior.inverse());
    CHECK(!forward.empty() && !reverse.empty());
    const Pose cycle = reverse.front().z * forward.front().z;
    CHECK(cycle.translation().norm() < .08 && angle(cycle) < .75 * M_PI / 180.);
  }
  // Repeatable partial scans, with independent point dropout and 1 cm range noise.
  std::mt19937 rng(17);
  std::normal_distribution<double> noise(0, .01);
  for (bool roi : {false, true}) {
    rng.seed(17);
    noise.reset();
    c.roi = roi;
    int success = 0;
    for (auto yaw : {.2, 1.4, 2.8, M_PI}) {
      Pose z = pose(.38, -.24, yaw);
      z.linear() = z.linear() * expSO3(Vec(.03, -.02, 0));
      auto q = scan(2 * second, z, z);
      q.cloud.erase(
          std::remove_if(q.cloud.begin(), q.cloud.end(), [&](auto &) { return rng() % 5 == 0; }),
          q.cloud.end());
      for (auto &p : q.cloud)
        for (int axis = 0; axis < 3; axis++)
          p[axis] += noise(rng);
      q.cloud = downsample(q.cloud, .07);
      auto m = verify(extract(s, c), s.cloud, extract(q, c), q.cloud, c);
      if (m) {
        CHECK((m->z.translation() - z.translation()).norm() < .04 && angle(z.inverse() * m->z) < .02);
        ++success;
      }
    }
    CHECK(success >= 3);
    std::cout << "ROI " << roi << " partial scans verified " << success << "/4\n";
  }
  // Sparse BTC setup admitted a wrong yaw in the square room despite low plane RMS.
  Config sparse;
  sparse.btcPlanes = 2;
  sparse.btcResolution = .15;
  sparse.btcNms = .45;
  sparse.neighbors = 7;
  auto z = pose(.3, -.6, M_PI / 2);
  auto q = scan(2 * second, z);
  auto match = verify(extract(s, sparse), s.cloud, extract(q, sparse), q.cloud, sparse);
  CHECK(!match || ((match->z.translation() - z.translation()).norm() < .04 &&
                   angle(z.inverse() * match->z) < .02));
  Cloud wall;
  for (auto &p : s.cloud)
    if (p.z() == -1)
      wall.push_back(p);
  CHECK(!verify(f, wall, f, wall, c));
  const auto geometry = geometryHealth(s);
  CHECK(!geometry.degraded() && geometry.weakest.isUnitary());
  Submap floor;
  floor.cloud = wall;
  const auto flat = geometryHealth(floor);
  CHECK(flat.degraded() && flat.planes > 10 && std::abs(flat.weakest.z()) < .01);
  CHECK(geometryHealth({}).degraded());
  // A seed can recover geometry when triangle matching fails. It cannot
  // supply missing constraints on a single plane.
  CHECK(!verify({}, wall, {}, wall, c, pose()));
  auto icp = verify({}, s.cloud, {}, s.cloud, c, pose(.10, -.08, .01));
  CHECK(icp && !icp->inliers && icp->z.translation().norm() < .04 && angle(icp->z) < .02);
}
void frontendHealth() {
  using Level = FrontendHealth::Level;
  FrontendHealth health(0);
  constexpr Time dt = second / 10;
  CHECK(health.status().level == Level::Waiting);
  health.observe(second, 0, pose());
  CHECK(health.status().level == Level::Ok && !health.status().positionInnovation);
  health.observe(second + dt, dt, pose(.25), pose());
  CHECK(health.status().level == Level::Degraded && *health.status().positionInnovation == .25);
  health.observe(second + 2 * dt, 2 * dt, pose(0, 0, .2), pose());
  CHECK(health.status().level == Level::Degraded && *health.status().rotationInnovation > .19);
  health.observe(second + 3 * dt, 3 * dt, pose(), pose(), false);
  CHECK(health.status().level == Level::Lost && health.status().rejected == 1);
  CHECK(std::abs(health.status().unhealthySeconds - .2) < .001);
  for (int i = 4; i <= 8; ++i) {
    health.observe(second + i * dt, i * dt, pose(), pose());
    CHECK(health.status().level == (i < 8 ? Level::Lost : Level::Ok));
  }
  CHECK(health.status().unhealthySeconds == 0.);
  health.poll(3 * second);
  CHECK(health.status().level == Level::Lost);
  FrontendHealth raw(0);
  raw.observe(0, 0, pose());
  raw.observe(dt, dt, pose(1.));
  CHECK(raw.status().level == Level::Degraded);
  raw.observe(2 * dt, dt, pose());
  CHECK(raw.status().bad == 2);
  raw.invalid(3 * dt);
  CHECK(raw.status().level == Level::Lost);
}
void localCovariance() {
  Config cfg;
  cfg.loops = false;
  Slam baseline(cfg, {}, {}, true);
  Slam regularized(cfg, {}, {}, true, SlamOptions{true, false});
  for (auto *s : {&baseline, &regularized}) {
    for (int i = 0; i < 3; ++i)
      CHECK(s->process(scan((i + 1) * second, pose(.5 * i), pose(.51 * i))));
  }
  const auto &a = baseline.snapshot().edges;
  const auto &b = regularized.snapshot().edges;
  CHECK(a.size() == 4 && a.size() == b.size() && b.back().localRegistration());
  for (size_t i = 0; i < a.size(); ++i) {
    CHECK(a[i].z.isApprox(b[i].z));
    if (b[i].localRegistration())
      CHECK((b[i].covariance - a[i].covariance).isApprox(Mat6::Identity()));
    else
      CHECK(b[i].covariance.isApprox(a[i].covariance));
  }
  Slam reloaded(regularized.snapshot(), {}, SlamOptions{true, false});
  CHECK(reloaded.snapshot().edges.back().covariance.isApprox(b.back().covariance));
}
void loopCovariance() {
  Config cfg;
  cfg.legacy = false;
  const LoopSupport weak{5, 0, 3, 1, false}, strong{0, 0, 6, 5, true};
  SlamOptions adaptive, guard, both;
  adaptive.loopAdaptiveCovariance = both.loopAdaptiveCovariance = true;
  guard.loopLongBaselineGuard = both.loopLongBaselineGuard = true;

  // A tilted query and a differently oriented target. GTSAM expresses the
  // measurement residual in query coordinates, not target or world axes.
  Pose query = pose(0., 0., .7);
  query.linear() *= expSO3(Vec(.19, -.27, 0));
  const Mat worldToQuery = query.linear().transpose();
  const Vec up = worldToQuery.col(2), side = worldToQuery.col(1);
  Pose z = pose(0., 0., -1.3);
  z.linear() *= expSO3(Vec(-.11, .22, 0));
  z.translation() = z.linear() * worldToQuery * Vec(3., 0., .6);
  Mat6 raw = Mat6::Identity();
  raw.topRightCorner<3, 3>() = -.95 * up * side.transpose();
  raw.bottomLeftCorner<3, 3>() = raw.topRightCorner<3, 3>().transpose();
  const Edge original{0, 5, z, .035, .08, true, true, raw};
  Edge e = original;
  adjustLoopCovariance(e, query, weak, cfg, {});
  CHECK(e.covariance == raw);
  adjustLoopCovariance(e, query, strong, cfg, adaptive);
  CHECK(e.covariance == raw);
  auto w = adjustLoopCovariance(e, query, weak, cfg, adaptive);
  CHECK(w.supportVariance == 1.75 && w.directionVariance == 0);
  Mat6 expected = Mat6::Zero();
  expected.topLeftCorner<3, 3>() = 1.75 * up * up.transpose();
  expected.bottomRightCorner<3, 3>() = 1.75 * (Mat::Identity() - up * up.transpose());
  CHECK((e.covariance - raw).isApprox(expected));

  e = original;
  auto d = adjustLoopCovariance(e, query, strong, cfg, guard);
  CHECK(std::abs(d.baseline - 3.) < 1e-10 && std::abs(d.yawLateralCorrelation + .95) < 1e-10);
  CHECK(d.supportVariance == 0 && std::abs(d.directionVariance - .75) < 1e-10);
  Mat6 directional = Mat6::Zero();
  directional.topLeftCorner<3, 3>() = .75 * up * up.transpose();
  directional.bottomRightCorner<3, 3>() = .75 * side * side.transpose();
  CHECK((e.covariance - raw).isApprox(directional));
  e = original;
  adjustLoopCovariance(e, query, weak, cfg, both);
  CHECK((e.covariance - raw).isApprox(expected + directional));
  CHECK(e.covariance.llt().info() == Eigen::Success);
  CHECK(e.z.isApprox(z) && e.position == original.position && e.rotation == original.rotation);

  e = original;
  e.loop = false;
  adjustLoopCovariance(e, query, weak, cfg, both);
  CHECK(e.covariance == raw);
  e = original;
  e.covariance.setIdentity();
  adjustLoopCovariance(e, query, strong, cfg, guard);
  CHECK(e.covariance.isIdentity());
  for (double length : {0., 1.9}) {
    e = original;
    e.z.translation() = z.linear() * worldToQuery * Vec(length, 0., 3.);
    adjustLoopCovariance(e, query, strong, cfg, guard);
    CHECK(e.covariance == raw);
  }
  cfg.legacy = true;
  e = original;
  adjustLoopCovariance(e, query, weak, cfg, adaptive);
  CHECK(e.covariance == raw);
  cfg.legacy = false;
  cfg.btcPostIcpInliers = false;
  CHECK(adjustLoopCovariance(e, query, weak, cfg, adaptive).supportVariance == 0.);
  CHECK(adjustLoopCovariance(e, query, {}, cfg, adaptive).supportVariance == 1.);
}
#if LIXVO_HAS_RESTRICTED_DESCRIPTORS
void weakLoopRoundTrip() {
  Slam database;
  CHECK(database.process(scan(second)));
  auto old = database.snapshot();
  // Keep SC++ and the cloud intact, but remove all matching BTC bits.
  for (auto &key : old.nodes.front().features.keys)
    key.bits = 0;
  SlamOptions options;
  options.loopAdaptiveCovariance = options.loopLongBaselineGuard = true;
  Relocalization prior{pose()};
  Slam normal(old, prior), adjusted(old, prior, options);
  for (Slam *s : {&normal, &adjusted}) {
    s->process(scan(second));
    CHECK(!s->correction() && !s->loopNoise().supportVariance);
    s->process(scan(2 * second));
    CHECK(s->correction() && s->snapshot().edges.back().loop);
  }
  const auto &edge = adjusted.snapshot().edges.back();
  CHECK(adjusted.loopNoise().supportVariance == 2. && !adjusted.loopNoise().directionVariance);
  Mat6 addition = Mat6::Zero();
  addition.diagonal() << 0., 0., 2., 2., 2., 0.;
  CHECK((edge.covariance - normal.snapshot().edges.back().covariance).isApprox(addition));
  auto path = (std::filesystem::temp_directory_path() /
               ("lixvo-loop-" + std::to_string(getpid()))).string();
  adjusted.snapshot().save(path);
  Slam reloaded(Snapshot::load(path), {}, options);
  std::filesystem::remove(path);
  CHECK(reloaded.snapshot().edges.back().covariance == edge.covariance);
  adjusted.process(scan(3 * second));
  CHECK(!adjusted.loopNoise().supportVariance && !adjusted.loopNoise().directionVariance);
}
void postIcpSupport() {
  Features a, b;
  Config cfg;
  // The first query can reach either target. The second can reach only the
  // first. A greedy nearest-neighbor assignment would lose the second pair.
  for (double x : {0., .25})
    a.keys.push_back({Vec(x, 0, 0), 15, 4, 0});
  for (double x : {.10, -.1, -.1})
    b.keys.push_back({Vec(x, 0, 0), 15, 4, 0});
  auto matches = btcCornerSupport(a, b, pose(), cfg.minDice);
  CHECK(matches.count == 2 && !matches.distributed);
  CHECK(btcCornerSupport(b, a, pose(), cfg.minDice).count == 2);
  b.keys.front().bits = 240;
  CHECK(btcCornerSupport(a, b, pose(), cfg.minDice).count == 1);
  CHECK(!btcCornerSupport(a, b, pose(1), cfg.minDice).count);
  const auto s = scan(second);
  // Fewer than four pairs cannot fit a guided BTC seed. The prior-only ICP
  // still has one valid, non-duplicated match at convergence.
  auto result = verify(a, s.cloud, b, s.cloud, cfg, pose(.08, 0));
  CHECK(result && !result->seedInliers && result->inliers == 1 && !result->distributed);
  cfg.btcPostIcpInliers = false;
  auto compat = verify(a, s.cloud, b, s.cloud, cfg, pose(.08, 0));
  CHECK(compat && !compat->inliers && compat->z.isApprox(result->z));
  cfg.btcPostIcpInliers = true;
  a.keys.clear();
  for (int i = 0; i < 5; ++i)
    a.keys.push_back({Vec(i, 0, 0), Bits(1) << i, 1, 0});
  CHECK(!btcCornerSupport(a, a, pose(), cfg.minDice).distributed);
  a.keys.back().p.y() = 2;
  CHECK(btcCornerSupport(a, a, pose(), cfg.minDice).distributed);
  // An initially consistent but displaced corner set must lose its support
  // when the surfaces pull ICP back to the identity.
  b = a;
  for (auto &k : b.keys)
    k.p.x() -= .21;
  auto moved = verify(a, s.cloud, b, s.cloud, cfg, pose(.21));
  CHECK(moved && moved->seedInliers == 5 && !moved->inliers && !moved->distributed);
}
void coarseRecovery() {
  // No triangles, unrelated odometry origins and headings, nonzero tilt.
  Pose z = pose(1., -.6, .9);
  z.linear() *= expSO3(Vec(.17, -.13, 0));
  auto a = scan(second, pose(), pose(-8, 2, 1.7));
  auto b = scan(second, z, pose(12, 10, -2) * z);
  Features f, g;
  for (size_t i = 0; i < 8; ++i) {
    const Vec p(double(i % 3), double(i / 3), .1 * i);
    f.keys.push_back({p, Bits(1) << i, 1, 0});
    g.keys.push_back({z.inverse() * p, Bits(1) << i, 1, 0});
  }
  auto seed = btcCoarseSeed(f, a, g, b);
  CHECK(seed && seed->isApprox(z, 1e-8));
  CHECK(!btcCoarseSeed(f, a, {}, b));
  // Force the target out of triangle retrieval. A one-metre error in the
  // prediction keeps the true place eligible but is too large to seed ICP.
  Slam database;
  CHECK(database.process(scan(second)));
  auto old = database.snapshot();
  old.nodes.front().features.triangles.clear();
  Relocalization prior{pose(1., 0, .17)};
  Slam baseline(old, prior);
  Slam recovery(old, prior, SlamOptions{false, true});
  Slam mirrored(old, Relocalization{pose(0., 0, M_PI)}, SlamOptions{false, true});
  Slam blind(old, {}, SlamOptions{false, true});
  for (auto *s : {&baseline, &recovery, &mirrored, &blind}) {
    s->process(scan(second));
    CHECK(!s->correction());
    s->process(scan(2 * second));
  }
  CHECK(!baseline.correction() && !baseline.coarseStats().attempts);
  CHECK(!blind.correction() && !blind.coarseStats().attempts);
  CHECK(!mirrored.correction() && mirrored.coarseStats().seeds);
  CHECK(recovery.correction() && recovery.correction()->translation().norm() < .04);
  CHECK(recovery.coarseStats().confirmed && recovery.snapshot().edges.back().loop);
  CHECK(recovery.loopSupport().distributed && recovery.loopSupport().forward >= 4 &&
        recovery.loopSupport().reverse >= 4);
}
#endif
void retrieval() {
  // Force SC++ to choose just one historical place without vocabulary votes.
  Config cfg;
  cfg.candidates = cfg.context.shortlist = 1;
  Slam database(cfg);
  auto distractor = scan(second);
  for (auto &p : distractor.cloud)
    p.z() *= .6;
  CHECK(database.process(std::move(distractor)));
  CHECK(!database.snapshot().nodes.front().features.triangles.empty());
  CHECK(database.process(scan(2 * second, pose(1), pose(1))));
  Slam query(database.snapshot());
  CHECK(query.process(scan(second, pose(1))));
  CHECK(!query.correction());
  CHECK(query.process(scan(2 * second, pose(1))));
  const auto &edge = query.snapshot().edges.back();
  CHECK(edge.loop && edge.i == 1);
  CHECK(query.correction() && (query.correction()->translation() - Vec(1, 0, 0)).norm() < .04);
}
void mapping() {
  Config cfg;
  cfg.capacity = 12;
  Slam slam(cfg, {1, 3, 16, 64});
  CHECK(slam.process(scan(second)));
  CHECK(!slam.process(scan(1300000000)) && slam.snapshot().stable.empty());
  CHECK(!slam.process(scan(2 * second)) && !slam.snapshot().stable.empty() &&
        slam.snapshot().stable.size() <= 12);
  CHECK(!slam.process(scan(2 * second, pose(), pose(1))));
  CHECK(slam.process(scan(4 * second, pose(.9), pose(1.1))));
  CHECK(slam.process(scan(11 * second, pose(), pose(.25))));
  CHECK(slam.snapshot().edges.size() == 3);
  CHECK(slam.process(scan(12 * second, pose(), pose(.25))));
  CHECK(slam.snapshot().edges.back().loop && slam.correction()->translation().x() < -.03);
  CHECK(slam.removeLoop(4) && !slam.removeLoop(4));
  CHECK(slam.correction()->translation().norm() < .001);
  auto path =
      (std::filesystem::temp_directory_path() / ("lixvo-test-" + std::to_string(getpid()))).string();
  slam.snapshot().save(path);
  auto old = Snapshot::load(path);
  std::filesystem::remove(path);
  CHECK(old.version == slam.snapshot().version && !old.fused().empty());
  CHECK(old.config.legacy == (LIXVO_HAS_RESTRICTED_DESCRIPTORS == 0) &&
        old.config.btcPlanes == cfg.btcPlanes &&
        old.config.btcAdaptiveCorners == cfg.btcAdaptiveCorners &&
        old.config.btcPostIcpInliers == cfg.btcPostIcpInliers);
#if LIXVO_HAS_RESTRICTED_DESCRIPTORS
  CHECK(old.nodes.front().features.context.pc.front().invariant ==
        slam.snapshot().nodes.front().features.context.pc.front().invariant);
  CHECK(old.nodes.front().features.context.cc.back().bins ==
        slam.snapshot().nodes.front().features.context.cc.back().bins);
#endif
  Slam next(std::move(old));
  CHECK(!next.correction());
  Pose z = pose(.3, -.6, M_PI / 2);
  CHECK(next.process(scan(second, z)) && !next.correction());
  CHECK(!next.process(scan(1300000000, z)) && !next.correction());
  CHECK(next.process(scan(2 * second, z)) && next.correction());
  auto &snap = next.snapshot();
  const auto &anchor = snap.nodes[snap.edges.back().i];
  Pose expected = anchor.global * pose(anchor.map.end == 4 * second ? .9 : 0).inverse() * z;
  CHECK((next.correction()->translation() - expected.translation()).norm() < .04);
  CHECK(angle(next.correction()->inverse() * expected) < .02);
  Slam clean(cfg);
  clean.process(scan(second));
  CHECK(!clean.process(scan(11 * second)) && !clean.process(scan(12 * second)));
  CHECK(clean.snapshot().nodes.size() == 1);
  Slam aligned(clean.snapshot());
  aligned.process(scan(second, z));
  aligned.process(scan(2 * second, z));
  CHECK(aligned.correction() && (aligned.correction()->translation() - z.translation()).norm() < .04);
  CHECK(!next.removeLoop(next.snapshot().edges.size() - 1));
  // Two similar-looking rooms 8 m apart must not collapse into a single place.
  Slam repeated;
  CHECK(repeated.process(scan(second)));
  CHECK(repeated.process(scan(12 * second, pose(), pose(8))));
  repeated.process(scan(13 * second, pose(), pose(8)));
  CHECK(repeated.snapshot().edges.size() == 2 && !repeated.snapshot().edges.back().loop);
  CHECK(repeated.correction()->translation().norm() < .001);

  // Two identical rooms, one candidate slot. Only the live odometry at
  // the query time places us in the second room, 8 m from the first.
  auto twins = repeated.snapshot();
  twins.config.candidates = 1;
  Relocalization aid{pose(.12, 0, M_PI / 2)};
  Pose travelled = pose(0, -8, -M_PI / 2);
  Slam blind(twins);
  blind.process(scan(second, pose(), travelled));
  blind.process(scan(2 * second, pose(), travelled));
  CHECK(blind.correction() && blind.snapshot().edges.back().i == 0);
  Slam assisted(twins, aid);
  assisted.process(scan(second, pose(), travelled));
  CHECK(!assisted.correction());
  assisted.process(scan(2 * second, pose(), travelled));
  CHECK(assisted.correction() && assisted.snapshot().edges.back().i == 1);
  Pose corrected = *assisted.correction() * travelled;
  CHECK((corrected.translation() - Vec(8, 0, 0)).norm() < .04 && angle(corrected) < .02);
  for (auto wrong : {pose(8, 0, M_PI), pose(6), pose(20)}) {
    Slam gated(twins, Relocalization{wrong});
    gated.process(scan(second));
    gated.process(scan(2 * second));
    CHECK(!gated.correction());
  }
}
int main() try {
  windows();
  filter();
  frontendHealth();
  localCovariance();
  loopCovariance();
#if LIXVO_HAS_RESTRICTED_DESCRIPTORS
  weakLoopRoundTrip();
  postIcpSupport();
  coarseRecovery();
#endif
  registration();
  retrieval();
  mapping();
  std::cout << "All checks passed\n";
} catch (std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
