#include "lixvo/slam.hpp"
#include <algorithm>
#include <tuple>
#include <unordered_set>

namespace lixvo {
namespace {
Mat level(const Submap &s) {
  const Mat r = s.odom.linear();
  return expSO3(Vec(0, 0, -std::atan2(r(1, 0), r(0, 0)))) * r;
}
struct Pair {
  size_t i, j;
  double weight;
};
struct Seed {
  Pose z;
  double score;
};
// Three signed voxel coordinates. Submap points are local (within 5 km).
uint64_t cell(const Vec &p) {
  uint64_t key = 0;
  for (int k = 0; k < 3; ++k)
    key = (key << 21) | uint64_t(std::floor(p[k] / .28) + 1048576);
  return key;
}
} // namespace

std::optional<Pose> btcCoarseSeed(const Features &target, const Submap &a,
                                  const Features &query, const Submap &b) {
  if (target.keys.size() < 2 || query.keys.size() < 2 || a.cloud.empty() || b.cloud.empty())
    return {};
  const Mat A = level(a), B = level(b);
  Cloud x, y;
  for (const auto &key : target.keys)
    x.push_back(A * key.p);
  for (const auto &key : query.keys)
    y.push_back(B * key.p);

  std::vector<Pair> pairs;
  for (size_t i = 0; i < x.size(); ++i)
    for (size_t j = 0; j < y.size(); ++j) {
      const double weight = dice(target.keys[i].bits, query.keys[j].bits);
      if (weight >= .55 && x[i].allFinite() && y[j].allFinite() &&
          x[i].squaredNorm() < 5000. * 5000. && y[j].squaredNorm() < 5000. * 5000.)
        pairs.push_back({i, j, weight});
    }
  const size_t limit = std::min<size_t>(150, pairs.size());
  std::partial_sort(pairs.begin(), pairs.begin() + limit, pairs.end(),
                    [](const Pair &l, const Pair &r) {
                      if (l.weight != r.weight)
                        return l.weight > r.weight;
                      return std::tie(l.i, l.j) < std::tie(r.i, r.j);
                    });
  pairs.resize(limit);

  // In the gravity frame two distinct correspondences determine yaw and XYZ.
  // Each corner may vote only once for a given hypothesis.
  std::vector<Seed> seeds;
  std::vector<size_t> usedX(x.size()), usedY(y.size());
  for (size_t i = 0; i < pairs.size(); ++i)
    for (size_t j = 0; j < i; ++j) {
      const Pair &m = pairs[i], &n = pairs[j];
      const Vec dx = x[m.i] - x[n.i], dy = y[m.j] - y[n.j];
      const double u = dx.head<2>().norm(), v = dy.head<2>().norm();
      if (std::min(u, v) < .8 || std::abs(u - v) > .28 || std::abs(dx.z() - dy.z()) > .25)
        continue;
      const double yaw = std::atan2(dx.y(), dx.x()) - std::atan2(dy.y(), dy.x());
      const Mat r = expSO3(Vec(0, 0, yaw));
      const Vec t = .5 * (x[m.i] + x[n.i] - r * (y[m.j] + y[n.j]));
      const size_t id = seeds.size() + 1;
      double score = 0;
      for (const auto &p : pairs) {
        if (usedX[p.i] == id || usedY[p.j] == id)
          continue;
        const double error = (r * y[p.j] + t - x[p.i]).squaredNorm();
        if (error < .10) {
          score += p.weight / (1 + error / .03);
          usedX[p.i] = usedY[p.j] = id;
        }
      }
      Pose z = Pose::Identity();
      z.linear() = A.transpose() * r * B;
      z.translation() = A.transpose() * t;
      seeds.push_back({z, score});
    }
  if (seeds.empty())
    return {};
  std::stable_sort(seeds.begin(), seeds.end(),
                   [](const Seed &l, const Seed &r) { return l.score > r.score; });
  std::unordered_set<uint64_t> grid;
  for (const auto &p : a.cloud)
    if (p.allFinite() && p.cwiseAbs().maxCoeff() < 5000)
      grid.insert(cell(p));
  const Cloud sample = downsample(b.cloud, .30);
  if (grid.empty() || sample.empty())
    return {};
  std::vector<Pose> tried;
  std::optional<Pose> result;
  double best = -1;
  for (const auto &seed : seeds) {
    if (std::any_of(tried.begin(), tried.end(), [&](const Pose &z) {
          const Pose delta = z.inverse() * seed.z;
          return delta.translation().norm() < .10 && angle(delta) < .04;
        }))
      continue;
    tried.push_back(seed.z);
    double hits = 0;
    for (const auto &p : sample)
      hits += grid.count(cell(seed.z * p));
    const double merit = hits / sample.size() + .015 * seed.score;
    if (merit > best) {
      best = merit;
      result = seed.z;
    }
    if (tried.size() == 24)
      break;
  }
  return result;
}
} // namespace lixvo
