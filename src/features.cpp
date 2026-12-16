#include "lixvo/slam.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <set>

namespace lixvo {
double dice(Bits a, Bits b) {
  if (!a || !b)
    return 0;
  return 2. * __builtin_popcountll(a & b) / (__builtin_popcountll(a) + __builtin_popcountll(b));
}
Vocabulary train(const std::vector<Bits> &samples, size_t count) {
  // Farthest-first codebook with Dice distance. Fit only on training runs.
  std::vector<double> dist(samples.size(), 1);
  Vocabulary out;
  while (out.size() < count) {
    size_t best = 0;
    double d = 0;
    for (size_t i = 0; i < samples.size(); i++) {
      if (!samples[i])
        continue;
      if (!out.empty())
        dist[i] = std::min(dist[i], 1 - dice(samples[i], out.back()));
      if (dist[i] > d) {
        d = dist[i];
        best = i;
      }
    }
    if (d <= 0)
      break;
    out.push_back(samples[best]);
  }
  return out;
}
namespace {
struct Column {
  double lo = 100, hi = -100;
  Cloud points;
};
int polarCell(Vec p) {
  int sector = int((std::atan2(p.y(), p.x()) + M_PI) * 24 / M_PI) % 48;
  return int(std::hypot(p.x(), p.y())) * 48 + sector;
}
// Occupancy in concentric horizontal shells and 16 height slices, yaw invariant.
Bits describe(const Vec &p, const Cloud &cloud) {
  Bits b = 0;
  for (auto &q : cloud) {
    Vec d = q - p;
    double r2 = d.head<2>().squaredNorm();
    if (r2 >= .64 || std::abs(d.z()) >= 1.6)
      continue;
    int ring = std::min(3, int(std::sqrt(r2) * 5));
    int z = std::min(15, int((d.z() + 1.6) * 5));
    b |= Bits(1) << (ring * 16 + z);
  }
  return b;
}
void triangles(Features &f, const Config &c) {
  std::set<std::array<int, 3>> seen;
  auto &v = f.keys;
  for (int i = 0; i < int(v.size()); i++) {
    std::vector<std::pair<double, int>> near;
    for (int j = 0; j < int(v.size()); j++) {
      double d = (v[i].p - v[j].p).norm();
      if (d >= .45 && d <= 7)
        near.emplace_back(d, j);
    }
    std::sort(near.begin(), near.end());
    if (int(near.size()) > c.neighbors)
      near.resize(c.neighbors);
    for (auto [a, j] : near)
      for (auto [b, k] : near) {
        if (k <= j)
          continue;
        std::array<int, 3> ids{i, j, k};
        std::sort(ids.begin(), ids.end());
        if (!seen.insert(ids).second)
          continue;
        double d = (v[j].p - v[k].p).norm();
        if (d < .45 || d > 7)
          continue;
        double area = (v[j].p - v[i].p).cross(v[k].p - v[i].p).norm();
        double shape = area / (a * a + b * b + d * d);
        if (shape < .09)
          continue;
        double score = shape * std::sqrt(area) * (v[i].score + v[j].score + v[k].score);
        f.triangles.push_back({{i, j, k}, {d, b, a}, score});
      }
  }
  std::sort(f.triangles.begin(), f.triangles.end(),
            [](auto &a, auto &b) { return a.quality > b.quality; });
  if (int(f.triangles.size()) > c.triangles)
    f.triangles.resize(c.triangles);
}
} // namespace
Features legacyExtract(const Submap &s, const Config &cfg) {
  Features f;
  // Cancel roll and pitch but keep the sensor heading for place recognition.
  Mat r = s.odom.linear();
  Mat level = expSO3(Vec(0, 0, -std::atan2(r(1, 0), r(0, 0)))) * r;
  Cloud cloud;
  std::map<std::pair<int, int>, Column> columns;
  for (const auto &point : s.cloud) {
    Vec p = level * point;
    double range = p.head<2>().norm();
    if (!p.allFinite() || range < .2 || range >= 12 || std::abs(p.z()) > 5)
      continue;
    cloud.push_back(p);
    float h = std::clamp(p.z() + 1.8, .05, 6.);
    int i = polarCell(p), j = int(p.x() + 12) * 24 + int(p.y() + 12);
    f.polar[i] = std::max(f.polar[i], h);
    f.cart[j] = std::max(f.cart[j], h);
    auto &col = columns[{int(std::floor(p.x() / .30)), int(std::floor(p.y() / .30))}];
    col.points.push_back(p);
    col.lo = std::min(col.lo, p.z());
    col.hi = std::max(col.hi, p.z());
  }
  std::vector<Key> possible;
  for (auto &[xy, col] : columns) {
    if (col.points.size() < 5 || col.hi - col.lo < .22)
      continue;
    // Prefer vertical discontinuities over a uniform wall or floor.
    double change = 0;
    for (int i = -1; i <= 1; i++)
      for (int j = -1; j <= 1; j++) {
        auto it = columns.find({xy.first + i, xy.second + j});
        change += it == columns.end() ? .4 : std::min(1., std::abs(it->second.hi - col.hi));
      }
    Vec p = Vec::Zero();
    int count = 0;
    for (auto &q : col.points)
      if (q.z() > col.hi - .16) {
        p += q;
        count++;
      }
    p /= count;
    int cell = polarCell(p);
    double quality = (1 + change) * std::min(2., col.hi - col.lo) * std::log1p(col.points.size());
    possible.push_back({p, 0, quality, cell});
  }
  std::sort(possible.begin(), possible.end(), [](auto &a, auto &b) { return a.score > b.score; });
  std::set<int> used;
  for (int pass = cfg.roi ? 0 : 1; pass <= 1; pass++) {
    int limit = pass ? cfg.keys : cfg.keys * 3 / 4;
    for (auto k : possible) {
      if (int(f.keys.size()) >= limit)
        break;
      int i = k.cell, base = (i / 48) * 48;
      double contrast = std::abs(f.polar[i] - f.polar[base + (i + 1) % 48]) +
                        std::abs(f.polar[i] - f.polar[base + (i + 47) % 48]);
      if (!pass && (contrast < .25 || used.count(i)))
        continue;
      Vec local = level.transpose() * k.p;
      if (std::any_of(f.keys.begin(), f.keys.end(), [&](auto &q) { return (q.p - local).norm() < .48; }))
        continue;
      k.bits = describe(k.p, cloud);
      k.p = local;
      if (__builtin_popcountll(k.bits) < 3)
        continue;
      used.insert(i);
      f.keys.push_back(k);
    }
  }
  triangles(f, cfg);
  return f;
}
double legacyContextScore(const Features &a, const Features &b) {
  double best = 0;
  auto score = [&](const auto &x, const auto &y, int cols, int shift, bool wrap) {
    double xy = 0, xx = 0, yy = 0;
    for (int i = 0; i < int(x.size()); i++) {
      int j = i % cols + shift;
      xx += x[i] * x[i];
      yy += y[i] * y[i];
      if (wrap || (j >= 0 && j < cols))
        xy += x[i] * y[i - i % cols + (j + cols) % cols];
    }
    if (xx * yy > 0)
      best = std::max(best, xy / std::sqrt(xx * yy));
  };
  for (int i = 0; i < 48; i++)
    score(a.polar, b.polar, 48, i, true);
  for (int i = -3; i <= 3; i++)
    score(a.cart, b.cart, 24, i, false);
  return best;
}
} // namespace lixvo
