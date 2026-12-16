#include "lixvo/core.hpp"
#include <stdexcept>
#include <unordered_map>

namespace lixvo {
namespace {
struct Cell {
  Vec sum = Vec::Zero();
  int count = 0;
};
} // namespace
Cloud downsample(const Cloud &cloud, double leaf) {
  if (!(leaf >= 0.005 && leaf <= 5))
    throw std::invalid_argument("voxel size");
  std::unordered_map<uint64_t, Cell> cells;
  cells.reserve(cloud.size() / 2);
  for (const Vec &p : cloud) {
    if (!p.allFinite() || p.cwiseAbs().maxCoeff() >= 5000)
      continue;
    uint64_t key = 0;
    for (int i = 0; i < 3; i++)
      key = (key << 21) | (uint64_t(std::floor(p[i] / leaf) + 1048576));
    auto &c = cells[key];
    c.sum += p;
    ++c.count;
  }
  Cloud out;
  out.reserve(cells.size());
  for (auto &[key, c] : cells)
    out.emplace_back(c.sum / c.count);
  return out;
}
Windows::Windows(WindowConfig c) : cfg(c) {
  if (c.hop <= 0 || c.width < c.hop || c.gap <= 0 || c.width > 10 * second || c.hop < 1000000 ||
      !(c.voxel >= 0.005 && c.voxel <= 1) || !(c.path > 0 && c.turn > 0))
    throw std::invalid_argument("window parameters");
}
std::vector<Submap> Windows::push(Scan scan) {
  std::vector<Submap> out;
  if (!frames.empty() && scan.t <= frames.back().t) {
    ++rejected;
    return out;
  }
  if (!frames.empty() && scan.t - frames.back().t > cfg.gap) {
    frames.clear();
    ++gaps;
  }
  if (frames.empty())
    next = scan.t + cfg.width;
  frames.push_back(std::move(scan));
  while (frames.back().t >= next) {
    // Last scan brackets the endpoint and is excluded at exact equality.
    const auto &a = frames[frames.size() - 2];
    const auto &b = frames.back();
    double u = double(next - a.t) / (b.t - a.t);
    Submap s;
    s.end = next;
    s.start = next - cfg.width;
    s.odom.translation() = (1 - u) * a.odom.translation() + u * b.odom.translation();
    s.odom.linear() = Eigen::Quaterniond(a.odom.linear())
                          .slerp(u, Eigen::Quaterniond(b.odom.linear()))
                          .toRotationMatrix();
    double path = 0, turn = 0;
    Pose prev = s.odom;
    for (auto it = frames.rbegin() + 1; it != frames.rend() && it->t >= s.start; ++it) {
      Pose d = prev.inverse() * it->odom;
      path += d.translation().norm();
      turn += angle(d);
      if (path > cfg.path || turn > cfg.turn)
        break;
      prev = it->odom;
      s.frames.push_back(it->t);
      const Pose relative = s.odom.inverse() * it->odom;
      for (const auto &p : it->points)
        s.cloud.push_back(relative * p);
    }
    std::reverse(s.frames.begin(), s.frames.end());
    if (s.frames.size() >= 2 && !s.cloud.empty()) {
      s.start = s.frames.front();
      s.cloud = downsample(s.cloud, cfg.voxel);
      if (!s.cloud.empty())
        out.push_back(std::move(s));
    } else
      ++rejected;
    next += cfg.hop;
    while (frames.size() > 1 && frames[1].t < next - cfg.width)
      frames.pop_front();
  }
  return out;
}
} // namespace lixvo
