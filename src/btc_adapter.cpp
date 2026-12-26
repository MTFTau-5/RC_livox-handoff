#include "btc_core.h"
#include "lixvo/slam.hpp"
#include <algorithm>
#include <set>
#include <stdexcept>

namespace lixvo {
namespace {
ConfigSetting parameters(const Config &c) {
  if (c.btcPlanes < 1 || c.btcPlanes > 10 || c.btcSummary < 1 || c.btcSummary > 50 ||
      !(c.btcResolution >= .05 && c.btcResolution <= 1 && c.btcNms > 0 && c.btcNms <= 5))
    throw std::invalid_argument("invalid indoor BTC settings");
  ConfigSetting p{};
  p.rot_lidar_to_vehicle_.setIdentity();
  p.t_lidar_to_vehicle_.setZero();
  p.plane_merge_normal_thre_ = .1f;
  p.plane_merge_dis_thre_ = .3f;
  p.voxel_size_ = .5f;
  p.voxel_init_num_ = 10;
  p.plane_detection_thre_ = .01f;
  p.proj_plane_num_ = c.btcPlanes;
  p.proj_image_resolution_ = c.btcResolution;
  p.proj_image_high_inc_ = .1f;
  p.proj_dis_min_ = -1;
  p.proj_dis_max_ = 4;
  // A lower-scoring local maximum cannot suppress a stronger one in native
  // NMS. Collect reserves in the same pass, then apply the normal cutoff first.
  p.summary_min_thre_ = c.btcSummary;
  if (c.btcAdaptiveCorners && c.btcSummary > 4)
    p.summary_min_thre_ = std::max(4, c.btcSummary - 2);
  p.line_filter_enable_ = 0;
  p.useful_corner_num_ = c.roi ? c.keys * 3 : c.keys;
  p.non_max_suppression_radius_ = c.btcNms;
  p.descriptor_near_num_ = c.neighbors + 1; // PCL counts the query itself.
  p.descriptor_min_len_ = .45f;
  p.descriptor_max_len_ = 7;
  return p;
}
Bits pack(const BinaryDescriptor &d) {
  if (d.occupy_array_.size() != 50)
    throw std::logic_error("unexpected BTC encoding");
  Bits bits = 0;
  for (size_t i = 0; i < d.occupy_array_.size(); i++)
    if (d.occupy_array_[i])
      bits |= Bits(1) << i;
  return bits;
}
void prioritize(std::vector<BinaryDescriptor> &keys, const sc::Image &pc, const Config &c) {
  if (int(keys.size()) <= c.keys)
    return;
  std::stable_sort(keys.begin(), keys.end(), binary_greater_sort);
  std::vector<BinaryDescriptor> selected;
  std::set<int> used;
  std::vector<bool> taken(keys.size());
  for (size_t i = 0; i < keys.size() && int(selected.size()) < 3 * c.keys / 4; i++) {
    int cell = sc::polarCell(keys[i].location_, c.context);
    if (cell < 0 || used.count(cell))
      continue;
    int r = cell / pc.cols, j = cell % pc.cols;
    float h = pc.at(r, j);
    if (h == 0 ||
        std::abs(h - pc.at(r, (j + 1) % pc.cols)) + std::abs(h - pc.at(r, (j + pc.cols - 1) % pc.cols)) <
            .25)
      continue;
    selected.push_back(keys[i]);
    used.insert(cell);
    taken[i] = true;
  }
  for (size_t i = 0; i < keys.size() && int(selected.size()) < c.keys; i++)
    if (!taken[i])
      selected.push_back(keys[i]);
  keys.swap(selected);
}
void selectCorners(std::vector<BinaryDescriptor> &keys, BtcDescManager &manager,
                   const pcl::PointCloud<pcl::PointXYZI>::Ptr &input,
                   const sc::Image &pc, const Config &c) {
  std::vector<BinaryDescriptor> reserve;
  if (c.btcAdaptiveCorners) {
    auto firstWeak = std::stable_partition(keys.begin(), keys.end(), [&](const auto &k) {
      return k.summary_ >= c.btcSummary;
    });
    reserve.assign(firstWeak, keys.end());
    keys.erase(firstWeak, keys.end());
  }
  if (c.roi)
    prioritize(keys, pc, c);
  // A large reserve can displace repeatable native triangles in the fixed
  // triangle budget. This target never truncates stronger native features.
  const size_t target = std::min(24, c.keys);
  if (!c.btcAdaptiveCorners || keys.size() >= target)
    return;

  // Dominant fitted planes can change between visits. Prefer a repeatable
  // gravity projection, then fill gaps with weaker native plane maxima.
  std::vector<BinaryDescriptor> horizontal;
  manager.gravity_corners(input, horizontal);
  for (auto *pool : {&horizontal, &reserve}) {
    std::stable_sort(pool->begin(), pool->end(), binary_greater_sort);
    for (const auto &k : *pool) {
      if (keys.size() >= target)
        return;
      if (std::none_of(keys.begin(), keys.end(), [&](const auto &kept) {
            return (kept.location_ - k.location_).squaredNorm() <= c.btcNms * c.btcNms;
          }))
        keys.push_back(k);
    }
  }
}
} // namespace
Features extract(const Submap &s, const Config &c) {
  if (c.legacy)
    return legacyExtract(s, c);
  Features f;
  Mat r = s.odom.linear();
  Mat level = expSO3(Vec(0, 0, -std::atan2(r(1, 0), r(0, 0)))) * r;
  Cloud leveled;
  auto input = pcl::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
  for (const Vec &v : s.cloud) {
    if (!v.allFinite() || v.squaredNorm() > 13. * 13.)
      continue;
    Vec p = level * v;
    leveled.push_back(p);
    input->emplace_back(p.x(), p.y(), p.z(), 0.f);
  }
  f.context = sc::describe(leveled, c.context);
  if (input->empty())
    return f;
  auto params = parameters(c);
  BtcDescManager manager(params);
  manager.select_corners = [&](auto &keys) {
    selectCorners(keys, manager, input, f.context.pc.front(), c);
  };
  std::vector<BTC> native;
  manager.GenerateBtcDescs(input, 0, native);
  const auto &corners = manager.history_binary_list_.front();
  for (const auto &k : corners)
    f.keys.push_back({level.transpose() * k.location_, pack(k), double(k.summary_),
                      sc::polarCell(k.location_, c.context)});
  auto id = [&](const BinaryDescriptor &k) {
    for (size_t i = 0; i < corners.size(); i++)
      if (corners[i].location_ == k.location_)
        return int(i);
    throw std::logic_error("BTC vertex missing from key list");
  };
  for (auto &t : native) {
    int i = id(t.binary_A_), j = id(t.binary_B_), k = id(t.binary_C_);
    const auto &a = f.keys[i];
    const auto &b = f.keys[j];
    const auto &d = f.keys[k];
    // Upstream stores scaled, sorted AB, AC, BC. The backend expects sides opposite A, B, C in metres.
    const Vec lengths = t.triangle_.reverse() * params.std_side_resolution_;
    double area = (b.p - a.p).cross(d.p - a.p).norm();
    double quality = area * std::sqrt(area) * (a.score + b.score + d.score) / lengths.squaredNorm();
    f.triangles.push_back({{i, j, k}, {lengths[0], lengths[1], lengths[2]}, quality});
  }
  if (int(f.triangles.size()) > c.triangles) {
    std::stable_sort(f.triangles.begin(), f.triangles.end(),
                     [](auto &a, auto &b) { return a.quality > b.quality; });
    f.triangles.resize(c.triangles);
  }
  return f;
}
} // namespace lixvo
