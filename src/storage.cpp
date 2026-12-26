#include "lixvo/slam.hpp"
#include <boost/archive/binary_iarchive.hpp>
#include <boost/archive/binary_oarchive.hpp>
#include <boost/serialization/array.hpp>
#include <boost/serialization/vector.hpp>
#include <filesystem>
#include <fstream>

#include <boost/serialization/version.hpp>
BOOST_CLASS_VERSION(lixvo::Config, 2)
BOOST_CLASS_VERSION(lixvo::Features, 1)
BOOST_CLASS_VERSION(lixvo::Edge, 1)
namespace boost::serialization {
template <class A> void serialize(A &a, lixvo::Vec &v, unsigned) {
  a &make_array(v.data(), 3);
}
template <class A> void serialize(A &a, lixvo::Pose &p, unsigned) {
  a &make_array(p.data(), 16);
}
} // namespace boost::serialization
namespace lixvo {
template <class A> void serialize(A &a, Submap &s, unsigned) {
  a & s.start & s.end & s.odom & s.frames & s.cloud;
}
template <class A> void serialize(A &a, Key &k, unsigned) {
  a & k.p & k.bits & k.score & k.cell;
}
template <class A> void serialize(A &a, Triangle &t, unsigned) {
  a & t.id & t.length & t.quality;
}
namespace sc {
template <class A> void serialize(A &a, Image &im, unsigned) {
  a & im.rows & im.cols & im.bins;
}
} // namespace sc
template <class A> void serialize(A &a, Features &f, unsigned version) {
  a & f.polar & f.cart & f.keys & f.triangles;
  if (version)
    a & f.context.pc & f.context.cc;
}
template <class A> void serialize(A &a, Node &n, unsigned) {
  a & n.session & n.map & n.features & n.global;
}
template <class A> void serialize(A &a, Edge &e, unsigned version) {
  a & e.i & e.j & e.z & e.rotation & e.position & e.loop & e.active;
  if (version)
    a & boost::serialization::make_array(e.covariance.data(), 36);
  else if constexpr (A::is_loading::value)
    e.covariance.setZero();
}
template <class A> void serialize(A &a, Observation &o, unsigned) {
  a & o.owner & o.t & o.relative & o.points;
}
template <class A> void serialize(A &a, Track &t, unsigned) {
  a & t.node & t.triangle & t.observations & t.quality;
}
template <class A> void serialize(A &a, WindowConfig &c, unsigned) {
  a & c.width & c.hop & c.gap & c.path & c.turn & c.voxel;
}
template <class A> void serialize(A &a, Config &c, unsigned version) {
  a & c.keys & c.neighbors & c.triangles & c.candidates & c.capacity & c.roi & c.loops & c.keyDistance &
      c.keyTurn & c.minDice & c.minOverlap & c.exclusion;
  if (!version) {
    c.legacy = true;
    return;
  }
  auto &sc = c.context;
  a & c.legacy & c.btcPlanes & c.btcSummary & c.btcResolution & c.btcNms & sc.range & sc.height &
      sc.voxel & sc.shift & sc.searchRatio & sc.rings & sc.sectors & sc.longitudinal & sc.lateral &
      sc.copies & sc.shortlist & sc.countKey;
  if (version >= 2)
    a & c.btcAdaptiveCorners & c.btcPostIcpInliers;
  else if constexpr (A::is_loading::value)
    c.btcAdaptiveCorners = c.btcPostIcpInliers = false;
}
template <class A> void serialize(A &a, Snapshot &s, unsigned) {
  a & s.version & s.windows & s.config & s.vocab & s.nodes & s.edges & s.stable;
}
constexpr char legacyMagic[] = "LIXVO1-body-r4z16";
constexpr char magic[] = "LIXVO2-body-scBTC";
static_assert(sizeof magic == sizeof legacyMagic);
void Snapshot::save(const std::string &path) const {
  if (nodes.empty())
    throw std::runtime_error("no map");
  std::ofstream out;
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out.open(path + ".tmp", std::ios::binary);
  out.write(magic, sizeof magic);
  {
    boost::archive::binary_oarchive archive(out);
    archive << *this;
  }
  out.close();
  std::filesystem::rename(path + ".tmp", path);
}
Snapshot Snapshot::load(const std::string &path) {
  std::ifstream in(path, std::ios::binary);
  char header[sizeof magic];
  if (!in.read(header, sizeof header) ||
      (std::memcmp(header, magic, sizeof magic) && std::memcmp(header, legacyMagic, sizeof magic)))
    throw std::runtime_error("invalid map or encoding version");
  Snapshot s;
  boost::archive::binary_iarchive archive(in);
  archive >> s;
  const auto &cfg = s.config.context;
  cfg.validate();
  for (auto &n : s.nodes) {
    if (n.map.frames.empty() || !n.global.matrix().allFinite())
      throw std::runtime_error("invalid pose or scan");
    if (!s.config.legacy) {
      auto check = [&](auto &views, int count, int rows, int cols) {
        if (int(views.size()) != count)
          throw std::runtime_error("invalid SC++ view count");
        for (auto &im : views) {
          if (im.rows != rows || im.cols != cols)
            throw std::runtime_error("SC++ resolution mismatch");
          im.keys(cfg.countKey);
        }
      };
      check(n.features.context.pc, cfg.copies, cfg.rings, cfg.sectors);
      check(n.features.context.cc, cfg.copies > 1 ? 2 : 1, cfg.longitudinal, cfg.lateral);
    }
    for (auto &t : n.features.triangles)
      for (auto id : t.id)
        n.features.keys.at(id);
  }
  for (auto &t : s.stable)
    s.nodes.at(t.node).features.triangles.at(t.triangle);
  for (auto &e : s.edges) {
    if (e.i != -1)
      s.nodes.at(e.i);
    s.nodes.at(e.j);
    if (!(e.position > 0 && e.rotation > 0))
      throw std::runtime_error("invalid noise");
  }
  return s;
}
Cloud Snapshot::fused(double voxel) const {
  Cloud cloud;
  for (auto &n : nodes) {
    for (auto &p : n.map.cloud)
      cloud.push_back(n.global * p);
    if (cloud.size() > 1000000)
      cloud = downsample(cloud, voxel);
  }
  return downsample(cloud, voxel);
}
} // namespace lixvo
