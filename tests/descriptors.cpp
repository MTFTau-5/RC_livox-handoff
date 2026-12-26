#include "btc_core.h"
#include "lixvo/slam.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace lixvo;
#define CHECK(x)                                                                                        \
  do {                                                                                                  \
    if (!(x))                                                                                           \
      throw std::runtime_error(std::string(#x) + " at line " + std::to_string(__LINE__));               \
  } while (0)

void reference(const char *path) {
  std::ifstream file(path);
  CHECK(file);
  int count = 0;
  auto check = [&](double actual) {
    double expected;
    CHECK(file >> expected);
    ++count;
    if (!(std::abs(expected - actual) < 1e-8))
      throw std::runtime_error("SC++ value " + std::to_string(count) + " differs, expected " +
                               std::to_string(expected) + ", got " + std::to_string(actual));
  };
  sc::Settings s;
  s.rings = 4;
  s.sectors = 8;
  s.longitudinal = s.lateral = 8;
  s.voxel = .5;
  s.range = 4;
  s.height = 0;
  s.shift = 2;
  s.copies = 7;
  Cloud points;
  const double columns[][4] = {{1.25, .25, -2, 6},    {-1.25, 1.25, -4, 5}, {-3.25, -2.25, 0, 7},
                               {5.25, -1.25, .25, 8}, {0, 2.25, 0, 5},      {-2.25, 0, 0, 6},
                               {3.25, 1.25, 0, 4},    {2.25, -3.25, 0, 5},  {1.25, -1.25, 0, 5}};
  for (auto &col : columns)
    for (int i = 0; i < col[3]; i++)
      points.emplace_back(col[0], col[1], col[2] + i * .75);
  auto d = sc::describe(points, s);
  CHECK(d.pc.size() == 7 && d.cc.size() == 2);
  for (auto *views : {&d.pc, &d.cc})
    for (auto im : *views) {
      for (auto v : im.bins)
        check(v);
      for (auto v : im.invariant)
        check(v);
      im.keys(true);
      for (auto v : im.invariant)
        check(v);
      for (auto v : im.variant)
        check(v);
    }
  for (auto *views : {&d.pc, &d.cc})
    for (size_t i = 1; i < views->size(); i++) {
      for (double ratio : {.25, 1.}) {
        auto match = sc::compare(views->front(), views->at(i), ratio);
        check(match.distance);
        check(match.shift);
      }
    }
  double extra;
  CHECK(!(file >> extra));
  std::cout << "SC++ reference values checked: " << count << '\n';
  auto empty = sc::describe({}, s);
  CHECK(!sc::compare(empty.pc[0], d.pc[0], .1).engaged);
  sc::Image q(2, 8), h(2, 8);
  q.at(0, 1) = h.at(0, 6) = 3;
  q.at(1, 5) = h.at(1, 2) = 1;
  q.keys();
  h.keys();
  CHECK(sc::keyDistance(q, h) == 0 && sc::compare(q, h, .1).shift == 3);
}
void btc() {
  Config c;
  Submap m;
  CHECK(extract(m, c).keys.empty());
  for (int i = 0; i < 25; i++)
    m.cloud.emplace_back(i * .31, 0, 0);
  CHECK(extract(m, c).triangles.empty());
  m.cloud.clear();
  // Isolated vertical returns on an indoor ground plane, including the high bin boundary.
  for (int x = -70; x < 70; x++)
    for (int y = -70; y < 70; y++)
      m.cloud.emplace_back(.07 * x, .07 * y, 0);
  for (int i = -3; i <= 3; i++)
    for (int j = -3; j <= 3; j++)
      for (int k = 1; k <= 40; k++)
        m.cloud.emplace_back(i * 1.21 + .2, j * 1.23 + .2, k * .1);
  c.keys = 12;
  c.neighbors = 20;
  c.triangles = 35;
  c.btcPlanes = 1;
  auto f = extract(m, c);
  CHECK(f.keys.size() == 12 && !f.triangles.empty() && f.triangles.size() <= 35);
  auto unpack = [](Bits b) {
    BinaryDescriptor d{};
    for (int i = 0; i < 50; i++)
      d.occupy_array_.push_back(b & (Bits(1) << i));
    d.summary_ = __builtin_popcountll(b);
    return d;
  };
  for (auto &k : f.keys) {
    CHECK(k.bits && !(k.bits >> 50) && __builtin_popcountll(k.bits) == k.score);
    for (auto &l : f.keys)
      CHECK(std::abs(binary_similarity(unpack(k.bits), unpack(l.bits)) - dice(k.bits, l.bits)) < 1e-12);
  }
  for (auto &t : f.triangles)
    for (int i = 0; i < 3; i++) {
      auto p = f.keys.at(t.id[(i + 1) % 3]).p;
      auto q = f.keys.at(t.id[(i + 2) % 3]).p;
      CHECK(std::abs((p - q).norm() - t.length[i]) < 1e-5);
    }
  c.legacy = true;
  CHECK(extract(m, c).context.pc.empty());
}
void sparseCorners() {
  Config c;
  c.btcPlanes = 1;
  c.keys = 12;
  c.triangles = 25;
  Submap m;
  for (int i = -60; i < 60; ++i)
    for (int j = -60; j < 60; ++j)
      m.cloud.emplace_back(i * .07, j * .07, 0.);
  // A single floor cannot justify manufacturing corners, even in adaptive mode.
  CHECK(extract(m, c).keys.empty());
  for (int i = -2; i <= 2; ++i)
    for (int j = -2; j <= 2; ++j)
      for (int k = 1; k <= (i == 0 && j == 0 ? 10 : 4); ++k)
        m.cloud.emplace_back(1.25 * i + .22, 1.3 * j + .17, k * .12);
  c.btcAdaptiveCorners = false;
  const auto original = extract(m, c);
  CHECK(original.keys.size() == 1 && original.triangles.empty());
  c.btcAdaptiveCorners = true;
  const auto f = extract(m, c);
  CHECK(f.keys.size() == size_t(c.keys) && !f.triangles.empty() &&
        f.triangles.size() <= size_t(c.triangles));
  CHECK(f.keys.front().p.isApprox(original.keys.front().p) &&
        f.keys.front().bits == original.keys.front().bits);
  for (size_t i = 0; i < f.keys.size(); ++i) {
    CHECK(f.keys[i].score >= 4 && f.keys[i].score == __builtin_popcountll(f.keys[i].bits));
    for (size_t j = 0; j < i; ++j)
      CHECK((f.keys[i].p - f.keys[j].p).norm() >= c.btcNms);
  }
  // Change the viewpoint and retain only matches at the known transform.
  Pose z = Pose::Identity();
  z.linear() = expSO3(Vec(0., 0., .21));
  z.translation() = Vec(.18, -.15, 0.);
  for (auto &p : m.cloud)
    p = z.inverse() * p;
  m.odom = z;
  const auto g = extract(m, c);
  CHECK(btcCornerSupport(f, g, z, c.minDice).distributed);
  c.btcAdaptiveCorners = false;
  CHECK(!btcCornerSupport(original, extract(m, c), z, c.minDice).distributed);
}
int main(int argc, char **argv) try {
  CHECK(argc == 2);
  reference(argv[1]);
  btc();
  sparseCorners();
} catch (std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
