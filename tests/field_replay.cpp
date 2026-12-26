// Replay local odometry and body scans without reading any ground-truth files.
#include "lixvo/slam.hpp"
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;
using namespace lixvo;
namespace {
void replay(const fs::path &dir, const std::string &name, Slam &slam) {
  std::ifstream file(dir / (name + ".bin"), std::ios::binary);
  if (!file)
    throw std::runtime_error("missing input " + name);
  std::ofstream out(dir / (name + "_est.csv"));
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out << "frame,points,nodes,loops,backend_ms,x,y,z,yaw\n" << std::setprecision(12);
  const auto &map = slam.snapshot();
  Windows windows(map.windows);
  auto first = map.nodes.size();
  size_t edge = map.edges.size();
  int loops = 0, outputs = 0, localized = 0, start = -1;
  for (int frame = 0; file.peek() != EOF; ++frame) {
    uint32_t count;
    double odom[3];
    if (!file.read(reinterpret_cast<char *>(&count), sizeof(count)) || count > 20000 ||
        !file.read(reinterpret_cast<char *>(odom), sizeof(odom)))
      throw std::runtime_error("bad frame header");
    std::vector<float> points(3 * count);
    if (!file.read(reinterpret_cast<char *>(points.data()), points.size() * sizeof(float)))
      throw std::runtime_error("truncated point data");
    Scan scan{(frame + 10) * (second / 10), Pose::Identity(), {}};
    scan.odom.translation() = Vec(odom[0], odom[1], 0);
    scan.odom.linear() = expSO3(Vec(0, 0, odom[2]));
    scan.points.reserve(count);
    for (size_t i = 0; i < points.size(); i += 3)
      scan.points.emplace_back(points[i], points[i + 1], points[i + 2]);
    for (auto &s : windows.push(std::move(scan))) {
      auto t = std::chrono::steady_clock::now();
      const auto local = s.odom;
      const auto size = s.cloud.size();
      slam.process(std::move(s));
      double ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
      while (edge < map.edges.size())
        loops += map.edges[edge++].loop;
      out << frame << ',' << size << ',' << map.nodes.size() - first << ',' << loops << ',' << ms;
      ++outputs;
      if (auto transform = slam.correction()) {
        ++localized;
        if (start < 0)
          start = frame;
        Pose est = *transform * local;
        out << ',' << est(0, 3) << ',' << est(1, 3) << ',' << est(2, 3) << ','
            << std::atan2(est(1, 0), est(0, 0));
      } else
        out << ",,,,";
      out << '\n';
    }
  }
  if (!outputs || map.nodes.size() == first)
    throw std::runtime_error("no usable submaps: " + name);
  size_t keys = 0, triangles = 0;
  for (size_t i = first; i < map.nodes.size(); ++i) {
    keys += map.nodes[i].features.keys.size();
    triangles += map.nodes[i].features.triangles.size();
  }
  auto n = map.nodes.size() - first;
  std::cout << name << " nodes=" << n << " average keys=" << double(keys) / n
            << " triangles=" << double(triangles) / n << " loops=" << loops << " outputs=" << localized
            << '/' << outputs << " first frame=" << start << std::endl;
}
} // namespace
int main(int argc, char **argv) try {
  if (argc < 2 || argc > 9)
    throw std::invalid_argument(
        "usage: lixvo_field DIRECTORY [summary resolution nms min_overlap candidates sc_height window_ms]");
  fs::path dir(argv[1]);
  Config cfg;
  if (argc > 2)
    cfg.btcSummary = std::stoi(argv[2]);
  if (argc > 3)
    cfg.btcResolution = std::stod(argv[3]);
  if (argc > 4)
    cfg.btcNms = std::stod(argv[4]);
  if (argc > 5)
    cfg.minOverlap = std::stod(argv[5]);
  if (argc > 6)
    cfg.candidates = std::stoi(argv[6]);
  if (argc > 7)
    cfg.context.height = std::stod(argv[7]);
  WindowConfig window;
  if (argc > 8)
    window.width = std::stoi(argv[8]) * 1000000LL;
  const SlamOptions options{true, true, true, true};
  Slam build(cfg, {}, window, true, options);
  replay(dir, "mapping", build);
  auto path = (dir / "reference.map").string();
  build.snapshot().save(path);
  for (auto name : {"north", "south", "east", "west"}) {
    Slam session(Snapshot::load(path), {}, options);
    replay(dir, name, session);
  }
} catch (std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
