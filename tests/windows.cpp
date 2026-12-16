#include "lixvo/core.hpp"
#include <iostream>
#include <random>
#include <set>
using namespace lixvo;
// Each scan sees a random subset of a fixed lattice. Inject odometry drift
// to separate coverage gains from the cost of using older observations.
int main() {
  std::cout << "width_ms,hop_ms,speed_m_s,adaptive,outputs,frames,coverage_percent,rms_mm\n";
  for (double speed : {.6, 3.0})
    for (int width : {300, 600, 900, 1200})
      for (bool adaptive : {false, true}) {
        WindowConfig cfg;
        cfg.width = width * 1000000LL;
        cfg.voxel = .01;
        if (!adaptive)
          cfg.path = 100.;
        Windows windows(cfg);
        std::mt19937 random(42);
        int outputs = 0, frames = 0, seen = 0, points = 0;
        double squared = 0;
        for (int i = 0; i <= 30; i++) {
          double t = i * .1;
          Pose actual = Pose::Identity();
          actual.translation().x() = speed * t;
          Pose odom = actual;
          odom.translation().x() += .08 * t;
          Cloud cloud;
          for (int x = 0; x < 20; x++)
            for (int y = 0; y < 20; y++)
              if (random() % 5 == 0)
                cloud.push_back(actual.inverse() * Vec(.5 * x, .5 * y, 0));
          for (auto &s : windows.push({i * 100000000LL, odom, std::move(cloud)})) {
            ++outputs;
            frames += s.frames.size();
            std::set<std::pair<int, int>> cells;
            for (auto &p : s.cloud) {
              Vec v = actual * p;
              int x = std::lround(2 * v.x()), y = std::lround(2 * v.y());
              cells.emplace(x, y);
              squared += (v - Vec(x * .5, y * .5, 0)).squaredNorm();
              ++points;
            }
            seen += cells.size();
          }
        }
        if (!outputs || !points)
          return 1;
        std::cout << width << ",300," << speed << ',' << adaptive << ',' << outputs << ','
                  << double(frames) / outputs << ',' << seen * .25 / outputs << ','
                  << 1000 * std::sqrt(squared / points) << '\n';
      }
}
