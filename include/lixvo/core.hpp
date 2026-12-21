#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <vector>

namespace lixvo {
using Time = int64_t; // sensor nanoseconds
constexpr Time second = 1000000000;
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Mat6 = Eigen::Matrix<double, 6, 6>;
using Pose = Eigen::Isometry3d;
using Cloud = std::vector<Vec>;
inline Mat skew(Vec v) {
  Mat m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}
inline Mat expSO3(Vec w) {
  const double a = w.norm();
  if (a < 1e-14)
    return Mat::Identity();
  return Eigen::AngleAxisd(a, w / a).toRotationMatrix();
}
inline double angle(const Pose &p) {
  return Eigen::AngleAxisd(p.linear()).angle();
}
struct Scan {
  Time t;
  Pose odom;
  Cloud points;
};
struct Submap {
  Time start{}, end{};
  Pose odom = Pose::Identity();
  std::vector<Time> frames;
  Cloud cloud;
};
struct WindowConfig {
  Time width = 900000000, hop = 300000000, gap = 180000000;
  double path = 1.5, turn = 1.05, voxel = 0.07;
};
Cloud downsample(const Cloud &, double leaf);
class Windows {
  WindowConfig cfg;
  std::deque<Scan> frames;
  Time next{};

public:
  explicit Windows(WindowConfig c = {});
  std::vector<Submap> push(Scan);
  size_t gaps = 0, rejected = 0;
};

struct Imu {
  Time t;
  Vec gyro, accel;
};
// Wheel rows are [cos(a), sin(a), x*sin(a)-y*cos(a)] in body coordinates.
struct Wheel {
  Time t;
  Vec speed;
  Mat geometry;
  double sigma;
  // Vector from the filter reference point to the wheel geometry origin, in body axes.
  Vec offset = Vec::Zero();
};
struct State {
  Time t{};
  Pose pose = Pose::Identity();
  Vec v = Vec::Zero(), bg = Vec::Zero(), ba = Vec::Zero();
  Eigen::MatrixXd cov = Eigen::MatrixXd::Identity(15, 15) * 0.01;
};
class Filter {
  struct Record {
    Imu imu;
    State x;
    std::optional<Pose> lio;
    std::optional<Wheel> wheel;
  };
  std::deque<Record> history;
  bool correct(Time, const Pose *, const Wheel *);

public:
  void start(Time t, const Pose &pose, Imu first);
  bool predict(Imu);
  bool lio(Time t, const Pose &p) { return correct(t, &p, nullptr); }
  bool wheel(const Wheel &w);
  const State &current() const { return history.back().x; }
  Vec angularVelocity() const { return history.back().imu.gyro - current().bg; }
  std::optional<State> stateAt(Time t) const;
  std::optional<Pose> at(Time t) const;
};
} // namespace lixvo
