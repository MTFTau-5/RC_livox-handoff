#include "lixvo/core.hpp"
#include <Eigen/Cholesky>
#include <Eigen/LU>
#include <stdexcept>

namespace lixvo {
namespace {
using Matrix = Eigen::MatrixXd;
State propagate(State x, const Imu &m) {
  const double dt = (m.t - x.t) * 1e-9;
  const Vec a = m.accel - x.ba, w = m.gyro - x.bg;
  const Mat r = x.pose.linear() * expSO3(w * dt * 0.5);
  const Vec acc = r * a - Vec(0, 0, 9.80665);
  x.pose.translation() += dt * x.v + 0.5 * dt * dt * acc;
  x.v += dt * acc;
  x.pose.linear() = x.pose.linear() * expSO3(w * dt);
  x.t = m.t;
  // Right perturbation, [position, velocity, rotation, gyro bias, accel bias].
  Matrix f = Matrix::Identity(15, 15);
  f.block<3, 3>(0, 3) = Mat::Identity() * dt;
  f.block<3, 3>(3, 6) = -r * skew(a) * dt;
  f.block<3, 3>(3, 12) = -r * dt;
  f.block<3, 3>(6, 6) = expSO3(-w * dt);
  f.block<3, 3>(6, 9) = -Mat::Identity() * dt;
  x.cov = f * x.cov * f.transpose();
  const double noise[] = {0, 0.12, 0.01, 0.0001, 0.001};
  for (int k = 0; k < 15; k++)
    x.cov(k, k) += noise[k / 3] * noise[k / 3] * dt;
  return x;
}
void update(State &x, const Matrix &h, const Eigen::VectorXd &residual, const Matrix &noise) {
  Matrix s = h * x.cov * h.transpose() + noise;
  Matrix k = s.ldlt().solve(h * x.cov).transpose();
  Eigen::VectorXd d = k * residual;
  x.pose.translation() += d.head<3>();
  x.v += d.segment<3>(3);
  x.pose.linear() = x.pose.linear() * expSO3(d.segment<3>(6));
  x.bg += d.segment<3>(9);
  x.ba += d.tail<3>();
  Matrix a = Matrix::Identity(15, 15) - k * h;
  x.cov = a * x.cov * a.transpose() + k * noise * k.transpose();
  Matrix reset = Matrix::Identity(15, 15);
  reset.block<3, 3>(6, 6) -= 0.5 * skew(d.segment<3>(6));
  x.cov = reset * x.cov * reset.transpose();
}
} // namespace
void Filter::start(Time t, const Pose &pose, Imu first) {
  history.clear();
  first.t = t;
  State x;
  x.t = t;
  x.pose = pose;
  history.push_back({first, x, {}, {}});
}
bool Filter::predict(Imu m) {
  if (history.empty() || m.t <= current().t || m.t - current().t > 100000000 || !m.gyro.allFinite() ||
      !m.accel.allFinite())
    return false;
  history.push_back({m, propagate(current(), m), {}, {}});
  while (history.size() > 1 && history[1].x.t < m.t - 2 * second)
    history.pop_front();
  return true;
}
std::optional<Pose> Filter::at(Time t) const {
  if (history.empty() || t < history.front().x.t || t > current().t)
    return {};
  auto i =
      std::lower_bound(history.begin(), history.end(), t, [](auto &a, Time b) { return a.x.t < b; });
  if (i->x.t == t)
    return i->x.pose;
  Imu m = i->imu;
  m.t = t;
  return propagate((i - 1)->x, m).pose;
}
bool Filter::wheel(const Wheel &w) {
  if (!(w.sigma > 0) || !w.geometry.allFinite() || !w.speed.allFinite() ||
      w.geometry.fullPivLu().rcond() < 1e-4 || !w.geometry.fullPivLu().isInvertible())
    return false;
  return correct(w.t, nullptr, &w);
}
bool Filter::correct(Time t, const Pose *pose, const Wheel *wheel) {
  if (history.empty() || t <= history.front().x.t || t > current().t)
    return false;
  auto it =
      std::lower_bound(history.begin(), history.end(), t, [](auto &a, Time b) { return a.x.t < b; });
  if (it->x.t != t) {
    Imu m = it->imu;
    m.t = t;
    it = history.insert(it, Record{m, State{}, {}, {}});
  }
  if ((pose && it->lio) || (wheel && it->wheel))
    return false;
  if (pose)
    it->lio = *pose;
  if (wheel)
    it->wheel = *wheel;
  // Replay later observations as well as all intervening IMU intervals.
  for (; it != history.end(); ++it) {
    auto &x = it->x;
    x = propagate((it - 1)->x, it->imu);
    if (it->lio) {
      Matrix h = Matrix::Zero(6, 15), noise = Matrix::Identity(6, 6);
      h.block<3, 3>(0, 0) = h.block<3, 3>(3, 6) = Mat::Identity();
      noise.diagonal() << .0025, .0025, .0025, .0009, .0009, .0009;
      Eigen::AngleAxisd a(x.pose.linear().transpose() * it->lio->linear());
      Eigen::VectorXd d(6);
      d << it->lio->translation() - x.pose.translation(), a.axis() * a.angle();
      update(x, h, d, noise);
    }
    if (it->wheel) {
      auto &w = *it->wheel;
      Vec v = x.pose.linear().transpose() * x.v;
      Matrix h = Matrix::Zero(3, 15);
      h.block<2, 3>(0, 3) = x.pose.linear().transpose().topRows<2>();
      h.block<2, 3>(0, 6) = skew(v).topRows<2>();
      h(2, 11) = -1;
      v.z() = it->imu.gyro.z() - x.bg.z();
      update(x, w.geometry * h, w.speed - w.geometry * v, Mat::Identity() * w.sigma * w.sigma);
    }
  }
  return true;
}
} // namespace lixvo
